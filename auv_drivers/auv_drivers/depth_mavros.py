"""Depth from a Bar02 that is plugged into the PIXHAWK's I2C port.

Use this instead of depth_sensor.py when the sensor is on the Pixhawk and
not on the companion computer's own I2C pins. It behaves the same from the
outside, so the autopilot and missions do not change.

Publishes
    /depth      std_msgs/Float32          metres, +down, ONLY after tare
    /pressure   sensor_msgs/FluidPressure Pa, always
Service
    ~/tare      std_srvs/Trigger   call with the vehicle AT THE SURFACE

Pixhawk parameters this needs (set once in QGroundControl):
    BARO_PROBE_EXT   MS5837 ticked (512)
    BARO_EXT_BUS     the I2C bus the sensor is on
    SR2_RAW_SENS     10   (sends the pressure 10 times a second, not 2)
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import Mavlink
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

from auv_drivers.scaled_pressure import (FRAMING_OK, SCALED_PRESSURE2_ID,
                                         decode_scaled_pressure2)

G = 9.80665
STALE_S = 2.0            # older than this, a reading is not trusted
PLAUSIBLE_MIN_PA = 50000.0     # 500 mbar
PLAUSIBLE_MAX_PA = 300000.0    # 3000 mbar; the Bar02 tops out near 2000


class DepthMavros(Node):
    def __init__(self):
        super().__init__('depth_sensor')
        self.declare_parameter('fluid_density', 997.0)   # fresh 997, sea ~1025
        self._density = self.get_parameter('fluid_density').value

        self._surface_pa = None
        self._last_pa = None
        self._last_time = None

        self._depth_pub = self.create_publisher(Float32, '/depth', 10)
        self._press_pub = self.create_publisher(FluidPressure, '/pressure',
                                                qos_profile_sensor_data)
        self.create_subscription(Mavlink, '/uas1/mavlink_source',
                                 self._on_mavlink, qos_profile_sensor_data)
        self.create_service(Trigger, '~/tare', self._on_tare)
        self.create_timer(1.0, self._check_alive)
        self.get_logger().info(
            f'Depth from the Pixhawk (SCALED_PRESSURE2), density = {self._density}. '
            f'UNTARED - call /depth_sensor/tare at the surface before diving.')

    def _now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _on_mavlink(self, msg):
        if msg.msgid != SCALED_PRESSURE2_ID:
            return
        if msg.framing_status != FRAMING_OK:
            return
        pa, temperature_c = decode_scaled_pressure2(msg.payload64)
        if pa < PLAUSIBLE_MIN_PA or pa > PLAUSIBLE_MAX_PA:
            self.get_logger().warn(f'Ignoring an impossible pressure: {pa:.0f} Pa',
                                   throttle_duration_sec=2.0)
            return
        if self._last_pa is None:
            self.get_logger().info(
                f'First reading from the Pixhawk: {pa / 100.0:.1f} mbar, '
                f'{temperature_c:.1f} C.')
        self._last_pa = pa
        self._last_time = self._now_s()

        out = FluidPressure()
        out.header.stamp = self.get_clock().now().to_msg()
        out.fluid_pressure = pa
        self._press_pub.publish(out)
        if self._surface_pa is not None:
            depth = (pa - self._surface_pa) / (self._density * G)
            self._depth_pub.publish(Float32(data=float(depth)))

    def _reading_is_fresh(self):
        if self._last_time is None:
            return False
        return self._now_s() - self._last_time <= STALE_S

    def _check_alive(self):
        if not self._reading_is_fresh():
            self.get_logger().warn(
                'No SCALED_PRESSURE2 from the Pixhawk. Is the Bar02 on its I2C '
                'port, with BARO_PROBE_EXT = 512 and the right BARO_EXT_BUS?',
                throttle_duration_sec=10.0)

    def _on_tare(self, request, response):
        if not self._reading_is_fresh():
            response.success = False
            response.message = 'Tare failed: no recent reading from the Pixhawk.'
        else:
            self._surface_pa = self._last_pa
            response.success = True
            response.message = f'Tared at {self._last_pa:.1f} Pa'
            self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = DepthMavros()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
