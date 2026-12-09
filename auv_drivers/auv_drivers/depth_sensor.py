"""
Publishes
    /depth      std_msgs/Float32         metres, +down, ONLY after tare
    /pressure   sensor_msgs/FluidPressure Pa, always
Service
    ~/tare      std_srvs/Trigger   call with the vehicle AT THE SURFACE
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
import time

from auv_drivers import ms5837

MBAR_TO_PA = 100.0
G = 9.80665


class DepthSensor(Node):
    def __init__(self):
        super().__init__('depth_sensor')
        self.declare_parameter('i2c_bus',1)
        self.declare_parameter('fluid_density',997.0) # fresh 997, sea ~1025
        self.declare_parameter('rate_hz',10.0)
        self.declare_parameter('max_failures',5)
        p = lambda k: self.get_parameter(k).value
        self._density = p('fluid_density')
        self._max_fail = p('max_failures')

        self._sensor = ms5837.MS5837_02BA(bus=p('i2c_bus'))
        # One bad moment on the I2C bus must not kill the node: try 5 times.
        started = False
        for attempt in range(1, 6):
            try:
                if self._sensor.init():
                    started = True
                    break
            except OSError as e:
                self.get_logger().warn(f'Bar02 did not answer (try {attempt} of 5): {e}')
            time.sleep(0.5)
        if not started:
            raise RuntimeError('Bar02 init failed — i2cdetect -y 1 should show 0x76.')

        self._surface_pa = None
        self._failures = 0
        self._depth_pub = self.create_publisher(Float32, '/depth', 10)
        self._press_pub = self.create_publisher(FluidPressure, '/pressure',qos_profile_sensor_data)

        self.create_service(Trigger, '~/tare', self._on_tare)
        self.create_timer(1.0/p('rate_hz'),self._on_timer)
        self.get_logger().info(
            f'Bar02 up, density = {self._density}. UNTARED - call '
            f'/depth_semsor/tare at the surface before diving'
        )

    def _read_pa(self):
        """pressure in pa"""
        try:
            if self._sensor.read():
                if self._failures:
                    self.get_logger().info(f'Bar02 recovered after {self._failures}.')
                self._failures = 0
                return self._sensor.pressure() * MBAR_TO_PA
            raise OSError ('read() returned False')

        except OSError as e:
            self._failures += 1
            self.get_logger().warn(f'Bar02 read failed ({self._failures}): {e}',
                                   throttle_duration_sec=1.0)
            if self._failures >= self._max_fail:
                try:
                    self._sensor.init()
                except OSError:
                    pass
            return None

    def _on_tare(self, request,response):

        pa = self._read_pa()
        if pa is None:
            response.success, response.message = False ,'Tare failed: No reading.'

        else:
            self._surface_pa = pa
            response.success,response.message = True, f'Tared at {pa:.1f} Pa'
            self.get_logger().info(response.message)
        return response


    def _on_timer(self):
        pa = self._read_pa()
        if pa is None:
            return
        msg = FluidPressure()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.fluid_pressure = pa
        self._press_pub.publish(msg)
        if self._surface_pa is not None:
            depth = (pa - self._surface_pa) / (self._density * G)
            self._depth_pub.publish(Float32(data=float(depth)))

def main(args=None):
    rclpy.init(args=args)
    node = DepthSensor()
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





