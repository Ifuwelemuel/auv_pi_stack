#!/usr/bin/env python3
"""Drive the thrusters from the keyboard, for when no gamepad is plugged in.

It pretends to be the gamepad: it publishes on /joy, so every command goes
through the same path as real driving (teleop -> mixer -> thruster driver),
INCLUDING the *_sign settings in calibration.yaml. Use it to check which way
each thruster pushes.

    # stack already running in another terminal (WITHOUT local_joy:=true):
    python3 scripts/key_drive.py

Each key gives ONE short burst (2 seconds), then the thrusters stop by
themselves. Keys:
    c   clear the e-stop (do this first)
    w   surge: forward
    a   yaw: nose left          d   yaw: nose right
    i   pitch: nose down        k   pitch: nose up
    space   stop now
    e   e-stop
    q   quit

PROPELLERS CLEAR. Out of water, keep to these short bursts.
"""
import select
import sys
import termios
import time
import tty

import rclpy
from sensor_msgs.msg import Joy

# Same numbers as teleop_node in config/vehicle.yaml.
DEADMAN_BUTTON = 4
ESTOP_BUTTON = 1
CLEAR_BUTTON = 3
YAW_AXIS = 0
PITCH_AXIS = 4
SURGE_AXIS = 5          # a trigger: rests at +1.0, fully pressed is -1.0

NUM_AXES = 8
NUM_BUTTONS = 11
BURST_S = 2.0           # how long one key press drives for
SURGE_LEVEL = 0.3       # 0 = stopped, 1 = full
STICK_LEVEL = 0.6       # yaw and pitch stick deflection (teleop halves it)
RATE_HZ = 20.0


def build_joy(node, surge, yaw, pitch, clear_pressed, estop_pressed):
    """One fake gamepad message. surge 0..1, yaw and pitch -1..+1."""
    msg = Joy()
    msg.header.stamp = node.get_clock().now().to_msg()

    axes = []
    for i in range(NUM_AXES):
        axes.append(0.0)
    axes[2] = 1.0                           # left trigger at rest
    axes[SURGE_AXIS] = 1.0 - 2.0 * surge    # trigger: +1 rest, -1 full
    axes[YAW_AXIS] = yaw
    axes[PITCH_AXIS] = pitch
    msg.axes = axes

    buttons = []
    for i in range(NUM_BUTTONS):
        buttons.append(0)
    buttons[DEADMAN_BUTTON] = 1             # deadman held while this runs
    if clear_pressed:
        buttons[CLEAR_BUTTON] = 1
    if estop_pressed:
        buttons[ESTOP_BUTTON] = 1
    msg.buttons = buttons
    return msg


def main():
    rclpy.init()
    node = rclpy.create_node('key_drive')

    end = time.monotonic() + 1.5            # let ROS find the other nodes
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.count_publishers('/joy') > 0:
        print('Something else is already publishing /joy (a gamepad node?). '
              'Launch the stack without local_joy:=true, then run this again.')
        node.destroy_node()
        rclpy.shutdown()
        return
    pub = node.create_publisher(Joy, '/joy', 10)

    surge = 0.0
    yaw = 0.0
    pitch = 0.0
    burst_until = 0.0
    clear_until = 0.0
    estop_until = 0.0
    label = 'stopped'

    print(__doc__)
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        next_t = time.monotonic()
        while True:
            now = time.monotonic()

            if select.select([sys.stdin], [], [], 0.0)[0]:
                key = sys.stdin.read(1)
                if key == 'q':
                    break
                surge = 0.0
                yaw = 0.0
                pitch = 0.0
                burst_until = now + BURST_S
                if key == 'w':
                    surge = SURGE_LEVEL
                    label = 'SURGE forward'
                elif key == 'a':
                    yaw = STICK_LEVEL
                    label = 'YAW nose left'
                elif key == 'd':
                    yaw = -STICK_LEVEL
                    label = 'YAW nose right'
                elif key == 'i':
                    pitch = STICK_LEVEL
                    label = 'PITCH nose down'
                elif key == 'k':
                    pitch = -STICK_LEVEL
                    label = 'PITCH nose up'
                elif key == 'c':
                    clear_until = now + 0.3
                    burst_until = 0.0
                    label = 'clear e-stop sent'
                elif key == 'e':
                    estop_until = now + 0.3
                    burst_until = 0.0
                    label = 'E-STOP sent'
                else:
                    burst_until = 0.0
                    label = 'stopped'
                print('\r' + label + '                    ', end='', flush=True)

            if now >= burst_until and (surge != 0.0 or yaw != 0.0 or pitch != 0.0):
                surge = 0.0
                yaw = 0.0
                pitch = 0.0
                print('\rstopped                         ', end='', flush=True)

            if now >= next_t:
                msg = build_joy(node, surge, yaw, pitch,
                                now < clear_until, now < estop_until)
                pub.publish(msg)
                next_t += 1.0 / RATE_HZ
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.005)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print('\nQuit. With no /joy the heartbeat stops and the thrusters stop.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
