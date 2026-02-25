#!/usr/bin/env python3
import sys
import termios
import tty
import select
import rclpy
from rclpy.node import Node
from mavros_msgs.msg import OverrideRCIn

NEUTRAL = 1500
STEP = 100
MIN_PWM = 1100
MAX_PWM = 1900

def clamp(val, lo, hi):
    return max(lo, min(hi, val))

class RcTeleop(Node):
    def __init__(self):
        super().__init__('rc_teleop')
        self.pub = self.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)

        # channel values
        self.ch3 = NEUTRAL  # throttle / depth
        self.ch4 = NEUTRAL  # yaw
        self.ch5 = NEUTRAL  # forward

        self.get_logger().info("RC teleop started.")
        self.get_logger().info("Controls:")
        self.get_logger().info("  w/s: forward/back")
        self.get_logger().info("  i/k: up/down")
        self.get_logger().info("  j/l: yaw left/right")
        self.get_logger().info("  space: neutral (stop)")
        self.get_logger().info("  q: quit")

        self.timer = self.create_timer(0.1, self.timer_cb)  # 10 Hz

    def timer_cb(self):
        key = get_key_non_blocking()
        if key:
            if key == 'w':
                self.ch5 = clamp(self.ch5 + STEP, MIN_PWM, MAX_PWM)
            elif key == 's':
                self.ch5 = clamp(self.ch5 - STEP, MIN_PWM, MAX_PWM)
            elif key == 'i':
                self.ch3 = clamp(self.ch3 + STEP, MIN_PWM, MAX_PWM)
            elif key == 'k':
                self.ch3 = clamp(self.ch3 - STEP, MIN_PWM, MAX_PWM)
            elif key == 'j':
                self.ch4 = clamp(self.ch4 - STEP, MIN_PWM, MAX_PWM)
            elif key == 'l':
                self.ch4 = clamp(self.ch4 + STEP, MIN_PWM, MAX_PWM)
            elif key == ' ':
                self.ch3 = NEUTRAL
                self.ch4 = NEUTRAL
                self.ch5 = NEUTRAL
            elif key == 'q':
                self.get_logger().info("Quitting teleop.")
                rclpy.shutdown()
                return

            self.get_logger().info(
                f"CH3(depth)={self.ch3}  CH4(yaw)={self.ch4}  CH5(fwd)={self.ch5}"
            )

        msg = OverrideRCIn()
        msg.channels = [
            0, 0,                # ch1, ch2 (no override)
            self.ch3,            # ch3: depth/throttle
            self.ch4,            # ch4: yaw
            self.ch5,            # ch5: forward/back
            0, 0, 0,             # ch6-8
            0, 0, 0, 0, 0, 0,    # ch9-14
            0, 0, 0, 0           # ch15-18
        ]
        self.pub.publish(msg)

def get_key_non_blocking():
    dr, _, _ = select.select([sys.stdin], [], [], 0.0)
    if dr:
        return sys.stdin.read(1)
    return None

def main(args=None):
    old_attrs = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())

    rclpy.init(args=args)
    node = RcTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_attrs)

if __name__ == '__main__':
    main()
