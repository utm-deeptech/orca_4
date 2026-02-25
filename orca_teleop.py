#!/usr/bin/env python3
import sys
import termios
import tty
import select
import rclpy
from rclpy.node import Node
from mavros_msgs.msg import OverrideRCIn
from mavros_msgs.srv import SetMode, CommandBool

NEUTRAL = 1500
STEP = 50  # Smaller step for finer control
MIN_PWM = 1100
MAX_PWM = 1900

def clamp(val, lo, hi):
    return max(lo, min(hi, val))

class RcTeleop(Node):
    def __init__(self):
        super().__init__('rc_teleop')
        self.pub = self.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)
        
        # Service clients for arming and mode setting
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')

        # Channel values
        self.ch3 = NEUTRAL  # throttle / depth (vertical)
        self.ch4 = NEUTRAL  # yaw (rotation)
        self.ch5 = NEUTRAL  # forward/backward
        self.ch6 = NEUTRAL  # lateral (strafe left/right)

        self.get_logger().info("=" * 50)
        self.get_logger().info("ORCA4 RC Teleop Controller")
        self.get_logger().info("=" * 50)
        self.get_logger().info("Controls:")
        self.get_logger().info("  w/s: Forward/Backward")
        self.get_logger().info("  a/d: Strafe Left/Right")
        self.get_logger().info("  i/k: Up/Down (depth)")
        self.get_logger().info("  j/l: Yaw Left/Right")
        self.get_logger().info("  space: NEUTRAL (stop all)")
        self.get_logger().info("  m: Set ALT_HOLD mode")
        self.get_logger().info("  n: ARM vehicle")
        self.get_logger().info("  q: Quit")
        self.get_logger().info("=" * 50)

        self.timer = self.create_timer(0.1, self.timer_cb)  # 10 Hz

    def set_alt_hold_mode(self):
        if not self.set_mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("Set mode service not available")
            return
        
        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = 'ALT_HOLD'
        
        future = self.set_mode_client.call_async(req)
        future.add_done_callback(lambda f: self.get_logger().info(
            f"Mode set to ALT_HOLD: {f.result().mode_sent}"
        ))

    def arm_vehicle(self):
        if not self.arm_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("Arm service not available")
            return
        
        req = CommandBool.Request()
        req.value = True
        
        future = self.arm_client.call_async(req)
        future.add_done_callback(lambda f: self.get_logger().info(
            f"Arm command sent: {f.result().success}"
        ))

    def timer_cb(self):
        key = get_key_non_blocking()
        if key:
            # Forward/Backward (CH5)
            if key == 'w':
                self.ch5 = clamp(self.ch5 + STEP, MIN_PWM, MAX_PWM)
            elif key == 's':
                self.ch5 = clamp(self.ch5 - STEP, MIN_PWM, MAX_PWM)
            
            # Strafe Left/Right (CH6)
            elif key == 'a':
                self.ch6 = clamp(self.ch6 - STEP, MIN_PWM, MAX_PWM)
            elif key == 'd':
                self.ch6 = clamp(self.ch6 + STEP, MIN_PWM, MAX_PWM)
            
            # Up/Down depth (CH3)
            elif key == 'i':
                self.ch3 = clamp(self.ch3 + STEP, MIN_PWM, MAX_PWM)
            elif key == 'k':
                self.ch3 = clamp(self.ch3 - STEP, MIN_PWM, MAX_PWM)
            
            # Yaw Left/Right (CH4)
            elif key == 'j':
                self.ch4 = clamp(self.ch4 - STEP, MIN_PWM, MAX_PWM)
            elif key == 'l':
                self.ch4 = clamp(self.ch4 + STEP, MIN_PWM, MAX_PWM)
            
            # Neutral all
            elif key == ' ':
                self.ch3 = NEUTRAL
                self.ch4 = NEUTRAL
                self.ch5 = NEUTRAL
                self.ch6 = NEUTRAL
                self.get_logger().info("ALL CHANNELS NEUTRAL")
            
            # Set mode and arm
            elif key == 'm':
                self.set_alt_hold_mode()
            elif key == 'n':
                self.arm_vehicle()
            
            # Quit
            elif key == 'q':
                self.get_logger().info("Quitting teleop...")
                rclpy.shutdown()
                return

            # Display current values
            self.get_logger().info(
                f"FWD={self.ch5:4d} | STRAFE={self.ch6:4d} | "
                f"DEPTH={self.ch3:4d} | YAW={self.ch4:4d}"
            )

        # Publish RC override
        msg = OverrideRCIn()
        msg.channels = [
            0, 0,                # ch1, ch2 (no override)
            self.ch3,            # ch3: depth/throttle
            self.ch4,            # ch4: yaw
            self.ch5,            # ch5: forward/back
            self.ch6,            # ch6: lateral (strafe)
            0, 0,                # ch7-8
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
        print("\nTeleop terminated.")

if __name__ == '__main__':
    main()
