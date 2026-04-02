#!/usr/bin/env python3
"""
gate_mission_node.py

Subscribes to:
    /yolo/gate_detection   (std_msgs/Float32MultiArray)  ← from yolo_node
    /mavros/imu/data       (sensor_msgs/Imu)

Publishes:
    /mavros/rc/override    (mavros_msgs/OverrideRCIn)

Detection payload (6 floats, or empty = no gate):
    [0] cx_norm   0.0=left   1.0=right
    [1] cy_norm   0.0=top    1.0=bottom
    [2] w_norm    bbox_width / frame_width
    [3] h_norm    bbox_height / frame_height
    [4] confidence
    [5] class_id

RC channel mapping (matches rc_teleop.py):
    CH3 (idx 2) — depth / throttle
    CH4 (idx 3) — yaw
    CH5 (idx 4) — forward / back

FSM states:
    SEARCH   — slow yaw scan until gate detected
    ALIGN    — centre gate in frame (yaw + heave via YOLO), no forward motion
               on alignment: lock IMU yaw → APPROACH  (never returns to SEARCH)
    APPROACH — drive forward at constant thrust, hold locked_yaw via IMU only
               no YOLO dependency; timed exit → PASS
    PASS     — full forward thrust for PASS_DURATION → UTURN
    UTURN    — spin until 175° accumulated → RETURN
    RETURN   — drive back for RETURN_DURATION → DONE
    DONE     — all neutral, hold
"""

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import Imu
from mavros_msgs.msg import OverrideRCIn

# ── RC PWM constants ──────────────────────────────────────────────────────────
NEUTRAL = 1500
MIN_PWM = 1100
MAX_PWM = 1900

# ── Mission parameters (tune these in the pool) ───────────────────────────────
YAW_KP            = 80      # PWM units per 1.0 normalised cx error  (ALIGN)
HEAVE_KP          = 80      # PWM units per 1.0 normalised cy error  (ALIGN)
IMU_YAW_KP        = 120     # PWM units per radian yaw error         (APPROACH)

YAW_ALIGN_THRESH  = 0.04    # normalised cx error for aligned (~25 px on 640-wide)
HEAVE_ALIGN_THRESH = 0.04   # normalised cy error for aligned

FORWARD_APPROACH  = 1600    # PWM while approaching
FORWARD_PASS      = 1650    # PWM while passing through / returning
YAW_SEARCH_PWM    = 1570    # slow scan during SEARCH
YAW_UTURN_PWM     = 1620    # spin PWM during UTURN
DEPTH_HOLD        = NEUTRAL # no depth change unless ALIGN heave corrects

APPROACH_DURATION = 5.0     # seconds of forward thrust before PASS
                             # tune: distance to gate / forward speed
PASS_DURATION     = 3.5     # seconds of thrust to clear the gate
RETURN_DURATION   = 3.5     # seconds of return thrust
DETECT_TIMEOUT    = 3.0     # seconds before detection considered stale (SEARCH/ALIGN only)
UTURN_TARGET_DEG  = 175.0   # accumulated yaw to declare U-turn done
# ─────────────────────────────────────────────────────────────────────────────


def clamp(val: float) -> int:
    return int(max(MIN_PWM, min(MAX_PWM, val)))


def quat_to_yaw(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def angle_diff(a: float, b: float) -> float:
    """Shortest signed difference a − b, wrapped to (−π, π]."""
    d = a - b
    while d >  math.pi: d -= 2 * math.pi
    while d < -math.pi: d += 2 * math.pi
    return d


class GateMissionNode(Node):

    SEARCH   = "SEARCH"
    ALIGN    = "ALIGN"
    APPROACH = "APPROACH"
    PASS     = "PASS"
    UTURN    = "UTURN"
    RETURN   = "RETURN"
    DONE     = "DONE"

    def __init__(self):
        super().__init__("gate_mission_node")

        # ── internal state ────────────────────────────────────────────────────
        self.state            = self.SEARCH
        self.latest_det       = None    # list of 6 floats, or None
        self.last_det_time    = None    # wall-clock of last valid detection
        self.current_yaw      = None    # radians, live from IMU
        self.locked_yaw       = None    # radians, snapshot taken at ALIGN→APPROACH
        self.uturn_yaw0       = None    # yaw snapshot at UTURN entry
        self.approach_start   = None    # wall-clock at APPROACH entry
        self.pass_start       = None    # wall-clock at PASS entry
        self.return_start     = None    # wall-clock at RETURN entry

        # ── subscribers ───────────────────────────────────────────────────────
        self.create_subscription(
            Float32MultiArray,
            '/yolo/gate_detection',
            self._det_cb, 10)

        self.create_subscription(
            Imu,
            '/mavros/imu/data',
            self._imu_cb, 10)

        # ── publisher ─────────────────────────────────────────────────────────
        self._rc_pub = self.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)

        # ── 20 Hz control loop ────────────────────────────────────────────────
        self.create_timer(0.05, self._loop)

        self.get_logger().info("Gate mission node ready — state: SEARCH")

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _imu_cb(self, msg: Imu):
        self.current_yaw = quat_to_yaw(msg.orientation)

    def _det_cb(self, msg: Float32MultiArray):
        if len(msg.data) == 6:
            self.latest_det    = list(msg.data)
            self.last_det_time = time.time()
        else:
            # yolo_node publishes empty array when nothing detected
            self.latest_det = None

    # ── Control loop ──────────────────────────────────────────────────────────

    def _loop(self):
        now = time.time()

        det_fresh = (
            self.latest_det is not None and
            self.last_det_time is not None and
            (now - self.last_det_time) < DETECT_TIMEOUT
        )

        # ── SEARCH ────────────────────────────────────────────────────────────
        if self.state == self.SEARCH:
            self._send(yaw=YAW_SEARCH_PWM)
            if det_fresh:
                self._transition(self.ALIGN)

        # ── ALIGN ─────────────────────────────────────────────────────────────
        # Uses YOLO cx_norm and cy_norm to centre gate in frame.
        # No forward motion. Falls back to SEARCH only if detection is lost here.
        # Once alignment is achieved → locks IMU yaw → APPROACH (never looks back).
        elif self.state == self.ALIGN:
            if not det_fresh:
                # Lost sight before aligning — go back and search again
                self._transition(self.SEARCH)
                return

            cx_norm = self.latest_det[0]   # 0.0=left, 1.0=right
            cy_norm = self.latest_det[1]   # 0.0=top,  1.0=bottom

            cx_err = cx_norm - 0.5         # −0.5 … +0.5  (positive = gate right)
            cy_err = cy_norm - 0.5         # −0.5 … +0.5  (positive = gate below)

            # gate right  → yaw right  → decrease CH4 PWM below 1500
            yaw_pwm   = clamp(NEUTRAL - YAW_KP   * cx_err)
            # gate below  → dive       → decrease CH3 PWM below 1500
            heave_pwm = clamp(NEUTRAL - HEAVE_KP * cy_err)

            self._send(yaw=yaw_pwm, depth=heave_pwm)
            # forward stays NEUTRAL — do not move forward while aligning

            yaw_aligned   = abs(cx_err) < YAW_ALIGN_THRESH
            heave_aligned = abs(cy_err) < HEAVE_ALIGN_THRESH

            if yaw_aligned and heave_aligned:
                # 🔒 Lock current IMU heading — YOLO no longer needed for heading
                if self.current_yaw is None:
                    self.get_logger().warn("IMU not ready yet, waiting...")
                    return
                self.locked_yaw = self.current_yaw
                self.get_logger().info(
                    f"Yaw locked at {math.degrees(self.locked_yaw):.1f}° → APPROACH"
                )
                self._transition(self.APPROACH)

        # ── APPROACH ──────────────────────────────────────────────────────────
        # YOLO is completely ignored here.
        # Heading is held using locked_yaw via IMU feedback (P-controller).
        # Exits after APPROACH_DURATION seconds → PASS.
        # Never falls back to SEARCH.
        elif self.state == self.APPROACH:
            if self.current_yaw is None:
                self._send(forward=FORWARD_APPROACH)   # no yaw correction yet
                return

            # IMU yaw error: how far we've drifted from the locked heading
            yaw_err = angle_diff(self.current_yaw, self.locked_yaw)  # radians

            # Clamp correction to ±30° before scaling to PWM
            yaw_err_clamped = max(-math.radians(30), min(math.radians(30), yaw_err))

            # Positive yaw_err means we've rotated CCW → need to correct CW
            # CW correction → decrease CH4 PWM below 1500
            yaw_pwm = clamp(NEUTRAL - IMU_YAW_KP * yaw_err_clamped)

            self._send(forward=FORWARD_APPROACH, yaw=yaw_pwm)

            elapsed = now - self.approach_start
            self.get_logger().debug(
                f"APPROACH  yaw_err={math.degrees(yaw_err):.1f}°  "
                f"yaw_pwm={yaw_pwm}  elapsed={elapsed:.1f}s"
            )

            if elapsed >= APPROACH_DURATION:
                self._transition(self.PASS)

        # ── PASS ──────────────────────────────────────────────────────────────
        elif self.state == self.PASS:
            self._send(forward=FORWARD_PASS)
            if now - self.pass_start >= PASS_DURATION:
                self._transition(self.UTURN)

        # ── UTURN ─────────────────────────────────────────────────────────────
        elif self.state == self.UTURN:
            if self.current_yaw is None:
                self._send()   # hold neutral until IMU arrives
                return
            delta = abs(angle_diff(self.current_yaw, self.uturn_yaw0))
            if delta >= math.radians(UTURN_TARGET_DEG):
                self._transition(self.RETURN)
            else:
                self._send(yaw=YAW_UTURN_PWM)

        # ── RETURN ────────────────────────────────────────────────────────────
        elif self.state == self.RETURN:
            self._send(forward=FORWARD_PASS)
            if now - self.return_start >= RETURN_DURATION:
                self._transition(self.DONE)

        # ── DONE ──────────────────────────────────────────────────────────────
        elif self.state == self.DONE:
            self._send()   # all neutral
            self.get_logger().info(
                "Mission complete.", throttle_duration_sec=5.0)

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _transition(self, new_state: str):
        self.get_logger().info(f"[FSM] {self.state} → {new_state}")
        self.state = new_state
        now = time.time()
        if new_state == self.APPROACH:
            self.approach_start = now
        elif new_state == self.PASS:
            self.pass_start = now
        elif new_state == self.UTURN:
            self.uturn_yaw0 = self.current_yaw
        elif new_state == self.RETURN:
            self.return_start = now

    def _send(self, forward: int = NEUTRAL,
              yaw: int = NEUTRAL,
              depth: int = DEPTH_HOLD):
        """Publish one OverrideRCIn frame."""
        msg = OverrideRCIn()
        msg.channels = [
            0, 0,
            clamp(depth),    # CH3 — depth / heave
            clamp(yaw),      # CH4 — yaw
            clamp(forward),  # CH5 — forward / back
            0, 0, 0,
            0, 0, 0, 0, 0, 0,
            0, 0, 0, 0,
        ]
        self._rc_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GateMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
