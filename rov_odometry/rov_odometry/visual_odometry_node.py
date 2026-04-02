#!/usr/bin/env python3
"""
Visual Odometry Node using LightGlue and SuperPoint.
---------------------------------------------------
Description: 
    This node subscribes to a camera feed, extracts features using SuperPoint,
    matches them using LightGlue, and calculates the relative camera movement 
    (Visual Odometry) to publish a ROS 2 Odometry message.

Structure:
    1. Imports & Global Settings
    2. Class Initialization (State & Models)
    3. Helper Methods (Data conversion)
    4. Main Callback (The V.O. Pipeline)
    5. Publishing Logic
"""

# ==========================================
# 1. IMPORTS & GLOBAL SETTINGS
# ==========================================
import rclpy
from rclpy.node import Node

# ROS Messages
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry

# Utilities
from cv_bridge import CvBridge
from scipy.spatial.transform import Rotation as R

# AI & Computer Vision
import cv2
import torch
import numpy as np
from lightglue import LightGlue, SuperPoint
from lightglue.utils import rbd

# CRITICAL: Disable gradient calculation. 
# We are running inference (prediction), not training. 
# This saves massive amounts of memory and CPU/GPU power.
torch.set_grad_enabled(False)


# ==========================================
# 2. MAIN NODE CLASS
# ==========================================
class VisualOdometryNode(Node):
    def __init__(self):
        super().__init__('visual_odometry_node')

        self.get_logger().info("Initializing Visual Odometry Node...")

        # ---------------------------------------------------------
        # A. Configuration Parameters
        # ---------------------------------------------------------
        # These allow you to tune the algorithm without restarting the node.
        # Use: ros2 param set /visual_odometry_node pixel_to_meter 0.005
        self.declare_parameter('pixel_to_meter', 0.003)   # Scale factor (Monocular ambiguity)
        self.declare_parameter('motion_threshold', 0.8)   # Min pixel movement to count as motion
        self.declare_parameter('smooth_alpha', 0.8)       # Smoothing factor (0.0 = no smoothing, 0.9 = heavy lag)
        
        # ---------------------------------------------------------
        # B. Camera Intrinsics
        # ---------------------------------------------------------
        # CRITICAL: These values MUST match the image resolution we resize to (640x480).
        # If the image is 1280x720 but these assume 640x480, the math will be wrong.
        self.fx = 600.0
        self.fy = 600.0
        self.cx = 320.0
        self.cy = 240.0
        self.K = np.array([[self.fx, 0, self.cx],
                           [0, self.fy, self.cy],
                           [0,  0,  1]], dtype=np.float32)

        # ---------------------------------------------------------
        # C. ROS Communications
        # ---------------------------------------------------------
        self.bridge = CvBridge()
        
        # Publisher: Outputs the calculated robot position
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        
        # Subscriber: Listens to the raw camera feed
        # NOTE: Ensure '/image_raw' matches your camera driver's topic
        self.create_subscription(Image, '/image_raw', self.image_callback, 10)

        # ---------------------------------------------------------
        # D. AI Model Loading
        # ---------------------------------------------------------
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.get_logger().info(f"Loading LightGlue on device: {self.device}")
        
        # SuperPoint: Finds interesting points (corners, edges)
        self.extractor = SuperPoint(max_num_keypoints=2048).eval().to(self.device)
        # LightGlue: Figures out which points match between two images
        self.matcher = LightGlue(features="superpoint").eval().to(self.device)

        # ---------------------------------------------------------
        # E. State Variables (Memory)
        # ---------------------------------------------------------
        # We need to remember the "previous" frame to compare with the "current" one.
        self.last_img_tensor = None
        self.last_feats = None
        
        # Robot Pose (Global Coordinates)
        self.pose_R = np.eye(3, dtype=np.float64)     # Rotation Matrix
        self.pose_t = np.zeros((3,1), dtype=np.float64) # Translation Vector (X, Y, Z)
        
        # Smoothing accumulator for movement
        self.smoothed_inc = np.zeros((3,1), dtype=np.float64)
        
        self.get_logger().info("Node Initialized. Waiting for images...")

    # ==========================================
    # 3. HELPER METHODS
    # ==========================================
    def frame_to_tensor(self, frame):
        """Prepares an OpenCV BGR frame for the AI model."""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # Normalize pixel values (0..255 -> 0.0..1.0) and add batch dimensions
        t = torch.from_numpy(gray / 255.0).float().unsqueeze(0).unsqueeze(0).to(self.device)
        return t

    def to_cpu_numpy(self, tensor):
        """Safely brings a GPU tensor back to a standard CPU Numpy array."""
        return tensor.detach().cpu().numpy() if torch.is_tensor(tensor) else tensor

    # ==========================================
    # 4. CORE LOGIC (THE CALLBACK)
    # ==========================================
    def image_callback(self, msg):
        """
        Triggered every time a new image arrives from the camera.
        This contains the entire Visual Odometry pipeline.
        """
        
        # --- Step 1: Parameter Updates ---
        # Fetch latest values (allows live tuning via 'ros2 param set')
        pixel_to_meter = self.get_parameter('pixel_to_meter').value
        motion_threshold = self.get_parameter('motion_threshold').value
        smooth_alpha = self.get_parameter('smooth_alpha').value

        # --- Step 2: Image Conversion & Preprocessing ---
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            # STRICT REQUIREMENT: Resize to 640x480.
            # This ensures the image center aligns with our hardcoded K matrix (cx=320, cy=240).
            frame = cv2.resize(frame, (640, 480)) 
        except Exception as e:
            self.get_logger().error(f"Image conversion error: {e}")
            return

        # --- Step 3: Feature Extraction ---
        curr_img_tensor = self.frame_to_tensor(frame)
        curr_feats = self.extractor.extract(curr_img_tensor)
        
        # Unpack dictionary just like the script
        curr_feats = {k:v for k,v in curr_feats.items()}

        # Initialization check: If this is the very first frame, we have nothing to compare to.
        if self.last_feats is None:
            self.last_img_tensor = curr_img_tensor
            self.last_feats = curr_feats
            self.get_logger().info("First frame received. Initialized reference.")
            return

        # --- Step 4: Matching (The Heavy Lifting) ---
        matches_dict = self.matcher({"image0": self.last_feats, "image1": curr_feats})
        
        # 'rbd' removes the batch dimension so we can work with standard arrays
        last_rbd, curr_rbd, matches_rbd = [rbd(x) for x in [self.last_feats, curr_feats, matches_dict]]
        
        kpts0 = self.to_cpu_numpy(last_rbd["keypoints"])
        kpts1 = self.to_cpu_numpy(curr_rbd["keypoints"])
        matches = self.to_cpu_numpy(matches_rbd.get("matches", None))

        t_cam_inc = np.zeros((3,1), dtype=np.float64)
        
        # --- Step 5: Pose Estimation Logic (1:1 Copy of Original Script) ---
        if matches is not None and len(matches) > 0:
            valid = matches[matches[:,0] != -1]
            
            # We need at least 6 points to solve for 3D motion
            if len(valid) > 6:
                pts0 = kpts0[valid[:,0]].astype(np.float32)
                pts1 = kpts1[valid[:,1]].astype(np.float32)

                # A. Calculate Essential Matrix (Geometry Check)
                # This filters out outliers using RANSAC
                E, maskE = cv2.findEssentialMat(pts0, pts1, self.K, method=cv2.RANSAC, prob=0.999, threshold=3.0)
                
                if maskE is None:
                    maskE = np.ones((pts0.shape[0],1), dtype=np.uint8)
                
                inlier = maskE.ravel().astype(bool)
                if inlier.sum() < 6:
                    inlier = np.ones_like(inlier)  

                inlier_pts0 = pts0[inlier]
                inlier_pts1 = pts1[inlier]

                # B. Calculate Optical Flow Statistics (Heuristic Check)
                disps = inlier_pts1 - inlier_pts0
                norms = np.linalg.norm(disps, axis=1)
                
                if len(norms) == 0:
                    median_disp = np.array([0.0, 0.0])
                    avg_disp = 0.0
                else:
                    # Filter extreme flow values
                    lowp = np.percentile(norms, 5)
                    highp = np.percentile(norms, 95)
                    good = (norms >= lowp) & (norms <= highp)
                    if good.sum() < 3:
                        good = np.ones_like(good)
                    median_disp = np.median(disps[good], axis=0)
                    avg_disp = np.median(norms[good])

                # C. Determine Movement
                if avg_disp > motion_threshold:
                    # Method 1: Heuristic Translation (Fast, assumes forward motion)
                    tx = -median_disp[0] * pixel_to_meter
                    ty = -median_disp[1] * pixel_to_meter
                    tz = -np.sign(median_disp[1]) * (avg_disp * pixel_to_meter * 0.6)
                    t_cam_from_median = np.array([[tx],[ty],[tz]], dtype=np.float64)

                    # Method 2: Geometric Recovery (Precise, but can be unstable)
                    use_recover = False
                    E2, mask2 = cv2.findEssentialMat(inlier_pts0, inlier_pts1, self.K, method=cv2.RANSAC, prob=0.999, threshold=3.0)
                    R_est = np.eye(3) 

                    if E2 is not None:
                        _, R_est, t_est, mask_pose = cv2.recoverPose(E2, inlier_pts0, inlier_pts1, self.K)
                        inliers_recover = int(mask_pose.sum()) if mask_pose is not None else 0
                        ratio = inliers_recover / max(1, inlier_pts0.shape[0])
                        
                        # Only trust recoverPose if the solution is very clean (>65% inliers)
                        if ratio > 0.65:
                            t_dir = t_est.astype(np.float64)
                            t_dir = t_dir / (np.linalg.norm(t_dir) + 1e-9)
                            t_cam_from_recover = t_dir * (avg_disp * pixel_to_meter)
                            use_recover = True

                    # Select the best method
                    if use_recover:
                        t_cam_inc = t_cam_from_recover
                    else:
                        t_cam_inc = t_cam_from_median

                    # Apply Smoothing (Exponential Moving Average)
                    self.smoothed_inc = smooth_alpha * self.smoothed_inc + (1.0 - smooth_alpha) * t_cam_inc
                    
                    # Update Global Position (Accumulate the increment)
                    self.pose_t = self.pose_t + self.pose_R @ self.smoothed_inc

                    # Update Global Rotation (Only if we used the geometric method)
                    if use_recover:
                        self.pose_R = R_est @ self.pose_R

        # --- Step 6: Publish Results ---
        self.publish_odometry()

        # --- Step 7: Update History ---
        self.last_img_tensor = curr_img_tensor
        self.last_feats = curr_feats

    # ==========================================
    # 5. PUBLISHING LOGIC
    # ==========================================
    def publish_odometry(self):
        """Constructs and sends the ROS Odometry message."""
        odom_msg = Odometry()
        
        # Headers are required for ROS to know "When" and "Where" this data belongs
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = "odom"       # The fixed world frame
        odom_msg.child_frame_id = "base_link"   # The robot frame

        # Position (XYZ)
        odom_msg.pose.pose.position.x = float(self.pose_t[0])
        odom_msg.pose.pose.position.y = float(self.pose_t[1])
        odom_msg.pose.pose.position.z = float(self.pose_t[2])

        # Orientation (Rotation Matrix -> Quaternion)
        # ROS uses Quaternions (x, y, z, w) for rotation to avoid Gimbal Lock
        r = R.from_matrix(self.pose_R)
        qx, qy, qz, qw = r.as_quat()
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw

        # Publish to /odom topic
        self.odom_pub.publish(odom_msg)

# ==========================================
# 6. ENTRY POINT
# ==========================================
def main(args=None):
    # Initialize the ROS client library
    rclpy.init(args=args)
    
    # Create the node
    node = VisualOdometryNode()
    
    try:
        # Keep the node alive and listening for callbacks
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Cleanup
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()