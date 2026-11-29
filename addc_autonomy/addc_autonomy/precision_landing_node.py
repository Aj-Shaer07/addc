#!/usr/bin/env python3
"""
precision_landing_node.py - Dedicated Pad Recovery and Precision Landing module.

Features:
- Initializes Picamera2 exclusively upon arriving at home location.
- Falls back to GPS landing if camera fails to initialize.
- Executes Visual Servoing (PID) to lock onto landing pad.
- If pad not found in FOV -> Fallback A: Localized Spiral Search.
- If pad lost during descent due to wash-out below threshold -> Fallback B: Blind descend lock.
"""

import math
import time
import threading
from typing import Optional, Tuple

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped, Point
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data

try:
    from cv_bridge import CvBridge
    CV_BRIDGE_AVAILABLE = True
except ImportError:
    CV_BRIDGE_AVAILABLE = False

try:
    from picamera2 import Picamera2
    PICAMERA2_AVAILABLE = True
except ImportError:
    PICAMERA2_AVAILABLE = False


class PrecisionLandingNode(Node):
    def __init__(self):
        super().__init__('precision_landing_node')

        # Parameters
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('enable_debug_window', False)
        self.declare_parameter('landing_alt_threshold', 0.5) # meters (Washout lock threshold)
        self.declare_parameter('descent_speed', 0.3) # m/s
        self.declare_parameter('spiral_radius_max', 2.0)
        self.declare_parameter('center_threshold', 0.15) # normalized error threshold to allow descent
        self.declare_parameter('recenter_threshold', 0.35) # normalized error threshold to pause descent
        self.declare_parameter('reacquire_trigger_alt', 1.2) # meters (below which loss triggers climb)
        self.declare_parameter('reacquire_target_alt', 2.0) # meters (safe altitude to climb to for reacquisition)
        self.declare_parameter('search_timeout', 20.0) # seconds (max search duration before aborting)
        self.declare_parameter('abort_offset_dist', 1.5) # meters (offset distance from pad center before landing)
        self.declare_parameter('horizontal_gain', 1.0) # proportional gain for horizontal velocity
        
        self.use_sim_time = self.get_parameter('use_sim_time').value
        self.camera_topic = self.get_parameter('camera_topic').value
        self.washout_threshold = float(self.get_parameter('landing_alt_threshold').value)
        self.descent_speed = float(self.get_parameter('descent_speed').value)
        self.spiral_radius_max = float(self.get_parameter('spiral_radius_max').value)
        self.center_threshold = float(self.get_parameter('center_threshold').value)
        self.recenter_threshold = float(self.get_parameter('recenter_threshold').value)
        self.reacquire_trigger_alt = float(self.get_parameter('reacquire_trigger_alt').value)
        self.reacquire_target_alt = float(self.get_parameter('reacquire_target_alt').value)
        self.search_timeout = float(self.get_parameter('search_timeout').value)
        self.abort_offset_dist = float(self.get_parameter('abort_offset_dist').value)
        self.horizontal_gain = float(self.get_parameter('horizontal_gain').value)
        self.enable_gui = str(self.get_parameter('enable_debug_window').value).lower() in ['true', '1', 't']

        if self.enable_gui:
            cv2.namedWindow("Precision Landing HUD", cv2.WINDOW_NORMAL)

        # State Variables
        self.is_active = False
        self.camera_initialized = False
        self.camera_failed = False
        self.current_alt = 10.0
        self.current_local_pos = None
        self.current_yaw = 0.0
        
        self.pad_locked = False
        self.is_descending = False
        self.last_seen_time = 0.0
        
        # Spiral search & Re-acquire state
        self.search_start_time = None
        self.in_climb_reacquire = False
        self.in_spiral_search = False
        self.spiral_start_pos = None
        self.spiral_angle = 0.0
        
        # Washout & Abort state
        self.in_washout_lock = False
        self.in_abort_offset = False
        self.abort_start_time = 0.0
        self.abort_target_pos = None
        self.home_center_pos = None

        # ROS 2 Subscribers
        self.local_pos_sub = self.create_subscription(PoseStamped, '/mavros/local_position/pose', self._local_pos_callback, qos_profile_sensor_data)
        self.state_sub = self.create_subscription(State, '/mavros/state', self._state_callback, qos_profile_sensor_data)
        
        # ROS 2 Publishers (Publishing both unstamped Twist and stamped TwistStamped for MAVROS compatibility)
        self.velocity_pub = self.create_publisher(Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped', 10)
        self.stamped_vel_pub = self.create_publisher(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.landing_cmd_pub = self.create_publisher(String, '/addc/mission/land_cmd', 10)
        self.status_pub = self.create_publisher(String, '/addc/landing/status', 10)

        # ROS 2 Services
        self.start_srv = self.create_service(Trigger, '/addc/landing/start', self._start_landing_cb)
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')

        # Vision Setup
        self.bridge = CvBridge() if CV_BRIDGE_AVAILABLE else None
        self.latest_frame = None
        self.frame_lock = threading.Lock()
        
        self.camera = None
        self.cam_thread = None
        self.image_sub = None

        # Control Loop Timer
        self.control_timer = self.create_timer(0.1, self._control_loop) # 10Hz
        self.get_logger().info("[Landing] Precision Landing Node Initialized (Idle).")

    def _start_landing_cb(self, request, response):
        """Triggered by orchestrator when drone reaches home X,Y."""
        self.get_logger().info("[Landing] Orchestrator triggered precision landing sequence.")
        self.is_active = True
        self.in_spiral_search = False
        self.in_washout_lock = False
        self.in_climb_reacquire = False
        self.in_abort_offset = False
        self.abort_target_pos = None
        self.spiral_angle = 0.0
        self.pad_locked = False
        self.is_descending = False
        self.search_start_time = None
        self.last_seen_time = 0.0

        if self.current_local_pos is not None:
            self.spiral_start_pos = self.current_local_pos
            self.home_center_pos = (self.current_local_pos.x, self.current_local_pos.y)
        else:
            self.spiral_start_pos = None
            self.home_center_pos = (0.0, 0.0)
        
        # Attempt to initialize camera
        success = self._init_camera()
        if not success:
            self.camera_failed = True
            self.get_logger().error("[Landing] CAMERA FALLBACK: Hardware failed to initialize. Triggering blind GPS landing.")
            self._trigger_blind_land()
            response.success = True
            response.message = "Fallback: Blind GPS Landing initiated."
            return response

        response.success = True
        response.message = "Camera initialized. Beginning visual precision descent."
        return response

    def _init_camera(self) -> bool:
        if self.use_sim_time:
            self.get_logger().info(f"[Landing] SIMULATION: Subscribing to {self.camera_topic}")
            self.image_sub = self.create_subscription(Image, self.camera_topic, self._sim_image_callback, 10)
            self.camera_initialized = True
            return True
            
        if not PICAMERA2_AVAILABLE:
            self.get_logger().warn("[Landing] Picamera2 not found. Simulating camera failure.")
            return False

        try:
            self.camera = Picamera2()
            config = self.camera.create_video_configuration(main={"size": (640, 480), "format": "BGR888"})
            self.camera.configure(config)
            self.camera.start()
            time.sleep(1.0)

            self.camera_initialized = True
            self.cam_thread = threading.Thread(target=self._picamera_worker, daemon=True)
            self.cam_thread.start()
            self.get_logger().info("[Landing] Picamera2 hardware started successfully.")
            return True
        except Exception as e:
            self.get_logger().error(f"[Landing] Failed to start Picamera2: {e}")
            return False

    def _picamera_worker(self):
        while self.is_active and self.camera_initialized:
            try:
                frame = self.camera.capture_array()
                if frame is not None:
                    with self.frame_lock:
                        self.latest_frame = frame
            except Exception as e:
                time.sleep(0.1)

    def _sim_image_callback(self, msg: Image):
        if not self.is_active:
            return
        try:
            if CV_BRIDGE_AVAILABLE and self.bridge is not None:
                cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            else:
                cv_img = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, -1))
            with self.frame_lock:
                self.latest_frame = cv_img
        except Exception:
            pass

    def _local_pos_callback(self, msg: PoseStamped):
        self.current_local_pos = msg.pose.position
        self.current_alt = msg.pose.position.z
        q = msg.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
        if self.is_active and self.home_center_pos is None:
            self.home_center_pos = (msg.pose.position.x, msg.pose.position.y)

    def _state_callback(self, msg: State):
        pass

    def _process_vision(self) -> Tuple[bool, float, float]:
        """Simple mock visual detector for the landing pad (e.g., color threshold)."""
        # SITL Robust Fallback: Mock the vision tracking offsets using odometry directly to the EKF local origin (0, 0)
        if getattr(self, 'use_sim_time', False) and self.current_local_pos is not None:
            # P-controller expects error, so distance to the launch pad (0,0 in local frame)
            err_x = 0.0 - self.current_local_pos.x
            err_y = 0.0 - self.current_local_pos.y
            
            # Normalize to [-1.0, 1.0] mimicking image pixel offset ratios
            err_x = max(-1.0, min(1.0, err_x))
            err_y = max(-1.0, min(1.0, err_y))
            
            return True, err_x, err_y

        with self.frame_lock:
            if self.latest_frame is None:
                return False, 0.0, 0.0
            frame = self.latest_frame.copy()

        # Physical Hardware Vision Processing: Color-Agnostic Shape Detector
        h, w = frame.shape[:2]
        center_x = w / 2.0
        center_y = h / 2.0

        # Convert to Grayscale
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # Apply slight blur to reduce noise
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        
        # Canny Edge Detection (Finds sharp transitions regardless of color)
        edges = cv2.Canny(blurred, 50, 150)

        # Dilate edges to close gaps in the square's outline
        kernel = np.ones((5,5), np.uint8)
        closed_edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(closed_edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        best_cnt = None
        max_area = 0

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area > 800:  # Ignore tiny specks of white
                # Approximate polygon to check for square-ish shapes
                peri = cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)
                
                # Check for 4 corners (or close to it)
                if len(approx) >= 4:
                    x, y, w_box, h_box = cv2.boundingRect(approx)
                    aspect_ratio = float(w_box) / h_box
                    
                    # Ensure it's roughly a square and is the largest white square we see
                    if 0.7 <= aspect_ratio <= 1.3 and area > max_area:
                        max_area = area
                        best_cnt = cnt

        if best_cnt is not None:
            # Calculate moments for the true centroid of the white square
            M = cv2.moments(best_cnt)
            if M["m00"] > 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
                
                # Normalize error from -1.0 to 1.0 based on camera center
                err_x = (cx - center_x) / center_x
                err_y = (cy - center_y) / center_y
                
                # Clamp values to prevent aggressive over-correction
                err_x = max(-1.0, min(1.0, err_x))
                err_y = max(-1.0, min(1.0, err_y))
                
                # Draw debug info
                if self.enable_gui:
                    cv2.drawContours(frame, [approx], -1, (0, 255, 0), 3)
                    cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
                    err_mag = math.hypot(err_x, err_y)
                    status_text = "CENTERED (DESCENDING)" if err_mag <= self.center_threshold else "OFF-CENTER (HOLD ALT)"
                    cv2.putText(frame, f"LOCKED: errX={err_x:.2f} errY={err_y:.2f} | {status_text}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
                    cv2.putText(frame, f"ALT: {self.current_alt:.2f}m", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 0), 2)
                
                if self.enable_gui:
                    cv2.imshow("Precision Landing HUD", frame)
                    cv2.waitKey(1)
                
                return True, err_x, err_y

        if self.enable_gui:
            cv2.putText(frame, f"NO PAD DETECTED | ALT: {self.current_alt:.2f}m", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
            cv2.imshow("Precision Landing HUD", frame)
            cv2.waitKey(1)

        # Pad not found in this physical frame
        return False, 0.0, 0.0

    def _publish_velocity(self, vx: float, vy: float, vz: float):
        """Broadcasts velocity commands on both stamped and unstamped MAVROS topics."""
        vel = Twist()
        vel.linear.x = float(vx)
        vel.linear.y = float(vy)
        vel.linear.z = float(vz)
        self.velocity_pub.publish(vel)

        vel_stamped = TwistStamped()
        vel_stamped.header.stamp = self.get_clock().now().to_msg()
        vel_stamped.header.frame_id = "map"
        vel_stamped.twist = vel
        self.stamped_vel_pub.publish(vel_stamped)

    def _trigger_blind_land(self):
        msg = String()
        msg.data = "LAND"
        self.landing_cmd_pub.publish(msg)
        
        # Directly trigger MAVROS LAND if testing standalone
        try:
            if self.set_mode_client.service_is_ready() or self.set_mode_client.wait_for_service(timeout_sec=0.5):
                req = SetMode.Request()
                req.custom_mode = "LAND"
                self.set_mode_client.call_async(req)
                self.get_logger().info("[Landing] Standalone override: Triggered MAVROS LAND mode.")
        except Exception as e:
            self.get_logger().warn(f"[Landing] Failed to call set_mode service: {e}")

        self.publish_status("FALLBACK_BLIND_LAND")
        self.is_active = False

    def publish_status(self, stat: str):
        m = String()
        m.data = stat
        self.status_pub.publish(m)

    def _initiate_abort_offset(self):
        self.in_abort_offset = True
        self.abort_start_time = self.get_clock().now().nanoseconds / 1e9
        self.publish_status("ABORT_TIMEOUT_OFFSET")
        
        if self.current_local_pos is None:
            self.get_logger().warn("[Landing] No local position available for offset abort. Triggering immediate LAND.")
            self._trigger_blind_land()
            return

        cur_x = self.current_local_pos.x
        cur_y = self.current_local_pos.y
        home_x, home_y = self.home_center_pos if self.home_center_pos is not None else (0.0, 0.0)
        
        dx = cur_x - home_x
        dy = cur_y - home_y
        dist = math.hypot(dx, dy)
        
        if dist >= self.abort_offset_dist:
            # Already sufficiently clear of the elevated pad
            self.get_logger().info(f"[Landing] Drone is {dist:.2f}m from pad center (>= {self.abort_offset_dist}m). Triggering LAND on flat ground.")
            self._publish_velocity(0.0, 0.0, 0.0)
            self._trigger_blind_land()
            return
            
        if dist < 0.1:
            # Right at center: offset along current heading
            psi = self.current_yaw
            target_x = home_x + self.abort_offset_dist * math.cos(psi)
            target_y = home_y + self.abort_offset_dist * math.sin(psi)
        else:
            # Move radially outward away from pad center
            target_x = home_x + (dx / dist) * self.abort_offset_dist
            target_y = home_y + (dy / dist) * self.abort_offset_dist
            
        self.abort_target_pos = (target_x, target_y)
        self.get_logger().warn(
            f"[Landing] SEARCH TIMEOUT ({self.search_timeout:.0f}s). Offsetting to ({target_x:.2f}, {target_y:.2f}) "
            f"({self.abort_offset_dist}m clear of elevated pad) before landing."
        )

    def _handle_abort_offset(self):
        if self.abort_target_pos is None or self.current_local_pos is None:
            self._trigger_blind_land()
            return
            
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.abort_start_time > 6.0:
            self.get_logger().warn("[Landing] Abort offset translation timeout. Triggering LAND.")
            self._trigger_blind_land()
            return
            
        target_x, target_y = self.abort_target_pos
        dx = target_x - self.current_local_pos.x
        dy = target_y - self.current_local_pos.y
        dist = math.hypot(dx, dy)
        
        if dist < 0.2:
            self.get_logger().info("[Landing] Reached offset position clear of pad. Triggering LAND.")
            self._publish_velocity(0.0, 0.0, 0.0)
            self._trigger_blind_land()
            return
            
        vx = float(np.clip(dx * 0.8, -0.6, 0.6))
        vy = float(np.clip(dy * 0.8, -0.6, 0.6))
        self._publish_velocity(vx, vy, 0.0)
        self.publish_status("ABORT_TRANSLATING")

    def _control_loop(self):
        if not self.is_active or self.camera_failed:
            return

        now = self.get_clock().now().nanoseconds / 1e9

        # 1. Abort Offset in progress
        if self.in_abort_offset:
            self._handle_abort_offset()
            return

        # 2. Washout Lock (Terminal Touchdown)
        if self.current_alt < self.washout_threshold:
            if not self.in_washout_lock:
                self.get_logger().info(f"[Landing] Alt {self.current_alt:.1f}m < threshold. Engaging WASHOUT LOCK.")
                self.in_washout_lock = True
                self.publish_status("WASHOUT_LOCK")
            
            # Send pure vertical descent
            self._publish_velocity(0.0, 0.0, -self.descent_speed)
            
            # If very close to ground (< 0.25m), trigger ArduPilot native LAND mode for smooth disarm
            if self.current_alt < 0.25:
                self._trigger_blind_land()
            return

        # 3. Vision Processing
        found, err_x, err_y = self._process_vision()

        if found:
            self.pad_locked = True
            self.last_seen_time = now
            self.in_spiral_search = False
            self.in_climb_reacquire = False
            self.search_start_time = None
            
            err_mag = math.hypot(err_x, err_y)

            # Compute horizontal velocities
            if getattr(self, 'use_sim_time', False):
                # In SITL odometry fallback, err_x and err_y are in ENU frame
                vx = float(np.clip(err_x * self.horizontal_gain, -1.0, 1.0))
                vy = float(np.clip(err_y * self.horizontal_gain, -1.0, 1.0))
            else:
                # Camera image coordinates to body frame:
                # -err_y is Body Forward, +err_x is Body Right
                v_fwd = float(np.clip(-err_y * self.horizontal_gain, -1.0, 1.0))
                v_right = float(np.clip(err_x * self.horizontal_gain, -1.0, 1.0))
                psi = self.current_yaw
                vx = v_fwd * math.cos(psi) + v_right * math.sin(psi)
                vy = v_fwd * math.sin(psi) - v_right * math.cos(psi)

            # Centering vs Descent coordination
            if not self.is_descending:
                if err_mag <= self.center_threshold:
                    self.is_descending = True
                    vz = -self.descent_speed
                    self.publish_status("PRECISION_DESCENT")
                else:
                    vz = 0.0 # Hold altitude while centering
                    self.publish_status("CENTERING")
            else:
                # Already descending: check if drift exceeds recenter threshold
                if err_mag > self.recenter_threshold:
                    self.is_descending = False
                    vz = 0.0 # Pause descent to recenter
                    self.publish_status("RECENTERING")
                else:
                    vz = -self.descent_speed
                    self.publish_status("PRECISION_DESCENT")

            self._publish_velocity(vx, vy, vz)
            return

        # 4. Pad Lost or Not Yet Found
        if self.search_start_time is None:
            self.search_start_time = now

        # Check total search timeout (20s)
        if (now - self.search_start_time) > self.search_timeout:
            self.get_logger().warn(f"[Landing] Search timeout ({self.search_timeout:.0f}s) exceeded.")
            self._initiate_abort_offset()
            return

        # Short grace period if pad was recently visible (hover momentarily)
        if self.pad_locked and (now - self.last_seen_time < 1.0) and (self.current_alt >= self.reacquire_trigger_alt):
            self._publish_velocity(0.0, 0.0, 0.0)
            self.publish_status("HOVER_SEARCHING")
            return

        self.pad_locked = False
        self.is_descending = False

        # Climb-to-reacquire if altitude is below safe threshold (< 1.2m)
        if (self.current_alt < self.reacquire_trigger_alt) or self.in_climb_reacquire:
            if self.current_alt >= self.reacquire_target_alt:
                self.in_climb_reacquire = False
                self.get_logger().info(f"[Landing] Reached safe altitude ({self.current_alt:.1f}m). Engaging SPIRAL SEARCH.")
            else:
                if not self.in_climb_reacquire:
                    self.get_logger().warn(f"[Landing] Pad lost at low alt ({self.current_alt:.1f}m < {self.reacquire_trigger_alt}m). Climbing to {self.reacquire_target_alt}m to avoid elevated pad.")
                    self.in_climb_reacquire = True
                    self.in_spiral_search = False
                self.publish_status("CLIMB_REACQUIRE")
                self._publish_velocity(0.0, 0.0, 0.35)
                return

        # 5. Localized Spiral Search (at safe altitude >= 1.2m)
        if not self.in_spiral_search:
            self.get_logger().info("[Landing] Pad not in FOV. Engaging SPIRAL SEARCH at safe altitude.")
            self.in_spiral_search = True
            self.spiral_angle = 0.0
            if self.current_local_pos:
                self.spiral_start_pos = self.current_local_pos

        self.publish_status("SPIRAL_SEARCH")
        radius = min(self.spiral_radius_max, 0.5 + (self.spiral_angle * 0.05))
        vx = -radius * math.sin(self.spiral_angle) * 0.5
        vy = radius * math.cos(self.spiral_angle) * 0.5
        self._publish_velocity(vx, vy, 0.0)
        self.spiral_angle += 0.2

    def destroy_node(self):
        self.is_active = False
        if self.camera is not None:
            try:
                self.camera.stop()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PrecisionLandingNode()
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
