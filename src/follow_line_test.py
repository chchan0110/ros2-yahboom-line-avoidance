"""ROS2 camera-based PID line following + 5-state FSM obstacle avoidance node.

Supports two input modes via ROS2 parameters:
  1) Real Yahboomcar hardware mode (default: UseImageTopic=False)
     Reads frames from cv2.VideoCapture(0) and uses colorHSV.text / mouse ROI.
  2) 3D Simulator mode (NVIDIA Isaac Sim / Gazebo: UseImageTopic=True)
     Subscribes directly to sensor_msgs/Image (default: /camera/image_raw)
     without requiring cv_bridge or yahboomcar_astra hardware packages.
"""

import math
import os
import time

import cv2 as cv
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Int32, UInt16


# Optional hardware vendor library fallback so the node runs standalone on sim PCs.
try:
    from yahboomcar_astra.follow_common import (  # type: ignore
        ManyImgs,
        color_follow,
        read_HSV,
        simplePID,
        write_HSV,
    )

    HAS_YAHBOOM_COMMON = True
except ImportError:
    HAS_YAHBOOM_COMMON = False

    class simplePID:
        """Minimal drop-in PID controller matching yahboomcar_astra.follow_common.simplePID."""

        def __init__(self, target, P, I, D):
            self.target = np.array(target, dtype=float)
            self.Kp = np.array(P, dtype=float)
            self.Ki = np.array(I, dtype=float)
            self.Kd = np.array(D, dtype=float)
            self.prev_error = np.zeros_like(self.target)
            self.integral = np.zeros_like(self.target)

        def update(self, current):
            error = np.array(current, dtype=float) - self.target
            self.integral += error
            derivative = error - self.prev_error
            self.prev_error = error
            out = self.Kp * error + self.Ki * self.integral + self.Kd * derivative
            return out.tolist()

    class color_follow:
        """Standalone HSV line-following helper matching yahboomcar_astra.follow_common.color_follow."""

        def Roi_hsv(self, img, roi):
            x0, y0, x1, y1 = [int(v) for v in roi]
            patch = img[y0:y1, x0:x1]
            if patch.size == 0:
                return img, ()
            hsv = cv.cvtColor(patch, cv.COLOR_BGR2HSV)
            h_min, s_min, v_min = np.percentile(hsv.reshape(-1, 3), 5, axis=0)
            h_max, s_max, v_max = np.percentile(hsv.reshape(-1, 3), 95, axis=0)
            lower = (max(0, int(h_min) - 5), max(0, int(s_min) - 20), max(0, int(v_min) - 20))
            upper = (min(179, int(h_max) + 5), min(255, int(s_max) + 20), min(255, int(v_max) + 20))
            return img, (lower, upper)

        def line_follow(self, rgb_img, hsv_range):
            height, width = rgb_img.shape[:2]
            out_img = rgb_img.copy()
            # Focus on lower band of image for line tracking
            roi_top = int(height * 0.55)
            roi_bottom = height
            hsv = cv.cvtColor(rgb_img, cv.COLOR_BGR2HSV)

            lower = np.array(hsv_range[0], dtype=np.uint8)
            upper = np.array(hsv_range[1], dtype=np.uint8)
            if lower[0] <= upper[0]:
                mask = cv.inRange(hsv, lower, upper)
            else:
                # Handle red hue wrap-around (e.g. Hmin=170, Hmax=10)
                mask1 = cv.inRange(hsv, lower, np.array([179, upper[1], upper[2]], dtype=np.uint8))
                mask2 = cv.inRange(hsv, np.array([0, lower[1], lower[2]], dtype=np.uint8), upper)
                mask = cv.bitwise_or(mask1, mask2)

            mask[:roi_top, :] = 0
            mask[roi_bottom:, :] = 0
            kernel = cv.getStructuringElement(cv.MORPH_RECT, (5, 5))
            mask = cv.morphologyEx(mask, cv.MORPH_OPEN, kernel)
            mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, kernel)

            contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)

            # Draw ROI guide box and deadzone center lines (320 +/- 40 px)
            cv.rectangle(out_img, (2, roi_top), (width - 3, roi_bottom - 2), (0, 215, 255), 1)
            cv.putText(out_img, "ROI", (8, roi_top + 18), cv.FONT_HERSHEY_SIMPLEX, 0.5, (0, 215, 255), 1)
            cx_mid = width // 2
            cv.line(out_img, (cx_mid, roi_top), (cx_mid, roi_bottom), (200, 200, 200), 1)
            cv.line(out_img, (cx_mid - 40, roi_top), (cx_mid - 40, roi_bottom), (160, 160, 160), 1)
            cv.line(out_img, (cx_mid + 40, roi_top), (cx_mid + 40, roi_bottom), (160, 160, 160), 1)

            circle = ()
            if contours:
                largest = max(contours, key=cv.contourArea)
                bx, by, bw, bh = cv.boundingRect(largest)
                (cx, cy), radius = cv.minEnclosingCircle(largest)
                if radius >= 5.0:
                    circle = (float(cx), float(cy), float(radius))
                    # Yahboomcar-style bounding box + center marker
                    cv.rectangle(out_img, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)
                    cv.circle(out_img, (int(cx), int(cy)), 5, (0, 0, 255), -1)
                    cv.line(out_img, (int(cx), int(cy)), (cx_mid, int(cy)), (0, 165, 255), 2)
                    cv.putText(
                        out_img,
                        "LINE dx=%+d" % int(cx - cx_mid),
                        (bx, max(roi_top + 18, by - 6)),
                        cv.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        2,
                    )

            binary_bgr = cv.cvtColor(mask, cv.COLOR_GRAY2BGR)
            return out_img, binary_bgr, circle

    def read_HSV(path):
        with open(path, "r", encoding="utf-8") as f:
            vals = [int(x) for x in f.read().replace(",", " ").split()]
        if len(vals) >= 6:
            return ((vals[0], vals[1], vals[2]), (vals[3], vals[4], vals[5]))
        return ()

    def write_HSV(path, hsv_range):
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write(
                "%d,%d,%d,%d,%d,%d\n"
                % (
                    hsv_range[0][0],
                    hsv_range[0][1],
                    hsv_range[0][2],
                    hsv_range[1][0],
                    hsv_range[1][1],
                    hsv_range[1][2],
                )
            )

    def ManyImgs(scale, img_list):
        imgs = img_list[0] if isinstance(img_list, tuple) else img_list
        h = imgs[0].shape[0]
        resized = []
        for im in imgs:
            if im.ndim == 2:
                im = cv.cvtColor(im, cv.COLOR_GRAY2BGR)
            if im.shape[0] != h:
                w = int(im.shape[1] * h / im.shape[0])
                im = cv.resize(im, (w, h))
            resized.append(im)
        combined = np.hstack(resized)
        if scale != 1:
            combined = cv.resize(combined, (0, 0), fx=scale, fy=scale)
        return combined


RAD2DEG = 180.0 / math.pi

# /obstacle_state values from laser_obstacle_state.py
OBSTACLE_CLEAR = 0
OBSTACLE_LEFT = 1
OBSTACLE_RIGHT = 2
OBSTACLE_CENTER = 3

# Avoid FSM state values
FOLLOW = "FOLLOW"
AVOID_TURN_OUT = "AVOID_TURN_OUT"
AVOID_PASS = "AVOID_PASS"
AVOID_RETURN = "AVOID_RETURN"
RECOVER_LINE = "RECOVER_LINE"


def decode_ros_image(msg: Image):
    """Decode sensor_msgs/Image directly with NumPy + OpenCV (avoids cv_bridge NumPy ABI issues)."""
    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc == "bgr8":
        return raw.reshape((msg.height, msg.width, 3)).copy()
    if enc == "rgb8":
        return cv.cvtColor(raw.reshape((msg.height, msg.width, 3)), cv.COLOR_RGB2BGR)
    if enc == "bgra8":
        return cv.cvtColor(raw.reshape((msg.height, msg.width, 4)), cv.COLOR_BGRA2BGR)
    if enc == "rgba8":
        return cv.cvtColor(raw.reshape((msg.height, msg.width, 4)), cv.COLOR_RGBA2BGR)
    if enc == "mono8":
        return cv.cvtColor(raw.reshape((msg.height, msg.width)), cv.COLOR_GRAY2BGR)
    return None


class LineDetect(Node):
    def __init__(self, name="follow_line_test"):
        super().__init__(name)

        # Runtime mode parameters (real hardware vs. simulator)
        self.declare_parameter("UseImageTopic", False)
        self.declare_parameter("ImageTopic", "/camera/image_raw")
        self.declare_parameter("CmdVelTopic", "/cmd_vel")
        self.declare_parameter("StateTopic", "/obstacle_state")
        self.declare_parameter("FlipImage", True)
        self.declare_parameter("UseHsvParam", False)
        self.declare_parameter("AutoStartTracking", False)
        self.declare_parameter("ShowWindow", True)
        self.declare_parameter("WindowScale", 1.0)
        self.declare_parameter("WindowPosX", -1)
        self.declare_parameter("WindowPosY", -1)
        self.declare_parameter("SaveDebugPath", "")
        self.declare_parameter("PublishDebugImage", False)

        self.use_image_topic = self.get_parameter("UseImageTopic").get_parameter_value().bool_value
        image_topic = self.get_parameter("ImageTopic").get_parameter_value().string_value
        cmd_vel_topic = self.get_parameter("CmdVelTopic").get_parameter_value().string_value
        state_topic = self.get_parameter("StateTopic").get_parameter_value().string_value
        self.img_flip = self.get_parameter("FlipImage").get_parameter_value().bool_value
        self.use_hsv_param = self.get_parameter("UseHsvParam").get_parameter_value().bool_value
        self.auto_start = self.get_parameter("AutoStartTracking").get_parameter_value().bool_value
        self.show_window = self.get_parameter("ShowWindow").get_parameter_value().bool_value
        self.window_scale = self.get_parameter("WindowScale").get_parameter_value().double_value
        self.window_pos_x = self.get_parameter("WindowPosX").get_parameter_value().integer_value
        self.window_pos_y = self.get_parameter("WindowPosY").get_parameter_value().integer_value
        self.save_debug_path = self.get_parameter("SaveDebugPath").get_parameter_value().string_value
        self.publish_debug_image = self.get_parameter("PublishDebugImage").get_parameter_value().bool_value
        self.debug_saved = False
        self.window_positioned = False

        # Publishers
        self.pub_cmdVel = self.create_publisher(Twist, cmd_vel_topic, 1)
        self.pub_Buzzer = self.create_publisher(UInt16, "/beep", 1)
        self.pub_Servo1 = self.create_publisher(Int32, "servo_s1", 10)
        self.pub_Servo2 = self.create_publisher(Int32, "servo_s2", 10)
        self.pub_debug_img = (
            self.create_publisher(Image, "/debug/camera_hud", 1)
            if self.publish_debug_image
            else None
        )

        # Subscribers
        self.sub_JoyState = self.create_subscription(Bool, "/JoyState", self.JoyStateCallback, 1)
        self.sub_obstacle = self.create_subscription(Int32, state_topic, self.obstacleCallback, 1)

        self.latest_topic_frame = None
        self.capture = None
        if self.use_image_topic:
            img_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.sub_image = self.create_subscription(
                Image, image_topic, self.imageCallback, img_qos
            )
        else:
            self.capture = cv.VideoCapture(0)

        self.Joy_active = False
        self.img = None
        self.circle = ()
        self.hsv_range = ()
        self.Roi_init = ()
        self.end = 0
        self.Start_state = True
        self.dyn_update = False
        self.Buzzer_state = False
        self.select_flags = False
        self.Track_state = "tracking" if self.auto_start else "identify"
        self.windows_name = "frame"
        self.cols, self.rows = 0, 0
        self.Mouse_XY = (0, 0)
        self.hsv_text = "/root/yahboomcar_ws/src/yahboomcar_astra/yahboomcar_astra/colorHSV.text"

        self.color = color_follow()
        self.scale = 1000
        self.FollowLinePID = (60, 0, 20)
        self.linear = 0.13
        self.PWMServo_X = 0
        self.PWMServo_Y = -75

        self.s1_init_angle = Int32()
        self.s1_init_angle.data = self.PWMServo_X
        self.s2_init_angle = Int32()
        self.s2_init_angle.data = self.PWMServo_Y

        # Obstacle avoid state (5-stage FSM)
        self.obstacle_state = OBSTACLE_CLEAR
        self.last_obstacle_state = OBSTACLE_CLEAR
        self.avoid_state = FOLLOW
        self.avoid_direction = 0
        self.avoid_phase_start = time.time()
        self.last_avoid_finish = 0.0
        self.wait_obstacle_clear = False
        self.last_line_x = 320
        self.active_avoid_linear = 0.10
        self.active_avoid_angular = 0.95
        self.active_avoid_turn_time = 0.90
        self.active_avoid_pass_time = 1.55
        self.active_avoid_return_time = 0.80
        self.active_avoid_recover_linear = 0.08
        self.active_avoid_recover_angular = 0.45
        self.active_avoid_recover_timeout = 2.0
        self.active_avoid_cooldown = 4.0
        self.active_avoid_min_line_radius = 8.0

        self.PID_init()
        self.declare_param()
        self.refresh = False

        self.timer = self.create_timer(0.02, self.on_timer)
        self.get_logger().info(
            "follow_line_test started (mode=%s, yahboom_common=%s, auto_start=%s)"
            % (
                "IMAGE_TOPIC:" + image_topic if self.use_image_topic else "WEBCAM:0",
                HAS_YAHBOOM_COMMON,
                self.auto_start,
            )
        )

    def imageCallback(self, msg):
        frame = decode_ros_image(msg)
        if frame is not None:
            self.latest_topic_frame = frame

    def declare_param(self):
        # HSV
        self.declare_parameter("Hmin", 0)
        self.declare_parameter("Smin", 85)
        self.declare_parameter("Vmin", 126)
        self.declare_parameter("Hmax", 9)
        self.declare_parameter("Smax", 253)
        self.declare_parameter("Vmax", 253)
        self.declare_parameter("BlueRejectEnable", True)
        self.declare_parameter("BlueRejectHmin", 90)
        self.declare_parameter("BlueRejectHmax", 130)
        self.declare_parameter("BlueRejectSmin", 50)
        self.declare_parameter("BlueRejectVmin", 30)

        # PID
        self.declare_parameter("Kp", 60)
        self.declare_parameter("Ki", 0)
        self.declare_parameter("Kd", 20)

        # Line following
        self.declare_parameter("scale", 1000)
        self.declare_parameter("linear", 0.13)
        self.declare_parameter("refresh", False)

        # Timed obstacle avoid motion (SIDE vs CENTER profiles)
        self.declare_parameter("AvoidEnable", True)
        self.declare_parameter("SideAvoidLinear", 0.10)
        self.declare_parameter("SideAvoidAngular", 0.85)
        self.declare_parameter("SideAvoidTurnTime", 0.80)
        self.declare_parameter("SideAvoidPassTime", 1.75)
        self.declare_parameter("SideAvoidReturnTime", 0.70)
        self.declare_parameter("SideAvoidRecoverLinear", 0.08)
        self.declare_parameter("SideAvoidRecoverAngular", 0.40)
        self.declare_parameter("SideAvoidRecoverTimeout", 1.8)
        self.declare_parameter("SideAvoidCooldown", 4.0)
        self.declare_parameter("SideAvoidMinLineRadius", 8.0)

        self.declare_parameter("CenterAvoidLinear", 0.10)
        self.declare_parameter("CenterAvoidAngular", 0.95)
        self.declare_parameter("CenterAvoidTurnTime", 0.95)
        self.declare_parameter("CenterAvoidPassTime", 2.05)
        self.declare_parameter("CenterAvoidReturnTime", 0.85)
        self.declare_parameter("CenterAvoidDirection", -1)
        self.declare_parameter("CenterAvoidRecoverLinear", 0.08)
        self.declare_parameter("CenterAvoidRecoverAngular", 0.45)
        self.declare_parameter("CenterAvoidRecoverTimeout", 2.0)
        self.declare_parameter("CenterAvoidCooldown", 4.0)
        self.declare_parameter("CenterAvoidMinLineRadius", 8.0)

        self.get_param()
        self.pub_Servo2.publish(self.s2_init_angle)
        self.pub_Servo1.publish(self.s1_init_angle)

    def PID_init(self):
        self.PID_controller = simplePID(
            [0, 0],
            [self.FollowLinePID[0] / 1.0 / self.scale, 0],
            [self.FollowLinePID[1] / 1.0 / self.scale, 0],
            [self.FollowLinePID[2] / 1.0 / self.scale, 0],
        )

    def publish_cmd(self, linear, angular):
        twist = Twist()
        twist.linear.x = float(linear)
        twist.angular.z = float(angular)
        self.pub_cmdVel.publish(twist)

    def onMouse(self, event, x, y, flags, param):
        if event == 1:
            self.Track_state = "init"
            self.select_flags = True
            self.Mouse_XY = (x, y)
        if event == 4:
            self.select_flags = False
            self.Track_state = "mouse"
        if self.select_flags is True:
            self.cols = min(self.Mouse_XY[0], x), min(self.Mouse_XY[1], y)
            self.rows = max(self.Mouse_XY[0], x), max(self.Mouse_XY[1], y)
            self.Roi_init = (self.cols[0], self.cols[1], self.rows[0], self.rows[1])

    def reject_blue_area(self, rgb_img):
        if not self.BlueRejectEnable:
            return rgb_img

        hsv_img = cv.cvtColor(rgb_img, cv.COLOR_BGR2HSV)
        lower = np.array(
            [self.BlueRejectHmin, self.BlueRejectSmin, self.BlueRejectVmin],
            dtype=np.uint8,
        )
        upper = np.array([self.BlueRejectHmax, 255, 255], dtype=np.uint8)
        blue_mask = cv.inRange(hsv_img, lower, upper)

        filtered_img = rgb_img.copy()
        filtered_img[blue_mask > 0] = (0, 0, 0)
        return filtered_img

    def obstacleCallback(self, msg):
        if not isinstance(msg, Int32):
            return
        self.obstacle_state = msg.data
        if self.obstacle_state == OBSTACLE_CLEAR:
            self.wait_obstacle_clear = False
        if self.obstacle_state != self.last_obstacle_state:
            self.get_logger().info("obstacle_state=%d" % self.obstacle_state)
        self.last_obstacle_state = self.obstacle_state

    def start_avoid(self, obstacle_state):
        if obstacle_state == OBSTACLE_LEFT:
            # Obstacle is on the left, so avoid to the right.
            self.avoid_direction = -1
            profile = "SIDE"
        elif obstacle_state == OBSTACLE_RIGHT:
            # Obstacle is on the right, so avoid to the left.
            self.avoid_direction = 1
            profile = "SIDE"
        else:
            # Center obstacle: choose configured first direction.
            self.avoid_direction = 1 if self.CenterAvoidDirection >= 0 else -1
            profile = "CENTER"

        if profile == "CENTER":
            self.active_avoid_linear = self.CenterAvoidLinear
            self.active_avoid_angular = self.CenterAvoidAngular
            self.active_avoid_turn_time = self.CenterAvoidTurnTime
            self.active_avoid_pass_time = self.CenterAvoidPassTime
            self.active_avoid_return_time = self.CenterAvoidReturnTime
            self.active_avoid_recover_linear = self.CenterAvoidRecoverLinear
            self.active_avoid_recover_angular = self.CenterAvoidRecoverAngular
            self.active_avoid_recover_timeout = self.CenterAvoidRecoverTimeout
            self.active_avoid_cooldown = self.CenterAvoidCooldown
            self.active_avoid_min_line_radius = self.CenterAvoidMinLineRadius
        else:
            self.active_avoid_linear = self.SideAvoidLinear
            self.active_avoid_angular = self.SideAvoidAngular
            self.active_avoid_turn_time = self.SideAvoidTurnTime
            self.active_avoid_pass_time = self.SideAvoidPassTime
            self.active_avoid_return_time = self.SideAvoidReturnTime
            self.active_avoid_recover_linear = self.SideAvoidRecoverLinear
            self.active_avoid_recover_angular = self.SideAvoidRecoverAngular
            self.active_avoid_recover_timeout = self.SideAvoidRecoverTimeout
            self.active_avoid_cooldown = self.SideAvoidCooldown
            self.active_avoid_min_line_radius = self.SideAvoidMinLineRadius

        self.avoid_state = AVOID_TURN_OUT
        self.avoid_phase_start = time.time()
        self.wait_obstacle_clear = True
        self.PID_init()
        self.get_logger().info(
            "start avoid: obstacle=%d direction=%d profile=%s linear=%.2f angular=%.2f "
            "turn=%.2f pass=%.2f return=%.2f recover=%.2f cooldown=%.2f"
            % (
                obstacle_state,
                self.avoid_direction,
                profile,
                self.active_avoid_linear,
                self.active_avoid_angular,
                self.active_avoid_turn_time,
                self.active_avoid_pass_time,
                self.active_avoid_return_time,
                self.active_avoid_recover_timeout,
                self.active_avoid_cooldown,
            )
        )

    def set_avoid_phase(self, phase):
        self.avoid_state = phase
        self.avoid_phase_start = time.time()
        self.get_logger().info("avoid phase: %s" % phase)

    def finish_avoid(self):
        self.avoid_state = FOLLOW
        self.avoid_direction = 0
        self.last_avoid_finish = time.time()
        self.PID_init()
        self.get_logger().info("finish avoid, back to line follow")

    def run_avoid_motion(self, color_radius):
        elapsed = time.time() - self.avoid_phase_start

        if self.avoid_state == AVOID_TURN_OUT:
            self.publish_cmd(
                self.active_avoid_linear,
                self.avoid_direction * self.active_avoid_angular,
            )
            if elapsed >= self.active_avoid_turn_time:
                self.set_avoid_phase(AVOID_PASS)
            return

        if self.avoid_state == AVOID_PASS:
            self.publish_cmd(self.active_avoid_linear, 0.0)
            if elapsed >= self.active_avoid_pass_time:
                self.set_avoid_phase(AVOID_RETURN)
            return

        if self.avoid_state == AVOID_RETURN:
            self.publish_cmd(
                self.active_avoid_linear,
                -self.avoid_direction * self.active_avoid_angular,
            )
            if elapsed >= self.active_avoid_return_time:
                self.set_avoid_phase(RECOVER_LINE)
            return

        if self.avoid_state == RECOVER_LINE:
            if color_radius >= self.active_avoid_min_line_radius:
                self.finish_avoid()
                return

            self.publish_cmd(
                self.active_avoid_recover_linear,
                -self.avoid_direction * self.active_avoid_recover_angular,
            )
            if elapsed >= self.active_avoid_recover_timeout:
                self.publish_cmd(0.0, 0.0)
                self.finish_avoid()
            return

    def execute(self, point_x, color_radius):
        self.Start_state = True
        now = time.time()

        if (
            self.AvoidEnable
            and self.avoid_state == FOLLOW
            and self.obstacle_state != OBSTACLE_CLEAR
            and not self.wait_obstacle_clear
            and now - self.last_avoid_finish >= self.active_avoid_cooldown
        ):
            self.start_avoid(self.obstacle_state)

        if self.avoid_state != FOLLOW:
            self.run_avoid_motion(color_radius)
            return

        if color_radius == 0:
            self.publish_cmd(0.0, 0.0)
            return

        self.last_line_x = point_x

        twist = Twist()
        [z_Pid, _] = self.PID_controller.update([(point_x - 320) * 1.0 / 16, 0])
        if self.use_image_topic:
            # Standard simulator camera (FlipImage=False): line on right (x>320) -> turn right (-z)
            twist.angular.z = z_Pid if self.img_flip else -z_Pid
        else:
            twist.angular.z = -z_Pid if self.img_flip else z_Pid
        twist.linear.x = self.linear

        if self.Buzzer_state is True:
            b = UInt16()
            b.data = 0
            for _ in range(3):
                self.pub_Buzzer.publish(b)
            self.Buzzer_state = False

        if abs(point_x - 320) < 40:
            twist.angular.z = 0.0

        self.pub_cmdVel.publish(twist)

    def process(self, rgb_img, action):
        binary = []
        rgb_img = cv.resize(rgb_img, (640, 480))

        if self.img_flip is True:
            rgb_img = cv.flip(rgb_img, 1)

        if action == 32:
            self.Track_state = "tracking"
        elif action == ord("i") or action == 105:
            self.Track_state = "identify"
        elif action == ord("r") or action == 114:
            self.Reset()
        elif action == ord("q") or action == 113:
            self.publish_cmd(0.0, 0.0)

        if self.use_hsv_param:
            self.hsv_range = (
                (self.Hmin, self.Smin, self.Vmin),
                (self.Hmax, self.Smax, self.Vmax),
            )
        elif self.Track_state == "init":
            if self.show_window:
                cv.namedWindow(self.windows_name, cv.WINDOW_AUTOSIZE)
                cv.setMouseCallback(self.windows_name, self.onMouse, 0)
            if self.select_flags is True:
                cv.line(rgb_img, self.cols, self.rows, (255, 0, 0), 2)
                cv.rectangle(rgb_img, self.cols, self.rows, (0, 255, 0), 2)
                if (
                    self.Roi_init[0] != self.Roi_init[2]
                    and self.Roi_init[1] != self.Roi_init[3]
                ):
                    rgb_img, self.hsv_range = self.color.Roi_hsv(rgb_img, self.Roi_init)
                    self.dyn_update = True
            else:
                self.Track_state = "init"
        elif self.Track_state == "identify":
            if os.path.exists(self.hsv_text):
                self.hsv_range = read_HSV(self.hsv_text)
            else:
                self.hsv_range = (
                    (self.Hmin, self.Smin, self.Vmin),
                    (self.Hmax, self.Smax, self.Vmax),
                )

        if self.Track_state != "init" and len(self.hsv_range) != 0:
            line_img = self.reject_blue_area(rgb_img)
            rgb_img, binary, self.circle = self.color.line_follow(line_img, self.hsv_range)
            if self.dyn_update is True:
                write_HSV(self.hsv_text, self.hsv_range)
                self.set_parameters(
                    [
                        rclpy.parameter.Parameter("Hmin", rclpy.Parameter.Type.INTEGER, self.hsv_range[0][0]),
                        rclpy.parameter.Parameter("Smin", rclpy.Parameter.Type.INTEGER, self.hsv_range[0][1]),
                        rclpy.parameter.Parameter("Vmin", rclpy.Parameter.Type.INTEGER, self.hsv_range[0][2]),
                        rclpy.parameter.Parameter("Hmax", rclpy.Parameter.Type.INTEGER, self.hsv_range[1][0]),
                        rclpy.parameter.Parameter("Smax", rclpy.Parameter.Type.INTEGER, self.hsv_range[1][1]),
                        rclpy.parameter.Parameter("Vmax", rclpy.Parameter.Type.INTEGER, self.hsv_range[1][2]),
                    ]
                )
                self.dyn_update = False

        point_x = 0
        color_radius = 0
        if len(self.circle) != 0:
            point_x = self.circle[0]
            color_radius = self.circle[2]

        if self.Track_state == "tracking":
            self.execute(point_x, color_radius)
        else:
            if self.Start_state is True:
                self.Start_state = False

        return rgb_img, binary

    def on_timer(self):
        self.get_param()

        if self.use_image_topic:
            if self.latest_topic_frame is None:
                return
            frame = self.latest_topic_frame.copy()
        else:
            ret, frame = self.capture.read()
            if not ret or frame is None:
                self.publish_cmd(0.0, 0.0)
                return

        action = (cv.waitKey(10) & 0xFF) if self.show_window else 255
        frame, binary = self.process(frame, action)

        start = time.time()
        fps = 0 if self.end == 0 else 1 / max(start - self.end, 0.001)
        self.end = start

        obs_names = {0: "CLEAR", 1: "LEFT", 2: "RIGHT", 3: "CENTER"}
        hud = "FPS:%2d | FSM:%s | OBS:%s(%d)" % (
            int(fps),
            self.avoid_state,
            obs_names.get(self.obstacle_state, "?"),
            self.obstacle_state,
        )
        # Dark semi-opaque HUD banner for clear readability on bright backgrounds
        cv.rectangle(frame, (0, 0), (frame.shape[1], 38), (20, 24, 32), -1)
        hud_color = (80, 255, 130) if self.avoid_state == FOLLOW else (0, 190, 255)
        cv.putText(frame, hud, (12, 26), cv.FONT_HERSHEY_SIMPLEX, 0.62, hud_color, 2)

        if len(binary) != 0:
            cv.putText(binary, "HSV MASK (Green Tape)", (12, 26), cv.FONT_HERSHEY_SIMPLEX, 0.62, (80, 255, 130), 2)
            full_disp = ManyImgs(1, ([frame, binary]))
            disp = ManyImgs(self.window_scale, ([frame, binary]))
        else:
            full_disp = frame
            disp = frame if self.window_scale == 1.0 else cv.resize(frame, (0, 0), fx=self.window_scale, fy=self.window_scale)

        if self.pub_debug_img is not None:
            dbg_msg = Image()
            dbg_msg.height, dbg_msg.width = full_disp.shape[:2]
            dbg_msg.encoding = "bgr8"
            dbg_msg.step = dbg_msg.width * 3
            dbg_msg.data = full_disp.tobytes()
            self.pub_debug_img.publish(dbg_msg)

        if self.save_debug_path and not self.debug_saved and self.obstacle_state != OBSTACLE_CLEAR and len(self.circle) != 0:
            os.makedirs(os.path.dirname(self.save_debug_path) or ".", exist_ok=True)
            cv.imwrite(self.save_debug_path, full_disp)
            self.debug_saved = True

        if self.show_window:
            cv.imshow("frame", disp)
            if not self.window_positioned and self.window_pos_x >= 0 and self.window_pos_y >= 0:
                cv.moveWindow("frame", self.window_pos_x, self.window_pos_y)
                self.window_positioned = True

        if action == ord("q") or action == 113:
            self.publish_cmd(0.0, 0.0)
            if self.capture is not None:
                self.capture.release()
            cv.destroyAllWindows()

    def JoyStateCallback(self, msg):
        if not isinstance(msg, Bool):
            return
        self.Joy_active = False

    def registerScan(self, scan_data):
        if not isinstance(scan_data, LaserScan):
            return

    def Reset(self):
        self.PID_init()
        self.Track_state = "init"
        self.hsv_range = ()
        self.Joy_active = False
        self.Mouse_XY = (0, 0)
        self.obstacle_state = OBSTACLE_CLEAR
        self.avoid_state = FOLLOW
        self.avoid_direction = 0
        self.wait_obstacle_clear = False
        self.publish_cmd(0.0, 0.0)
        self.get_logger().info("Reset success")

    def get_param(self):
        self.Hmin = self.get_parameter("Hmin").get_parameter_value().integer_value
        self.Smin = self.get_parameter("Smin").get_parameter_value().integer_value
        self.Vmin = self.get_parameter("Vmin").get_parameter_value().integer_value
        self.Hmax = self.get_parameter("Hmax").get_parameter_value().integer_value
        self.Smax = self.get_parameter("Smax").get_parameter_value().integer_value
        self.Vmax = self.get_parameter("Vmax").get_parameter_value().integer_value
        self.BlueRejectEnable = self.get_parameter("BlueRejectEnable").get_parameter_value().bool_value
        self.BlueRejectHmin = self.get_parameter("BlueRejectHmin").get_parameter_value().integer_value
        self.BlueRejectHmax = self.get_parameter("BlueRejectHmax").get_parameter_value().integer_value
        self.BlueRejectSmin = self.get_parameter("BlueRejectSmin").get_parameter_value().integer_value
        self.BlueRejectVmin = self.get_parameter("BlueRejectVmin").get_parameter_value().integer_value

        self.Kd = self.get_parameter("Kd").get_parameter_value().integer_value
        self.Ki = self.get_parameter("Ki").get_parameter_value().integer_value
        self.Kp = self.get_parameter("Kp").get_parameter_value().integer_value
        self.FollowLinePID = (self.Kp, self.Ki, self.Kd)

        self.scale = self.get_parameter("scale").get_parameter_value().integer_value
        self.linear = self.get_parameter("linear").get_parameter_value().double_value
        self.refresh = self.get_parameter("refresh").get_parameter_value().bool_value

        self.AvoidEnable = self.get_parameter("AvoidEnable").get_parameter_value().bool_value
        self.SideAvoidLinear = self.get_parameter("SideAvoidLinear").get_parameter_value().double_value
        self.SideAvoidAngular = self.get_parameter("SideAvoidAngular").get_parameter_value().double_value
        self.SideAvoidTurnTime = self.get_parameter("SideAvoidTurnTime").get_parameter_value().double_value
        self.SideAvoidPassTime = self.get_parameter("SideAvoidPassTime").get_parameter_value().double_value
        self.SideAvoidReturnTime = self.get_parameter("SideAvoidReturnTime").get_parameter_value().double_value
        self.SideAvoidRecoverLinear = self.get_parameter("SideAvoidRecoverLinear").get_parameter_value().double_value
        self.SideAvoidRecoverAngular = self.get_parameter("SideAvoidRecoverAngular").get_parameter_value().double_value
        self.SideAvoidRecoverTimeout = self.get_parameter("SideAvoidRecoverTimeout").get_parameter_value().double_value
        self.SideAvoidCooldown = self.get_parameter("SideAvoidCooldown").get_parameter_value().double_value
        self.SideAvoidMinLineRadius = self.get_parameter("SideAvoidMinLineRadius").get_parameter_value().double_value

        self.CenterAvoidLinear = self.get_parameter("CenterAvoidLinear").get_parameter_value().double_value
        self.CenterAvoidAngular = self.get_parameter("CenterAvoidAngular").get_parameter_value().double_value
        self.CenterAvoidTurnTime = self.get_parameter("CenterAvoidTurnTime").get_parameter_value().double_value
        self.CenterAvoidPassTime = self.get_parameter("CenterAvoidPassTime").get_parameter_value().double_value
        self.CenterAvoidReturnTime = self.get_parameter("CenterAvoidReturnTime").get_parameter_value().double_value
        self.CenterAvoidDirection = self.get_parameter("CenterAvoidDirection").get_parameter_value().integer_value
        self.CenterAvoidRecoverLinear = self.get_parameter("CenterAvoidRecoverLinear").get_parameter_value().double_value
        self.CenterAvoidRecoverAngular = self.get_parameter("CenterAvoidRecoverAngular").get_parameter_value().double_value
        self.CenterAvoidRecoverTimeout = self.get_parameter("CenterAvoidRecoverTimeout").get_parameter_value().double_value
        self.CenterAvoidCooldown = self.get_parameter("CenterAvoidCooldown").get_parameter_value().double_value
        self.CenterAvoidMinLineRadius = self.get_parameter("CenterAvoidMinLineRadius").get_parameter_value().double_value


def main():
    rclpy.init()
    linedetect = LineDetect("follow_line_test")
    try:
        rclpy.spin(linedetect)
    except KeyboardInterrupt:
        pass
    finally:
        linedetect.publish_cmd(0.0, 0.0)
        if linedetect.capture is not None:
            linedetect.capture.release()
        cv.destroyAllWindows()
        linedetect.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
