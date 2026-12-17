"""Real-time 2D top-view LiDAR sector viewer for the SIL dashboard.

Visualizes:
- Live /scan point cloud (all rays + highlighted in-sector detection hits)
- Exact detection sectors matching laser_obstacle_state.py:
    FRONT: [-FrontAngle, +FrontAngle]
    LEFT:  (+SideDeadAngle, +LaserAngle)
    RIGHT: (-LaserAngle, -SideDeadAngle)
- Distance bands: MinRange ~ ResponseDist
- 5-point detection threshold (pts > WarningThreshold, i.e., >= 5 pts) with segmented bars
"""

import math
import cv2 as cv
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Int32

RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0

OBS_NAMES = {
    0: ("CLEAR", (80, 220, 120)),
    1: ("LEFT_OBSTACLE", (60, 140, 255)),
    2: ("RIGHT_OBSTACLE", (60, 140, 255)),
    3: ("CENTER_OBSTACLE", (60, 70, 255)),
}


class LidarSectorViewer(Node):
    def __init__(self):
        super().__init__("lidar_sector_viewer")
        self.declare_parameter("ScanTopic", "/scan")
        self.declare_parameter("StateTopic", "/obstacle_state")
        self.declare_parameter("LaserAngle", 35.0)
        self.declare_parameter("FrontAngle", 3.0)
        self.declare_parameter("SideDeadAngle", 3.0)
        self.declare_parameter("ResponseDist", 0.37)
        self.declare_parameter("MinRange", 0.15)
        self.declare_parameter("WarningThreshold", 4)
        self.declare_parameter("AngleOffsetDeg", 0.0)
        self.declare_parameter("ShowWindow", True)
        self.declare_parameter("WindowPosX", 1120)
        self.declare_parameter("WindowPosY", 390)
        self.declare_parameter("SaveSnapshotPath", "")
        self.declare_parameter("SaveOnHitPath", "")
        self.declare_parameter("PublishDebugImage", False)

        scan_topic = self.get_parameter("ScanTopic").get_parameter_value().string_value
        state_topic = self.get_parameter("StateTopic").get_parameter_value().string_value
        self.laser_angle = self.get_parameter("LaserAngle").get_parameter_value().double_value
        self.front_angle = self.get_parameter("FrontAngle").get_parameter_value().double_value
        self.side_dead = self.get_parameter("SideDeadAngle").get_parameter_value().double_value
        self.resp_dist = self.get_parameter("ResponseDist").get_parameter_value().double_value
        self.min_range = self.get_parameter("MinRange").get_parameter_value().double_value
        self.warn_thresh = self.get_parameter("WarningThreshold").get_parameter_value().integer_value
        self.angle_offset = self.get_parameter("AngleOffsetDeg").get_parameter_value().double_value
        self.show_window = self.get_parameter("ShowWindow").get_parameter_value().bool_value
        self.win_x = self.get_parameter("WindowPosX").get_parameter_value().integer_value
        self.win_y = self.get_parameter("WindowPosY").get_parameter_value().integer_value
        self.snap_path = self.get_parameter("SaveSnapshotPath").get_parameter_value().string_value
        self.hit_snap_path = self.get_parameter("SaveOnHitPath").get_parameter_value().string_value
        self.pub_debug = self.get_parameter("PublishDebugImage").get_parameter_value().bool_value
        self.snap_saved = False
        self.hit_snap_saved = False
        self.win_positioned = False

        self.latest_scan = None
        self.obs_state = 0

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos)
        self.create_subscription(Int32, state_topic, self.on_obs, 1)
        self.pub_img = self.create_publisher(Image, "/debug/lidar_radar", 1) if self.pub_debug else None
        self.timer = self.create_timer(0.05, self.render)
        self.get_logger().info("lidar_sector_viewer started (794x560)")

    def on_scan(self, msg: LaserScan):
        self.latest_scan = msg

    def on_obs(self, msg: Int32):
        self.obs_state = int(msg.data)

    def polar_to_px(self, dist: float, angle_deg: float, cx: int, cy: int, ppm: float):
        # Forward (0 deg) = UP (-y on image), Left (+deg) = LEFT (-x on image)
        rad = angle_deg * DEG2RAD
        x = cx - dist * math.sin(rad) * ppm
        y = cy - dist * math.cos(rad) * ppm
        return int(round(x)), int(round(y))

    def draw_sector(self, img, cx, cy, r_min_px, r_max_px, a_start_deg, a_end_deg, fill_bgr, alpha, border_bgr):
        pts_outer = []
        pts_inner = []
        steps = max(8, int(abs(a_end_deg - a_start_deg)))
        for k in range(steps + 1):
            ang = a_start_deg + (a_end_deg - a_start_deg) * k / steps
            rad = ang * DEG2RAD
            pts_outer.append((int(round(cx - r_max_px * math.sin(rad))), int(round(cy - r_max_px * math.cos(rad)))))
            pts_inner.append((int(round(cx - r_min_px * math.sin(rad))), int(round(cy - r_min_px * math.cos(rad)))))
        poly = np.array(pts_outer + list(reversed(pts_inner)), dtype=np.int32)
        overlay = img.copy()
        cv.fillPoly(overlay, [poly], fill_bgr)
        cv.addWeighted(overlay, alpha, img, 1.0 - alpha, 0, img)
        cv.polylines(img, [poly], True, border_bgr, 1, cv.LINE_AA)

    def draw_threshold_bar(self, canvas, x0, y0, label, count, req_pts, hit):
        color = (70, 90, 255) if hit else (80, 210, 140)
        cv.putText(canvas, f"{label:<5}", (x0, y0), cv.FONT_HERSHEY_SIMPLEX, 0.55, (230, 235, 242), 1, cv.LINE_AA)
        # Draw 5 discrete blocks so the >=5 point threshold is immediately readable
        bx = x0 + 68
        for i in range(req_pts):
            filled = i < count
            c_fill = (60, 80, 255) if (filled and hit) else ((60, 210, 255) if filled else (45, 52, 66))
            cv.rectangle(canvas, (bx + i * 24, y0 - 15), (bx + i * 24 + 19, y0 + 2), c_fill, -1)
            cv.rectangle(canvas, (bx + i * 24, y0 - 15), (bx + i * 24 + 19, y0 + 2), (110, 120, 140), 1)
        status = f"{count:2d}/{req_pts}" + (" HIT!" if hit else "")
        cv.putText(canvas, status, (bx + req_pts * 24 + 8, y0), cv.FONT_HERSHEY_SIMPLEX, 0.52, color, 2 if hit else 1, cv.LINE_AA)

    def render(self):
        W, H = 794, 560
        canvas = np.full((H, W, 3), (20, 24, 32), dtype=np.uint8)

        # Radar center (left portion) & info panel (right portion)
        cx, cy = 245, 425
        ppm = 310.0  # 1.0 m = 310 px (ResponseDist=0.37m -> ~115 px radius)
        r_min_px = int(round(self.min_range * ppm))
        r_resp_px = int(round(self.resp_dist * ppm))

        # Top header bar
        cv.rectangle(canvas, (0, 0), (W, 42), (30, 36, 48), -1)
        cv.putText(
            canvas,
            "2D LiDAR SECTOR MONITOR (Top-View)",
            (14, 28),
            cv.FONT_HERSHEY_SIMPLEX,
            0.66,
            (235, 240, 248),
            2,
            cv.LINE_AA,
        )

        # Distance grid rings
        for dist_m, lbl, col, ang_deg in [
            (0.15, "0.15m", (110, 118, 136), -45.0),
            (self.resp_dist, f"{self.resp_dist:.2f}m", (0, 210, 255), -52.0),
            (0.75, "0.75m", (65, 74, 90), -25.0),
            (1.10, "1.10m", (55, 62, 76), -12.0),
        ]:
            r_px = int(round(dist_m * ppm))
            thickness = 2 if abs(dist_m - self.resp_dist) < 1e-3 else 1
            cv.circle(canvas, (cx, cy), r_px, col, thickness, cv.LINE_AA)
            lx, ly = self.polar_to_px(dist_m, ang_deg, cx, cy, ppm)
            cv.putText(canvas, lbl, (lx + 4, ly + 4), cv.FONT_HERSHEY_SIMPLEX, 0.42, col, 1, cv.LINE_AA)

        # Crosshair axes
        cv.line(canvas, (cx, 52), (cx, H - 15), (45, 52, 65), 1)
        cv.line(canvas, (15, cy), (475, cy), (45, 52, 65), 1)
        cv.putText(canvas, "FRONT (0 deg)", (cx - 48, 66), cv.FONT_HERSHEY_SIMPLEX, 0.45, (150, 165, 185), 1, cv.LINE_AA)
        cv.putText(canvas, "LEFT (+)", (20, cy - 8), cv.FONT_HERSHEY_SIMPLEX, 0.45, (150, 165, 185), 1, cv.LINE_AA)
        cv.putText(canvas, "RIGHT (-)", (405, cy - 8), cv.FONT_HERSHEY_SIMPLEX, 0.45, (150, 165, 185), 1, cv.LINE_AA)

        # Parse /scan rays identically to laser_obstacle_state.py
        left_pts, front_pts, right_pts, other_pts = [], [], [], []
        if self.latest_scan is not None:
            sc = self.latest_scan
            ranges = np.asarray(sc.ranges, dtype=np.float32)
            for i in range(len(ranges)):
                dist = float(ranges[i])
                if not math.isfinite(dist) or dist <= 0.01:
                    continue
                ang = (sc.angle_min + sc.angle_increment * i) * RAD2DEG + self.angle_offset
                ang = ((ang + 180.0) % 360.0) - 180.0
                in_range = self.min_range < dist < self.resp_dist
                if in_range and abs(ang) <= self.front_angle:
                    front_pts.append((dist, ang))
                elif in_range and self.side_dead < ang < self.laser_angle:
                    left_pts.append((dist, ang))
                elif in_range and -self.laser_angle < ang < -self.side_dead:
                    right_pts.append((dist, ang))
                elif dist <= 1.35:
                    other_pts.append((dist, ang))

        req_pts = self.warn_thresh + 1  # > WarningThreshold(4) => >= 5 pts
        left_hit = len(left_pts) > self.warn_thresh
        front_hit = len(front_pts) > self.warn_thresh
        right_hit = len(right_pts) > self.warn_thresh

        # Draw 3 detection sectors
        self.draw_sector(
            canvas, cx, cy, r_min_px, r_resp_px,
            self.side_dead, self.laser_angle,
            (50, 60, 230) if left_hit else (50, 140, 100),
            0.40 if left_hit else 0.18,
            (80, 100, 255) if left_hit else (70, 180, 130),
        )
        self.draw_sector(
            canvas, cx, cy, r_min_px, r_resp_px,
            -self.front_angle, self.front_angle,
            (40, 50, 255) if front_hit else (70, 150, 160),
            0.45 if front_hit else 0.22,
            (90, 100, 255) if front_hit else (100, 190, 210),
        )
        self.draw_sector(
            canvas, cx, cy, r_min_px, r_resp_px,
            -self.laser_angle, -self.side_dead,
            (50, 60, 230) if right_hit else (50, 140, 100),
            0.40 if right_hit else 0.18,
            (80, 100, 255) if right_hit else (70, 180, 130),
        )

        # Draw non-trigger LiDAR points (subtle cyan/gray dots)
        for dist, ang in other_pts:
            px, py = self.polar_to_px(dist, ang, cx, cy, ppm)
            if 10 <= px < 480 and 48 <= py < H - 10:
                cv.circle(canvas, (px, py), 2, (165, 190, 200), -1, cv.LINE_AA)

        # Draw IN-SECTOR LiDAR hit points (bright highlighted dots so user can count >= 5 pts!)
        for dist, ang in left_pts + front_pts + right_pts:
            px, py = self.polar_to_px(dist, ang, cx, cy, ppm)
            if 10 <= px < 480 and 48 <= py < H - 10:
                cv.circle(canvas, (px, py), 5, (0, 230, 255), -1, cv.LINE_AA)
                cv.circle(canvas, (px, py), 5, (40, 40, 255), 1, cv.LINE_AA)

        # Draw Yahboomcar footprint at center (0.16m x 0.135m scaled)
        car_w = int(round(0.135 * ppm / 2))
        car_l = int(round(0.160 * ppm / 2))
        cv.rectangle(canvas, (cx - car_w, cy - car_l), (cx + car_w, cy + car_l), (210, 215, 225), 2)
        # Forward heading arrow
        cv.arrowedLine(canvas, (cx, cy), (cx, cy - car_l - 12), (80, 255, 140), 2, tipLength=0.35)

        # Right-side Telemetry & Threshold Panel
        px0 = 492
        cv.line(canvas, (482, 42), (482, H), (50, 58, 72), 1)

        state_name, state_col = OBS_NAMES.get(self.obs_state, ("UNKNOWN", (180, 180, 180)))
        cv.putText(canvas, "OBSTACLE STATE", (px0, 78), cv.FONT_HERSHEY_SIMPLEX, 0.52, (150, 165, 185), 1, cv.LINE_AA)
        cv.rectangle(canvas, (px0, 88), (W - 14, 134), (34, 40, 52), -1)
        cv.rectangle(canvas, (px0, 88), (W - 14, 134), state_col, 2)
        cv.putText(canvas, f"{state_name} ({self.obs_state})", (px0 + 10, 118), cv.FONT_HERSHEY_SIMPLEX, 0.60, state_col, 2, cv.LINE_AA)

        # Detection criteria block
        cv.putText(canvas, "DETECTION CRITERIA", (px0, 174), cv.FONT_HERSHEY_SIMPLEX, 0.52, (150, 165, 185), 1, cv.LINE_AA)
        cv.putText(canvas, f"- Threshold: pts > {self.warn_thresh} (>= {req_pts} pts)", (px0, 200), cv.FONT_HERSHEY_SIMPLEX, 0.48, (235, 240, 248), 1, cv.LINE_AA)
        cv.putText(canvas, f"- Range: {self.min_range:.2f}m ~ {self.resp_dist:.2f}m", (px0, 224), cv.FONT_HERSHEY_SIMPLEX, 0.48, (235, 240, 248), 1, cv.LINE_AA)
        cv.putText(canvas, f"- Front: +/-{self.front_angle:.0f} deg", (px0, 248), cv.FONT_HERSHEY_SIMPLEX, 0.48, (210, 220, 232), 1, cv.LINE_AA)
        cv.putText(canvas, f"- Side:  +/-({self.side_dead:.0f}~{self.laser_angle:.0f} deg)", (px0, 272), cv.FONT_HERSHEY_SIMPLEX, 0.48, (210, 220, 232), 1, cv.LINE_AA)

        # Live 5-point segmented counters
        cv.putText(canvas, "LIVE SECTOR POINTS", (px0, 316), cv.FONT_HERSHEY_SIMPLEX, 0.52, (150, 165, 185), 1, cv.LINE_AA)
        self.draw_threshold_bar(canvas, px0, 350, "LEFT", len(left_pts), req_pts, left_hit)
        self.draw_threshold_bar(canvas, px0, 388, "FRONT", len(front_pts), req_pts, front_hit)
        self.draw_threshold_bar(canvas, px0, 426, "RIGHT", len(right_pts), req_pts, right_hit)

        # Legend
        cv.putText(canvas, "LEGEND", (px0, 476), cv.FONT_HERSHEY_SIMPLEX, 0.48, (150, 165, 185), 1, cv.LINE_AA)
        cv.circle(canvas, (px0 + 8, 498), 5, (0, 230, 255), -1, cv.LINE_AA)
        cv.circle(canvas, (px0 + 8, 498), 5, (40, 40, 255), 1, cv.LINE_AA)
        cv.putText(canvas, "In-sector hit point", (px0 + 22, 503), cv.FONT_HERSHEY_SIMPLEX, 0.46, (220, 228, 238), 1, cv.LINE_AA)
        cv.circle(canvas, (px0 + 8, 524), 3, (165, 190, 200), -1, cv.LINE_AA)
        cv.putText(canvas, "Outer / wall scan point", (px0 + 22, 529), cv.FONT_HERSHEY_SIMPLEX, 0.46, (170, 185, 200), 1, cv.LINE_AA)

        if self.pub_img is not None and self.latest_scan is not None:
            msg = Image()
            msg.height, msg.width = canvas.shape[:2]
            msg.encoding = "bgr8"
            msg.step = msg.width * 3
            msg.data = canvas.tobytes()
            self.pub_img.publish(msg)

        if self.snap_path and not self.snap_saved and self.latest_scan is not None:
            cv.imwrite(self.snap_path, canvas)
            self.snap_saved = True
        if self.hit_snap_path and not self.hit_snap_saved and (left_hit or front_hit or right_hit) and self.obs_state != 0:
            cv.imwrite(self.hit_snap_path, canvas)
            self.hit_snap_saved = True

        if self.show_window:
            cv.imshow("LiDAR 2D Sector Monitor", canvas)
            if not self.win_positioned and self.win_x >= 0 and self.win_y >= 0:
                cv.moveWindow("LiDAR 2D Sector Monitor", self.win_x, self.win_y)
                self.win_positioned = True
            cv.waitKey(1)


def main():
    rclpy.init()
    node = LidarSectorViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
