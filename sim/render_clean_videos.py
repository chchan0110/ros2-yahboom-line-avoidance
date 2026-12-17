"""Render SIL demo videos and GIFs directly from ROS 2 image topics.

  - /chase_camera/image_raw -> docs/media/sim-3d-chase.{mp4,gif}
  - /debug/camera_hud       -> docs/media/sim-camera-hud.{mp4,gif}
  - /debug/lidar_radar      -> docs/media/sim-lidar-radar.{mp4,gif}
  - Combined 3-panel layout -> docs/media/demo-avoidance.{mp4,gif}
"""

import math
import os
import subprocess
import time

import cv2 as cv
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def decode_bgr(msg: Image):
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc == "bgr8":
        return raw.reshape((msg.height, msg.width, 3)).copy()
    if enc == "rgb8":
        return cv.cvtColor(raw.reshape((msg.height, msg.width, 3)), cv.COLOR_RGB2BGR)
    return None


def make_combined(chase_bgr, cam_bgr, lidar_bgr):
    """Build a crisp 1600x760 borderless 3-panel SIL dashboard."""
    # Left panel: 3D Chase View (880x760, subtle top title badge)
    left = cv.resize(chase_bgr, (880, 760), interpolation=cv.INTER_AREA)
    cv.rectangle(left, (0, 0), (880, 38), (20, 24, 32), -1)
    cv.putText(
        left,
        "GAZEBO 3D SIL VIEW (Yahboom MicroROS-Pi5 | 3rd-Person Chase)",
        (14, 26),
        cv.FONT_HERSHEY_SIMPLEX,
        0.60,
        (235, 240, 248),
        2,
        cv.LINE_AA,
    )

    # Right-top: Camera Bounding Box + HSV Mask (720x270)
    r_top = cv.resize(cam_bgr, (720, 270), interpolation=cv.INTER_AREA)
    # Right-bottom: 2D LiDAR 5-Point Sector Monitor (720x490)
    r_bot = cv.resize(lidar_bgr, (720, 490), interpolation=cv.INTER_AREA)

    right = np.vstack([r_top, r_bot])
    # Thin crisp divider lines
    cv.line(right, (0, 270), (720, 270), (60, 70, 88), 2)
    combined = np.hstack([left, right])
    cv.line(combined, (880, 0), (880, 760), (60, 70, 88), 2)
    return combined


class CleanVideoRenderer(Node):
    def __init__(self, media_dir: str):
        super().__init__("clean_video_renderer")
        self.media_dir = media_dir
        os.makedirs(media_dir, exist_ok=True)

        self.chase = None
        self.cam = None
        self.lidar = None
        self.last_pos = None
        self.last_move_t = time.time()
        self.started_moving = False
        self.frames_written = 0

        qos_be = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, "/chase_camera/image_raw", self.on_chase, qos_be)
        self.create_subscription(Image, "/debug/camera_hud", self.on_cam, 2)
        self.create_subscription(Image, "/debug/lidar_radar", self.on_lidar, 2)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_odom, 10)

        self.fps = 20.0
        fourcc = cv.VideoWriter_fourcc(*"mp4v")
        self.paths = {
            "chase": os.path.join(media_dir, "sim-3d-chase.mp4"),
            "cam": os.path.join(media_dir, "sim-camera-hud.mp4"),
            "lidar": os.path.join(media_dir, "sim-lidar-radar.mp4"),
            "combined": os.path.join(media_dir, "demo-avoidance.mp4"),
        }
        self.tmp_paths = {k: v.replace(".mp4", ".raw.mp4") for k, v in self.paths.items()}
        self.writers = {
            "chase": cv.VideoWriter(self.tmp_paths["chase"], fourcc, self.fps, (960, 720)),
            "cam": cv.VideoWriter(self.tmp_paths["cam"], fourcc, self.fps, (1280, 480)),
            "lidar": cv.VideoWriter(self.tmp_paths["lidar"], fourcc, self.fps, (794, 560)),
            "combined": cv.VideoWriter(self.tmp_paths["combined"], fourcc, self.fps, (1600, 760)),
        }
        self.timer = self.create_timer(1.0 / self.fps, self.on_tick)
        self.get_logger().info("CleanVideoRenderer ready — waiting for all 3 image streams...")

    def on_chase(self, msg: Image):
        img = decode_bgr(msg)
        if img is not None:
            self.chase = img

    def on_cam(self, msg: Image):
        img = decode_bgr(msg)
        if img is not None:
            self.cam = img

    def on_lidar(self, msg: Image):
        img = decode_bgr(msg)
        if img is not None:
            self.lidar = img

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        now = time.time()
        if self.last_pos is None or math.hypot(p.x - self.last_pos[0], p.y - self.last_pos[1]) > 0.015:
            if self.last_pos is not None:
                self.started_moving = True
            self.last_pos = (p.x, p.y)
            self.last_move_t = now

    def on_tick(self):
        if self.chase is None or self.cam is None or self.lidar is None:
            return
        if not self.started_moving and self.frames_written > 10:
            # Wait until robot begins moving so videos start right with action
            return

        chase_f = cv.resize(self.chase, (960, 720)) if self.chase.shape[:2] != (720, 960) else self.chase
        cam_f = cv.resize(self.cam, (1280, 480)) if self.cam.shape[:2] != (480, 1280) else self.cam
        lidar_f = cv.resize(self.lidar, (794, 560)) if self.lidar.shape[:2] != (560, 794) else self.lidar
        comb_f = make_combined(chase_f, cam_f, lidar_f)

        self.writers["chase"].write(chase_f)
        self.writers["cam"].write(cam_f)
        self.writers["lidar"].write(lidar_f)
        self.writers["combined"].write(comb_f)
        self.frames_written += 1

    def finalize(self):
        for w in self.writers.values():
            w.release()
        print(f"[RENDER] Captured {self.frames_written} synced frames ({self.frames_written / self.fps:.1f}s).", flush=True)

        # Re-encode to web-compatible H.264 MP4 + sharp 2-pass palette GIFs
        gif_specs = {
            "chase": (640, 3.0, 12),
            "cam": (760, 3.0, 12),
            "lidar": (640, 3.0, 12),
            "combined": (920, 3.0, 12),
        }
        for key, final_mp4 in self.paths.items():
            raw_mp4 = self.tmp_paths[key]
            gif_out = final_mp4.replace(".mp4", ".gif")
            pal_png = f"/tmp/pal_{key}.png"
            w_px, speed, fps = gif_specs[key]
            pts = f"{1.0 / speed:.4f}*PTS"

            # Clean H.264 MP4
            subprocess.run(
                [
                    "ffmpeg", "-y", "-loglevel", "error",
                    "-i", raw_mp4,
                    "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p",
                    final_mp4,
                ],
                check=True,
            )
            os.remove(raw_mp4)

            # High-quality lightweight GIF
            vf_base = f"setpts={pts},fps={fps},scale={w_px}:-1:flags=lanczos"
            subprocess.run(
                [
                    "ffmpeg", "-y", "-loglevel", "error",
                    "-i", final_mp4,
                    "-vf", f"{vf_base},palettegen=stats_mode=diff",
                    pal_png,
                ],
                check=True,
            )
            subprocess.run(
                [
                    "ffmpeg", "-y", "-loglevel", "error",
                    "-i", final_mp4, "-i", pal_png,
                    "-lavfi", f"{vf_base}[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=3",
                    gif_out,
                ],
                check=True,
            )
            if os.path.exists(pal_png):
                os.remove(pal_png)
            mp4_mb = os.path.getsize(final_mp4) / (1024 * 1024)
            gif_mb = os.path.getsize(gif_out) / (1024 * 1024)
            print(f"[RENDER] {os.path.basename(final_mp4)} ({mp4_mb:.1f}MB) + {os.path.basename(gif_out)} ({gif_mb:.1f}MB)", flush=True)


def main():
    repo_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    media_dir = os.path.join(repo_dir, "docs", "media")

    rclpy.init()
    node = CleanVideoRenderer(media_dir)
    t_start = time.time()
    max_sec = 120.0

    try:
        while time.time() - t_start < max_sec:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.time()
            if node.started_moving and (now - node.last_move_t) > 5.0:
                print(f"[RENDER] Robot finished course after {now - t_start:.1f}s -> encoding MP4 & GIFs...", flush=True)
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.finalize()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
