"""SIL telemetry logger and verification report generator.

Records /ground_truth/odom, /obstacle_state and /cmd_vel over a full-course run,
evaluates test cases TC-01 to TC-05, and saves the verification chart to
docs/media/sil-verification-report.png.
"""

import csv
import math
import os
import sys
import time

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mplconfig")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Int32

PILLARS = {
    "LEFT (#1)": (1.40, 0.085),
    "RIGHT (#2)": (3.20, -0.085),
    "CENTER (#3)": (5.50711, 1.85711),
}
PILLAR_RADIUS = 0.06
ROBOT_HALF_WIDTH = 0.075
COLLISION_LIMIT = PILLAR_RADIUS + ROBOT_HALF_WIDTH  # 0.135 m

COURSE_X = [-0.30, 4.80, 5.50711, 5.50711]
COURSE_Y = [0.00, 0.00, 0.70711, 2.95711]


class SilLogger(Node):
    def __init__(self):
        super().__init__("sil_report_logger")
        self.t0 = None
        self.rows = []
        self.obs = 0
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_move_t = time.time()
        self.last_pos = None
        self.started_moving = False

        self.create_subscription(Odometry, "/ground_truth/odom", self.on_odom, 20)
        self.create_subscription(Int32, "/obstacle_state", self.on_obs, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 20)

    def on_obs(self, msg: Int32):
        self.obs = int(msg.data)

    def on_cmd(self, msg: Twist):
        self.cmd_v = float(msg.linear.x)
        self.cmd_w = float(msg.angular.z)

    def on_odom(self, msg: Odometry):
        now = time.time()
        if self.t0 is None:
            self.t0 = now
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        d_left = math.hypot(p.x - PILLARS["LEFT (#1)"][0], p.y - PILLARS["LEFT (#1)"][1])
        d_right = math.hypot(p.x - PILLARS["RIGHT (#2)"][0], p.y - PILLARS["RIGHT (#2)"][1])
        d_center = math.hypot(p.x - PILLARS["CENTER (#3)"][0], p.y - PILLARS["CENTER (#3)"][1])

        if self.last_pos is None or math.hypot(p.x - self.last_pos[0], p.y - self.last_pos[1]) > 0.015:
            if self.last_pos is not None:
                self.started_moving = True
            self.last_pos = (p.x, p.y)
            self.last_move_t = now

        self.rows.append((now - self.t0, p.x, p.y, math.degrees(yaw), self.obs, self.cmd_v, self.cmd_w, d_left, d_right, d_center))


def generate_report(rows, out_png: str, out_csv: str):
    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_sec", "x", "y", "yaw_deg", "obs_state", "cmd_v", "cmd_w", "d_left", "d_right", "d_center"])
        w.writerows(rows)

    data = np.array(rows, dtype=float)
    t = data[:, 0]
    x, y = data[:, 1], data[:, 2]
    obs = data[:, 4]
    cmd_v, cmd_w = data[:, 5], data[:, 6]
    d_left, d_right, d_center = data[:, 7], data[:, 8], data[:, 9]

    min_l = float(np.min(d_left))
    min_r = float(np.min(d_right))
    min_c = float(np.min(d_center))
    tc_left = (1 in set(obs.astype(int))) and (min_l > COLLISION_LIMIT)
    tc_right = (2 in set(obs.astype(int))) and (min_r > COLLISION_LIMIT)
    tc_center = (3 in set(obs.astype(int))) and (min_c > COLLISION_LIMIT)
    tc_turn = float(np.max(y)) > 2.2
    tc_failsafe = float(np.max(y)) > 2.55 and abs(cmd_v[-1]) < 1e-3 and abs(cmd_w[-1]) < 1e-3

    fig = plt.figure(figsize=(14, 7.6), dpi=140)
    fig.patch.set_facecolor("#ffffff")
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1.0], hspace=0.34, wspace=0.25)

    # Panel 1: 2D Top-View Trajectory
    ax1 = fig.add_subplot(gs[:, 0])
    ax1.set_title("SIL Full-Course Ground-Truth Trajectory (Top-View)", fontsize=12, fontweight="bold")
    ax1.plot(COURSE_X, COURSE_Y, color="#16a34a", linewidth=5.0, alpha=0.55, label="Green Tape Course (5cm)")
    ax1.plot(x, y, color="#111827", linewidth=2.0, label="Yahboomcar Actual Path")
    ax1.scatter([x[0]], [y[0]], color="#10b981", s=70, zorder=5, label="Start (0, 0)")
    ax1.scatter([x[-1]], [y[-1]], color="#ef4444", marker="X", s=95, zorder=5, label="Fail-Safe Stop")

    mins = {"LEFT (#1)": min_l, "RIGHT (#2)": min_r, "CENTER (#3)": min_c}
    offsets = {"LEFT (#1)": (-0.35, 0.35), "RIGHT (#2)": (-0.35, -0.50), "CENTER (#3)": (-1.65, 0.15)}
    for name, (px, py) in PILLARS.items():
        ax1.add_patch(Circle((px, py), PILLAR_RADIUS, facecolor="#2563eb", edgecolor="#1e3a8a", linewidth=1.2, zorder=4))
        ax1.add_patch(Circle((px, py), COLLISION_LIMIT, facecolor="none", edgecolor="#ef4444", linestyle="--", linewidth=1.0, zorder=3))
        ox, oy = offsets[name]
        ax1.annotate(
            f"{name}\nmin={mins[name]:.3f}m",
            xy=(px, py),
            xytext=(px + ox, py + oy),
            fontsize=8.5,
            fontweight="bold",
            color="#1e3a8a",
            arrowprops=dict(arrowstyle="->", color="#64748b", lw=0.9),
            bbox=dict(boxstyle="round,pad=0.25", fc="#eff6ff", ec="#93c5fd"),
        )

    ax1.set_xlabel("X [m]")
    ax1.set_ylabel("Y [m]")
    ax1.set_aspect("equal", adjustable="box")
    ax1.set_xlim(-0.6, 6.6)
    ax1.set_ylim(-0.9, 3.6)
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="upper left", fontsize=8.5, framealpha=0.92)

    # Panel 2: Obstacle State & Control Command Timeline
    ax2 = fig.add_subplot(gs[0, 1])
    ax2.set_title("Control Commands (/cmd_vel) & LiDAR State (/obstacle_state)", fontsize=11, fontweight="bold")
    ax2.plot(t, cmd_w, color="#2563eb", linewidth=1.3, label="angular.z [rad/s]")
    ax2.plot(t, cmd_v * 5.0, color="#059669", linewidth=1.2, linestyle="--", label="linear.x x5 [m/s]")
    ax2.set_ylabel("Control Output")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2b = ax2.twinx()
    ax2b.step(t, obs, where="post", color="#dc2626", linewidth=1.5, alpha=0.85, label="obstacle_state (0~3)")
    ax2b.set_ylim(-0.3, 3.6)
    ax2b.set_yticks([0, 1, 2, 3])
    ax2b.set_yticklabels(["CLEAR", "LEFT", "RIGHT", "CENTER"], fontsize=8)
    lines1, labels1 = ax2.get_legend_handles_labels()
    lines2, labels2 = ax2b.get_legend_handles_labels()
    ax2.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=7.8, framealpha=0.9)

    # Panel 3: Obstacle Clearance vs Safety Limit + TC Summary
    ax3 = fig.add_subplot(gs[1, 1])
    ax3.set_title("Obstacle Clearance Margin (Collision Limit = 0.135m)", fontsize=11, fontweight="bold")
    ax3.plot(t, np.minimum(d_left, 1.2), label=f"Left Pillar (min {min_l:.3f}m)", linewidth=1.4)
    ax3.plot(t, np.minimum(d_right, 1.2), label=f"Right Pillar (min {min_r:.3f}m)", linewidth=1.4)
    ax3.plot(t, np.minimum(d_center, 1.2), label=f"Center Pillar (min {min_c:.3f}m)", linewidth=1.4)
    ax3.axhline(COLLISION_LIMIT, color="#dc2626", linestyle="--", linewidth=1.4, label="Collision Limit (0.135m)")
    ax3.set_xlabel("Time [s]")
    ax3.set_ylabel("Center Distance [m]")
    ax3.set_ylim(0.0, 1.25)
    ax3.grid(True, linestyle=":", alpha=0.6)
    ax3.legend(loc="lower right", fontsize=7.8, framealpha=0.9)

    summary = (
        f"TC-01 45deg x2 Turn: {'PASS' if tc_turn else 'FAIL'}   |   "
        f"TC-02 Left Avoid: {'PASS' if tc_left else 'FAIL'} ({min_l:.3f}m)   |   "
        f"TC-03 Right Avoid: {'PASS' if tc_right else 'FAIL'} ({min_r:.3f}m)   |   "
        f"TC-04 Center Avoid: {'PASS' if tc_center else 'FAIL'} ({min_c:.3f}m)   |   "
        f"TC-05 Fail-Safe Stop: {'PASS' if tc_failsafe else 'FAIL'}"
    )
    fig.suptitle("ROS 2 Yahboomcar SIL Verification Report (Gazebo Fortress)", fontsize=14, fontweight="bold", y=0.98)
    fig.text(0.5, 0.012, summary, ha="center", fontsize=9.0, fontweight="bold",
             bbox=dict(boxstyle="round,pad=0.35", fc="#ecfdf5" if all([tc_left, tc_right, tc_center, tc_turn, tc_failsafe]) else "#fef2f2", ec="#10b981"))

    plt.savefig(out_png, bbox_inches="tight")
    plt.close(fig)
    print(summary)
    print(f"SAVED_PNG={out_png}")
    print(f"SAVED_CSV={out_csv}")


def main():
    repo_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    out_png = sys.argv[1] if len(sys.argv) > 1 else os.path.join(repo_dir, "docs", "media", "sil-verification-report.png")
    out_csv = sys.argv[2] if len(sys.argv) > 2 else os.path.join(repo_dir, "docs", "media", "sil-telemetry.csv")

    rclpy.init()
    node = SilLogger()
    t_start = time.time()
    max_sec = 130.0
    print("[SIL-REPORT] Recording /ground_truth/odom, /obstacle_state, /cmd_vel...", flush=True)

    try:
        while time.time() - t_start < max_sec:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.time()
            if node.started_moving and (now - node.last_move_t) > 6.5:
                print(f"[SIL-REPORT] Vehicle stopped after {now - t_start:.1f}s -> generating report.", flush=True)
                break
    except KeyboardInterrupt:
        pass
    finally:
        if len(node.rows) >= 10:
            generate_report(node.rows, out_png, out_csv)
        else:
            print("[SIL-REPORT] Not enough telemetry samples collected.")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
