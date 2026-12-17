"""ROS2 LiDAR obstacle sector classifier node.

Subscribes to a LaserScan topic (default: /scan) and publishes discrete
obstacle zones to /obstacle_state:
  0: OBSTACLE_CLEAR
  1: OBSTACLE_LEFT
  2: OBSTACLE_RIGHT
  3: OBSTACLE_CENTER

Compatible with both real Yahboomcar LiDAR drivers and 3D simulators
(NVIDIA Isaac Sim / Gazebo) via sensor-data QoS (BEST_EFFORT).
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32


RAD2DEG = 180.0 / math.pi

# /obstacle_state values
OBSTACLE_CLEAR = 0
OBSTACLE_LEFT = 1
OBSTACLE_RIGHT = 2
OBSTACLE_CENTER = 3


class LaserObstacleState(Node):
    def __init__(self, name="laser_obstacle_state"):
        super().__init__(name)

        self.declare_parameter("ScanTopic", "/scan")
        self.declare_parameter("StateTopic", "/obstacle_state")
        self.declare_parameter("LaserAngle", 35.0)
        self.declare_parameter("FrontAngle", 3.0)
        self.declare_parameter("SideDeadAngle", 3.0)
        self.declare_parameter("ResponseDist", 0.39)
        self.declare_parameter("DistanceScale", 1.0)
        self.declare_parameter("MinRange", 0.18)
        self.declare_parameter("WarningThreshold", 4)
        self.declare_parameter("AngleOffsetDeg", 0.0)
        self.declare_parameter("Switch", False)
        self.declare_parameter("Debug", True)

        scan_topic = self.get_parameter("ScanTopic").get_parameter_value().string_value
        state_topic = self.get_parameter("StateTopic").get_parameter_value().string_value

        # BEST_EFFORT subscriber connects cleanly to both RELIABLE and BEST_EFFORT
        # LaserScan publishers (real LiDAR drivers, Isaac Sim ROS2 Bridge, Gazebo).
        sensor_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.sub_laser = self.create_subscription(
            LaserScan,
            scan_topic,
            self.registerScan,
            sensor_qos,
        )
        self.pub_obstacle = self.create_publisher(Int32, state_topic, 1)

        self.Left_warning = 0
        self.Right_warning = 0
        self.front_warning = 0
        self.last_state = OBSTACLE_CLEAR

        self.timer = self.create_timer(0.1, self.on_timer)
        self.on_timer()
        self.get_logger().info(
            "laser_obstacle_state started (scan=%s -> state=%s)"
            % (scan_topic, state_topic)
        )

    def on_timer(self):
        self.LaserAngle = self.get_parameter("LaserAngle").get_parameter_value().double_value
        self.FrontAngle = self.get_parameter("FrontAngle").get_parameter_value().double_value
        self.SideDeadAngle = self.get_parameter("SideDeadAngle").get_parameter_value().double_value
        self.ResponseDist = self.get_parameter("ResponseDist").get_parameter_value().double_value
        self.DistanceScale = self.get_parameter("DistanceScale").get_parameter_value().double_value
        self.MinRange = self.get_parameter("MinRange").get_parameter_value().double_value
        self.WarningThreshold = self.get_parameter("WarningThreshold").get_parameter_value().integer_value
        self.AngleOffsetDeg = self.get_parameter("AngleOffsetDeg").get_parameter_value().double_value
        self.Switch = self.get_parameter("Switch").get_parameter_value().bool_value
        self.Debug = self.get_parameter("Debug").get_parameter_value().bool_value

    def publish_state(self, state):
        msg = Int32()
        msg.data = state
        self.pub_obstacle.publish(msg)

        if self.Debug and state != self.last_state:
            names = {
                OBSTACLE_CLEAR: "CLEAR",
                OBSTACLE_LEFT: "LEFT_OBSTACLE",
                OBSTACLE_RIGHT: "RIGHT_OBSTACLE",
                OBSTACLE_CENTER: "CENTER_OBSTACLE",
            }
            self.get_logger().info(
                "obstacle_state=%s left=%d front=%d right=%d"
                % (
                    names.get(state, str(state)),
                    self.Left_warning,
                    self.front_warning,
                    self.Right_warning,
                )
            )
        self.last_state = state

    def registerScan(self, scan_data):
        if not isinstance(scan_data, LaserScan):
            return

        self.Left_warning = 0
        self.Right_warning = 0
        self.front_warning = 0

        if self.Switch:
            self.publish_state(OBSTACLE_CLEAR)
            return

        detect_dist = self.ResponseDist * self.DistanceScale
        ranges = np.asarray(scan_data.ranges, dtype=np.float32)

        for i in range(len(ranges)):
            dist = float(ranges[i])
            if not math.isfinite(dist):
                continue
            if dist <= self.MinRange or dist >= detect_dist:
                continue

            angle = (
                (scan_data.angle_min + scan_data.angle_increment * i) * RAD2DEG
                + self.AngleOffsetDeg
            )
            # Normalize to (-180, 180]
            angle = ((angle + 180.0) % 360.0) - 180.0

            if abs(angle) <= self.FrontAngle:
                self.front_warning += 1
            elif self.SideDeadAngle < angle < self.LaserAngle:
                self.Left_warning += 1
            elif -self.LaserAngle < angle < -self.SideDeadAngle:
                self.Right_warning += 1

        left_hit = self.Left_warning > self.WarningThreshold
        right_hit = self.Right_warning > self.WarningThreshold
        front_hit = self.front_warning > self.WarningThreshold

        if left_hit and right_hit:
            state = OBSTACLE_CENTER
        elif left_hit:
            state = OBSTACLE_LEFT
        elif right_hit:
            state = OBSTACLE_RIGHT
        elif front_hit:
            state = OBSTACLE_CENTER
        else:
            state = OBSTACLE_CLEAR

        self.publish_state(state)


def main():
    rclpy.init()
    node = LaserObstacleState("laser_obstacle_state")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_state(OBSTACLE_CLEAR)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
