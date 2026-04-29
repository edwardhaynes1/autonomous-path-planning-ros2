#!/usr/bin/env python3
"""
Local Planner Node — Exercise 09 Task 2
DevOps for Cyber-Physical Systems, HS 2026

Potential Fields obstacle avoidance. Reads the global path and current
position, computes attractive + repulsive forces, and publishes velocity
setpoints to MAVROS.

Topics:
  Sub: /planning/path                nav_msgs/Path
  Sub: /perception/points_obs        sensor_msgs/PointCloud2
  Sub: /mavros/local_position/pose   geometry_msgs/PoseStamped
  Pub: /mavros/setpoint_velocity/cmd_vel_unstamped  geometry_msgs/Twist
  Pub: /planning/force_markers       visualization_msgs/MarkerArray
"""

import struct
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped, Twist, Point, Vector3
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


class LocalPlannerNode(Node):

    def __init__(self):
        super().__init__("local_planner")

        self.declare_parameter("k_att",         1.0)    # attractive gain
        self.declare_parameter("k_rep",         3.0)    # repulsive gain
        self.declare_parameter("d0",            2.5)    # influence radius (m)
        self.declare_parameter("max_speed",     2.0)    # m/s
        self.declare_parameter("goal_thresh",   1.0)    # m — arrived at waypoint
        self.declare_parameter("control_hz",   10.0)

        self._k_att      = self.get_parameter("k_att").value
        self._k_rep      = self.get_parameter("k_rep").value
        self._d0         = self.get_parameter("d0").value
        self._max_speed  = self.get_parameter("max_speed").value
        self._goal_thr   = self.get_parameter("goal_thresh").value

        self._global_path   = []
        self._wp_idx        = 0
        self._current_pos   = None
        self._obstacle_pts  = np.zeros((0, 3))

        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
        rel = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        self.create_subscription(Path, "/planning/path", self._path_cb, rel)
        self.create_subscription(PointCloud2, "/perception/points_obs",
                                 self._obs_cb, be)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose",
                                 self._pose_cb, rel)

        self.pub_vel     = self.create_publisher(
            Twist, "/mavros/setpoint_velocity/cmd_vel_unstamped", rel)
        self.pub_markers = self.create_publisher(
            MarkerArray, "/planning/force_markers", rel)

        hz = self.get_parameter("control_hz").value
        self.create_timer(1.0 / hz, self._control_loop)
        self.get_logger().info("LocalPlannerNode ready (Potential Fields).")

    def _path_cb(self, msg: Path):
        self._global_path = [
            np.array([ps.pose.position.x,
                      ps.pose.position.y,
                      ps.pose.position.z])
            for ps in msg.poses
        ]
        self._wp_idx = 0
        self.get_logger().info(f"Received global path with {len(self._global_path)} waypoints.")

    def _obs_cb(self, msg: PointCloud2):
        if not msg.data:
            return
        pts = []
        for i in range(min(msg.width, 200)):   # cap for performance
            offset = i * msg.point_step
            x, y, z = struct.unpack_from('fff', msg.data, offset)
            if np.isfinite(x):
                pts.append([x, y, z])
        self._obstacle_pts = np.array(pts) if pts else np.zeros((0, 3))

    def _pose_cb(self, msg: PoseStamped):
        p = msg.pose.position
        self._current_pos = np.array([p.x, p.y, p.z])

    def _control_loop(self):
        if self._current_pos is None or not self._global_path:
            return

        # Advance waypoint index
        while self._wp_idx < len(self._global_path) - 1:
            dist = np.linalg.norm(
                self._current_pos - self._global_path[self._wp_idx])
            if dist < self._goal_thr:
                self._wp_idx += 1
            else:
                break

        target = self._global_path[self._wp_idx]

        # Attractive force
        diff = target - self._current_pos
        dist_att = np.linalg.norm(diff)
        if dist_att < 1e-3:
            f_att = np.zeros(3)
        else:
            f_att = self._k_att * diff / dist_att

        # Repulsive forces from obstacles
        f_rep = np.zeros(3)
        if len(self._obstacle_pts) > 0:
            diffs = self._obstacle_pts - self._current_pos
            dists = np.linalg.norm(diffs, axis=1)
            mask  = (dists > 0) & (dists < self._d0)
            if mask.any():
                d   = dists[mask]
                di  = diffs[mask]
                mag = self._k_rep * (1.0/d - 1.0/self._d0) / (d**2)
                f_rep = -np.sum(mag[:, None] * di / d[:, None], axis=0)

        # Total force → velocity command
        f_total = f_att + f_rep
        speed   = np.linalg.norm(f_total)
        if speed > self._max_speed:
            f_total = f_total / speed * self._max_speed

        cmd = Twist()
        cmd.linear.x = float(f_total[0])
        cmd.linear.y = float(f_total[1])
        cmd.linear.z = float(f_total[2])
        self.pub_vel.publish(cmd)

        # Visualise forces
        self._publish_force_markers(f_att, f_rep, f_total)

        if self._wp_idx == len(self._global_path) - 1 and dist_att < self._goal_thr:
            self.get_logger().info("Goal reached!")

    def _publish_force_markers(self, f_att, f_rep, f_total):
        if self._current_pos is None:
            return
        ma = MarkerArray()
        colors = [
            (f_att,   ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0), "attractive"),
            (f_rep,   ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0), "repulsive"),
            (f_total, ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0), "total"),
        ]
        for i, (force, color, ns) in enumerate(colors):
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = ns; m.id = i
            m.type = Marker.ARROW
            m.action = Marker.ADD
            start = Point(x=self._current_pos[0],
                          y=self._current_pos[1],
                          z=self._current_pos[2])
            end   = Point(x=self._current_pos[0] + force[0],
                          y=self._current_pos[1] + force[1],
                          z=self._current_pos[2] + force[2])
            m.points = [start, end]
            m.scale.x = 0.1; m.scale.y = 0.2; m.scale.z = 0.0
            m.color = color
            ma.markers.append(m)
        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = LocalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
