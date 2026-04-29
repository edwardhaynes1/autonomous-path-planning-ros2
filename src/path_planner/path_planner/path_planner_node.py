#!/usr/bin/env python3
"""
Global Path Planner Node — Exercise 09 Task 1
DevOps for Cyber-Physical Systems, HS 2026

Builds a 3D voxel grid from PointCloud2 obstacles, runs A* to find a
collision-free path, and sends it to PX4 SITL as a MAVROS waypoint mission.

Topics:
  Sub: /perception/points_obs   sensor_msgs/PointCloud2  (from Ex08 depth node)
  Sub: /mavros/local_position/pose  geometry_msgs/PoseStamped
  Pub: /planning/path           nav_msgs/Path
  Pub: /planning/markers        visualization_msgs/MarkerArray
  Pub: /planning/no_fly_markers visualization_msgs/MarkerArray
  Srv: /mavros/mission/push     mavros_msgs/WaypointPush
"""

import heapq
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from mavros_msgs.msg import Waypoint
from mavros_msgs.srv import WaypointPush


# ── Voxel grid ────────────────────────────────────────────────────────────────

class VoxelGrid:
    """Occupancy voxel grid built from obstacle point clouds."""

    def __init__(self, resolution: float, bounds: tuple):
        """
        resolution : metres per voxel
        bounds     : (x_min, x_max, y_min, y_max, z_min, z_max)
        """
        self.res = resolution
        self.x_min, self.x_max, self.y_min, self.y_max, self.z_min, self.z_max = bounds

        nx = int((self.x_max - self.x_min) / self.res) + 1
        ny = int((self.y_max - self.y_min) / self.res) + 1
        nz = int((self.z_max - self.z_min) / self.res) + 1
        self.shape = (nx, ny, nz)
        self.grid = np.zeros(self.shape, dtype=bool)

    def world_to_voxel(self, x, y, z):
        ix = int((x - self.x_min) / self.res)
        iy = int((y - self.y_min) / self.res)
        iz = int((z - self.z_min) / self.res)
        return ix, iy, iz

    def voxel_to_world(self, ix, iy, iz):
        x = self.x_min + ix * self.res + self.res / 2
        y = self.y_min + iy * self.res + self.res / 2
        z = self.z_min + iz * self.res + self.res / 2
        return x, y, z

    def mark_obstacle(self, x, y, z, inflate: int = 1):
        ix, iy, iz = self.world_to_voxel(x, y, z)
        for dx in range(-inflate, inflate + 1):
            for dy in range(-inflate, inflate + 1):
                for dz in range(-inflate, inflate + 1):
                    nx_, ny_, nz_ = ix + dx, iy + dy, iz + dz
                    if (0 <= nx_ < self.shape[0] and
                            0 <= ny_ < self.shape[1] and
                            0 <= nz_ < self.shape[2]):
                        self.grid[nx_, ny_, nz_] = True

    def is_free(self, ix, iy, iz):
        if not (0 <= ix < self.shape[0] and
                0 <= iy < self.shape[1] and
                0 <= iz < self.shape[2]):
            return False
        return not self.grid[ix, iy, iz]

    def in_bounds(self, ix, iy, iz):
        return (0 <= ix < self.shape[0] and
                0 <= iy < self.shape[1] and
                0 <= iz < self.shape[2])


# ── A* planner ────────────────────────────────────────────────────────────────

def heuristic(a, b):
    return np.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2 + (a[2]-b[2])**2)


def astar(grid: VoxelGrid, start: tuple, goal: tuple):
    """26-connected 3D A*. Returns list of voxel coords or None."""
    open_set = []
    heapq.heappush(open_set, (0.0, start))
    came_from = {}
    g_score = {start: 0.0}
    f_score = {start: heuristic(start, goal)}

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            return list(reversed(path))

        cx, cy, cz = current
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                for dz in [-1, 0, 1]:
                    if dx == 0 and dy == 0 and dz == 0:
                        continue
                    nb = (cx + dx, cy + dy, cz + dz)
                    if not grid.in_bounds(*nb) or not grid.is_free(*nb):
                        continue
                    step = np.sqrt(dx**2 + dy**2 + dz**2)
                    tg = g_score[current] + step
                    if tg < g_score.get(nb, float('inf')):
                        came_from[nb] = current
                        g_score[nb] = tg
                        f_score[nb] = tg + heuristic(nb, goal)
                        heapq.heappush(open_set, (f_score[nb], nb))
    return None


# ── ROS2 Node ─────────────────────────────────────────────────────────────────

class PathPlannerNode(Node):

    def __init__(self):
        super().__init__("path_planner")

        # Parameters
        self.declare_parameter("voxel_resolution", 0.5)
        self.declare_parameter("grid_x_min", -20.0)
        self.declare_parameter("grid_x_max",  20.0)
        self.declare_parameter("grid_y_min", -20.0)
        self.declare_parameter("grid_y_max",  20.0)
        self.declare_parameter("grid_z_min",   0.0)
        self.declare_parameter("grid_z_max",  20.0)
        self.declare_parameter("min_altitude",  3.0)
        self.declare_parameter("max_altitude", 15.0)
        self.declare_parameter("goal_x",       10.0)
        self.declare_parameter("goal_y",       10.0)
        self.declare_parameter("goal_z",        5.0)
        # No-fly zones: list of [cx, cy, radius] flattened
        self.declare_parameter("no_fly_zones", [5.0, 5.0, 3.0])

        res  = self.get_parameter("voxel_resolution").value
        bx0  = self.get_parameter("grid_x_min").value
        bx1  = self.get_parameter("grid_x_max").value
        by0  = self.get_parameter("grid_y_min").value
        by1  = self.get_parameter("grid_y_max").value
        bz0  = self.get_parameter("grid_z_min").value
        bz1  = self.get_parameter("grid_z_max").value
        self._min_alt = self.get_parameter("min_altitude").value
        self._max_alt = self.get_parameter("max_altitude").value
        self._goal_w  = (self.get_parameter("goal_x").value,
                         self.get_parameter("goal_y").value,
                         self.get_parameter("goal_z").value)
        nfz_flat = self.get_parameter("no_fly_zones").value
        self._no_fly = [(nfz_flat[i], nfz_flat[i+1], nfz_flat[i+2])
                        for i in range(0, len(nfz_flat)-2, 3)]

        self._vgrid = VoxelGrid(res, (bx0, bx1, by0, by1, bz0, bz1))
        self._current_pose = None
        self._path_planned  = False

        # Apply altitude constraints to grid
        self._apply_altitude_constraints()
        # Apply no-fly zones
        self._apply_no_fly_zones()

        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
        rel = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        self.create_subscription(PointCloud2, "/perception/points_obs",
                                 self._obs_cb, be)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose",
                                 self._pose_cb, rel)

        self.pub_path    = self.create_publisher(Path, "/planning/path", rel)
        self.pub_markers = self.create_publisher(MarkerArray, "/planning/markers", rel)
        self.pub_nfz     = self.create_publisher(MarkerArray, "/planning/no_fly_markers", rel)

        self._wp_client = self.create_client(WaypointPush, "/mavros/mission/push")

        self.create_timer(2.0, self._plan_timer)
        self.get_logger().info("PathPlannerNode ready.")
        self.get_logger().info(f"  Goal: {self._goal_w}")
        self.get_logger().info(f"  No-fly zones: {self._no_fly}")

    def _apply_altitude_constraints(self):
        """Mark voxels below min_altitude and above max_altitude as obstacles."""
        g = self._vgrid
        for iz in range(g.shape[2]):
            _, _, z = g.voxel_to_world(0, 0, iz)
            if z < self._min_alt or z > self._max_alt:
                g.grid[:, :, iz] = True

    def _apply_no_fly_zones(self):
        """Mark cylindrical no-fly zones in the voxel grid."""
        g = self._vgrid
        for cx, cy, r in self._no_fly:
            for ix in range(g.shape[0]):
                for iy in range(g.shape[1]):
                    wx, wy, _ = g.voxel_to_world(ix, iy, 0)
                    if (wx - cx)**2 + (wy - cy)**2 <= r**2:
                        g.grid[ix, iy, :] = True

    def _obs_cb(self, msg: PointCloud2):
        """Update voxel grid from incoming obstacle point cloud."""
        if len(msg.data) == 0:
            return
        import struct
        point_step = msg.point_step
        for i in range(msg.width):
            offset = i * point_step
            x, y, z = struct.unpack_from('fff', msg.data, offset)
            if np.isfinite(x) and np.isfinite(y) and np.isfinite(z):
                self._vgrid.mark_obstacle(x, y, z, inflate=1)

    def _pose_cb(self, msg: PoseStamped):
        self._current_pose = msg

    def _plan_timer(self):
        if self._path_planned or self._current_pose is None:
            return

        p = self._current_pose.pose.position
        start_w = (p.x, p.y, max(p.z, self._min_alt + 0.5))

        t0 = time.perf_counter()
        start_v = self._vgrid.world_to_voxel(*start_w)
        goal_v  = self._vgrid.world_to_voxel(*self._goal_w)

        if not self._vgrid.is_free(*start_v):
            self.get_logger().warn("Start voxel is occupied — skipping plan.")
            return
        if not self._vgrid.is_free(*goal_v):
            self.get_logger().warn("Goal voxel is occupied — skipping plan.")
            return

        self.get_logger().info(f"Running A* from {start_v} to {goal_v} ...")
        vpath = astar(self._vgrid, start_v, goal_v)
        elapsed = (time.perf_counter() - t0) * 1000.0

        if vpath is None:
            self.get_logger().error("A* found no path!")
            return

        self.get_logger().info(
            f"Path found: {len(vpath)} voxels in {elapsed:.1f} ms")

        # Convert to world coords
        wpath = [self._vgrid.voxel_to_world(*v) for v in vpath]

        # Publish nav_msgs/Path
        path_msg = Path()
        path_msg.header.frame_id = "map"
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for wx, wy, wz in wpath:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.position.z = wz
            path_msg.poses.append(ps)
        self.pub_path.publish(path_msg)

        # Publish visualisation markers
        self._publish_path_markers(wpath)
        self._publish_nfz_markers()

        # Send to MAVROS as waypoint mission
        self._send_waypoints(wpath)
        self._path_planned = True

    def _publish_path_markers(self, wpath):
        ma = MarkerArray()
        # Line strip
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "path"; m.id = 0
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.2
        m.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
        for wx, wy, wz in wpath:
            m.points.append(Point(x=wx, y=wy, z=wz))
        ma.markers.append(m)
        # Waypoint spheres
        for i, (wx, wy, wz) in enumerate(wpath):
            s = Marker()
            s.header = m.header
            s.ns = "waypoints"; s.id = i
            s.type = Marker.SPHERE
            s.action = Marker.ADD
            s.pose.position.x = wx
            s.pose.position.y = wy
            s.pose.position.z = wz
            s.scale.x = s.scale.y = s.scale.z = 0.4
            s.color = ColorRGBA(r=0.0, g=0.8, b=1.0, a=0.8)
            ma.markers.append(s)
        self.pub_markers.publish(ma)

    def _publish_nfz_markers(self):
        ma = MarkerArray()
        for i, (cx, cy, r) in enumerate(self._no_fly):
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "no_fly"; m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = cx
            m.pose.position.y = cy
            m.pose.position.z = (self._min_alt + self._max_alt) / 2
            m.scale.x = m.scale.y = r * 2
            m.scale.z = self._max_alt - self._min_alt
            m.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.3)
            ma.markers.append(m)
        self.pub_nfz.publish(ma)

    def _send_waypoints(self, wpath):
        if not self._wp_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn("MAVROS waypoint service not available.")
            return
        req = WaypointPush.Request()
        for wx, wy, wz in wpath[::3]:   # decimate — send every 3rd waypoint
            wp = Waypoint()
            wp.frame    = Waypoint.FRAME_LOCAL_NED
            wp.command  = 16   # MAV_CMD_NAV_WAYPOINT
            wp.is_current = False
            wp.autocontinue = True
            wp.x_lat   = wx
            wp.y_long  = wy
            wp.z_alt   = wz
            req.waypoints.append(wp)
        if req.waypoints:
            req.waypoints[0].is_current = True
        future = self._wp_client.call_async(req)
        future.add_done_callback(
            lambda f: self.get_logger().info(
                f"Waypoints sent: {f.result().success if f.result() else 'failed'}"))


def main(args=None):
    rclpy.init(args=args)
    node = PathPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
