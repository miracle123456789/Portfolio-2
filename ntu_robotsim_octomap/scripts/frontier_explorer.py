#!/usr/bin/env python3
"""
frontier_explorer.py — Autonomous frontier exploration for OctoMap + Nav2 (Lab 7 Challenge D).

Subscribes to /projected_map (nav_msgs/OccupancyGrid from octomap_server), detects frontier
cells (free cells adjacent to unknown), clusters them into regions, picks the nearest
frontier region as the next navigation goal and sends it to Nav2's /navigate_to_pose
action server (zero-stamped, frame map). Repeats until no frontiers remain (or limits hit).

Usage:
    python3 frontier_explorer.py
"""

import math
from collections import deque
from dataclasses import dataclass, field
from typing import List, Optional, Tuple, Set

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.duration import Duration

from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from builtin_interfaces.msg import Time


# ---------------------------------------------------------------------------
# Data classes
# ---------------------------------------------------------------------------
@dataclass
class FrontierRegion:
    cells: List[Tuple[int, int]]           # (i, j) grid indices
    goal_xy: Tuple[float, float]           # world coordinates of the chosen goal
    size: int = 0


# ---------------------------------------------------------------------------
# Frontier detector (pure logic, testable independently of ROS)
# ---------------------------------------------------------------------------
class FrontierDetector:
    FREE = 0
    OCCUPIED = 100
    UNKNOWN = -1

    def detect(self, grid: OccupancyGrid) -> List[FrontierRegion]:
        """Return frontier regions for the given occupancy grid."""
        w, h = grid.info.width, grid.info.height
        data = grid.data
        if w == 0 or h == 0 or len(data) == 0:
            return []

        frontier_cells: Set[Tuple[int, int]] = set()
        for j in range(h):
            row = j * w
            for i in range(w):
                if data[row + i] != self.FREE:
                    continue
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        if di == 0 and dj == 0:
                            continue
                        ni, nj = i + di, j + dj
                        if 0 <= ni < w and 0 <= nj < h and data[nj * w + ni] == self.UNKNOWN:
                            frontier_cells.add((i, j))
                            break
                    else:
                        continue
                    break

        if not frontier_cells:
            return []

        return self._cluster(frontier_cells, grid)

    def _cluster(self, frontier_cells: Set[Tuple[int, int]], grid: OccupancyGrid) -> List[FrontierRegion]:
        w, h = grid.info.width, grid.info.height
        remaining = set(frontier_cells)
        regions: List[FrontierRegion] = []
        while remaining:
            seed = remaining.pop()
            comp: List[Tuple[int, int]] = [seed]
            q = deque([seed])
            while q:
                i, j = q.popleft()
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        if di == 0 and dj == 0:
                            continue
                        nb = (i + di, j + dj)
                        if nb in remaining:
                            remaining.remove(nb)
                            comp.append(nb)
                            q.append(nb)
            if len(comp) < 5:          # ignore tiny noise regions
                continue
            goal_xy = self._region_goal(comp, grid)
            if goal_xy is not None:
                regions.append(FrontierRegion(cells=comp, goal_xy=goal_xy, size=len(comp)))
        return regions

    def _region_goal(self, cells: List[Tuple[int, int]], grid: OccupancyGrid) -> Optional[Tuple[float, float]]:
        """Pick a free cell near the region centroid as the goal."""
        w = grid.info.width
        ci = sum(i for i, _ in cells) / len(cells)
        cj = sum(j for _, j in cells) / len(cells)
        best = None
        best_d = float('inf')
        for (i, j) in cells:
            if grid.data[j * w + i] != self.FREE:
                continue
            d = (i - ci) ** 2 + (j - cj) ** 2
            if d < best_d:
                best_d = d
                best = (i, j)
        if best is None:
            return None
        return self.cell_to_world(best, grid)

    @staticmethod
    def cell_to_world(cell: Tuple[int, int], grid: OccupancyGrid) -> Tuple[float, float]:
        i, j = cell
        res = grid.info.resolution
        ox = grid.info.origin.position.x
        oy = grid.info.origin.position.y
        return (ox + (i + 0.5) * res, oy + (j + 0.5) * res)


# ---------------------------------------------------------------------------
# Explorer node
# ---------------------------------------------------------------------------
class FrontierExplorer(Node):
    MAX_ITERATIONS = 20
    GOAL_REACHED_TOL = 0.5     # m: goal within this of a previous goal = visited
    MIN_GOAL_DIST = 0.3        # m: skip goals this close to the robot

    def __init__(self):
        super().__init__('frontier_explorer')
        
        self.declare_parameter('map_topic', '/projected_map')

        self.detector = FrontierDetector()
        self.grid: Optional[OccupancyGrid] = None
        self.robot_xy: Tuple[float, float] = (0.0, 0.0)

        self.visited_goals: List[Tuple[float, float]] = []
        self.blacklisted: List[Tuple[float, float]] = []
        self.navigating = False
        self.iterations = 0
        self.done = False

        # QoS for /projected_map (OctoMap publishes RELIABLE/VOLATILE)
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.VOLATILE

        self.create_subscription(OccupancyGrid, self.get_parameter('map_topic').value,
                                 self._on_map, qos)
        self.create_subscription(Odometry, '/odom_ground_truth', self._on_odom, 10)

        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.timer = self.create_timer(3.0, self._explore_tick)

        self.get_logger().info('FrontierExplorer started — waiting for map...')

    # ---------------- callbacks ----------------
    def _on_map(self, msg: OccupancyGrid):
        self.grid = msg

    def _on_odom(self, msg: Odometry):
        self.robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _explore_tick(self):
        if self.done or self.navigating or self.grid is None:
            return
        if self.iterations >= self.MAX_ITERATIONS:
            self.get_logger().info('Max iterations reached — exploration complete.')
            self.done = True
            return

        regions = self.detector.detect(self.grid)
        if not regions:
            self.get_logger().info('No frontiers left — exploration complete.')
            self.done = True
            return

        goal = self._pick_goal(regions)
        if goal is None:
            self.get_logger().info('All frontiers visited/blacklisted — exploration complete.')
            self.done = True
            return

        self.iterations += 1
        self.get_logger().info(
            f'Iteration {self.iterations}: sending goal {goal[0]:.2f},{goal[1]:.2f} '
            f'(robot at {self.robot_xy[0]:.2f},{self.robot_xy[1]:.2f})')
        self._send_goal(goal)

    def _pick_goal(self, regions: List[FrontierRegion]) -> Optional[Tuple[float, float]]:
        rx, ry = self.robot_xy
        candidates = []
        for r in regions:
            gx, gy = r.goal_xy
            if self._too_close(gx, gy, self.visited_goals) or self._too_close(gx, gy, self.blacklisted):
                continue
            if math.hypot(gx - rx, gy - ry) < self.MIN_GOAL_DIST:
                continue
            d = math.hypot(gx - rx, gy - ry)
            candidates.append((d, gx, gy))
        if not candidates:
            return None
        candidates.sort(key=lambda t: t[0])
        _, gx, gy = candidates[0]
        return (gx, gy)

    @staticmethod
    def _too_close(x: float, y: float, pts: List[Tuple[float, float]]) -> bool:
        return any(math.hypot(x - px, y - py) < FrontierExplorer.GOAL_REACHED_TOL for px, py in pts)

    # ---------------- goal handling ----------------
    def _send_goal(self, xy: Tuple[float, float]):
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('NavigateToPose action server unavailable')
            self.blacklisted.append(xy)
            return

        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = Time()          # zero stamp = latest TF
        pose.pose.position.x = float(xy[0])
        pose.pose.position.y = float(xy[1])
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        goal_msg.pose = pose

        self.navigating = True
        self._current_goal = xy
        self.get_logger().info(f'Sending NavigateToPose goal: {xy}')
        send_future = self.action_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected')
            self.navigating = False
            self.blacklisted.append(self._current_goal)
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future):
        result = future.result()
        status = result.status          # action_msgs GoalStatus
        # status 4 = SUCCEEDED, 5 = CANCELED, 6 = ABORTED
        if status == 4:
            self.get_logger().info(f'Goal SUCCEEDED: {self._current_goal}')
            self.visited_goals.append(self._current_goal)
        else:
            self.get_logger().info(f'Goal FAILED (status {status}): {self._current_goal} — blacklisting')
            self.blacklisted.append(self._current_goal)
        self.navigating = False


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
