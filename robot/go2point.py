"""
  Go to a waypoint, avoiding obstacles from the local map (test node for local_map and the local planner).
  Input:  pose3d  - [[x, y, z] (m), [qx, qy, qz, qw]], the robot starts at (0, 0)
          gridmap - local map from osgar.proc.local_map (0 free, 1 obstacle, -1 unknown, robot in the middle)
  Output: desired_steering - [speed (mm/s), steering angle (1/100 deg)], see osgar.platforms.spider
  The driving direction comes from osgar.lib.local_planner, the speed is reduced only because of obstacles.
"""
import math

import numpy as np

from osgar.lib.local_planner import LocalPlanner, normalize_angle
from osgar.lib.quaternion import heading
from osgar.node import Node

MAX_WHEEL_ANGLE = math.radians(80)  # same limit as osgar.platforms.spider


def obstacle_distance(points, direction, corridor_width):
    """Distance (m) to the nearest obstacle in the corridor along the direction, inf if there is none.
    points: (x, y) arrays in the robot frame."""
    x, y = points
    if len(x) == 0:
        return math.inf
    along = x * math.cos(direction) + y * math.sin(direction)
    across = np.abs(-x * math.sin(direction) + y * math.cos(direction))
    mask = (along > 0) & (across <= corridor_width / 2)
    return float(along[mask].min()) if mask.any() else math.inf


def speed_limit(speed, distance, stop_dist, slow_dist):
    """Full speed far from obstacles, linearly slowed down between slow_dist and stop_dist, zero closer."""
    if distance <= stop_dist:
        return 0.0
    if distance >= slow_dist:
        return speed
    return speed * (distance - stop_dist) / (slow_dist - stop_dist)


class Go2Point(Node):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        bus.register('desired_steering')

        self.waypoint = config.get('waypoint', [0, 0])               # (x, y) in meters, pose3d frame
        self.speed = config.get('speed', 0.5)                        # maximum speed (m/s)
        self.resolution = config.get('resolution', 0.2)              # gridmap cell size (m), same as local_map
        self.arrival_dist = config.get('arrival_dist', 0.5)          # waypoint is reached closer than this (m)
        self.stop_dist = config.get('stop_dist', 1.6)                # stop when an obstacle is closer (m)
        self.slow_dist = config.get('slow_dist', 3.0)                # slow down when an obstacle is closer (m)
        self.corridor_width = config.get('corridor_width', 2.0)      # width of the checked corridor (m), robot width + margin
        self.planner = LocalPlanner(
            direction_adherence=math.radians(config.get('direction_adherence', 90)),
            max_obstacle_distance=config.get('max_obstacle_distance', 4.0),
            obstacle_influence=config.get('obstacle_influence', 2.0))

        self.pose = None  # (x m, y m, yaw rad)
        self.arrived = False
        self.last_command = None  # (speed m/s, angle rad, distance to the nearest obstacle) for draw/debug
        self.history = []  # (pose, waypoint, direction) collected only in verbose mode

    def send_command(self, speed, angle):
        self.publish('desired_steering', [round(speed * 1000), round(math.degrees(angle) * 100)])

    def on_pose3d(self, data):
        xyz, quat = data
        self.pose = (xyz[0], xyz[1], heading(quat))

    def on_gridmap(self, data):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        dx, dy = self.waypoint[0] - x, self.waypoint[1] - y
        if self.arrived or math.hypot(dx, dy) < self.arrival_dist:
            self.arrived = True
            self.last_command = (0.0, 0.0, math.inf)
            self.send_command(0.0, 0.0)
            return

        desired = normalize_angle(math.atan2(dy, dx) - yaw)
        self.planner.update_gridmap(data, self.resolution, yaw)
        _, direction = self.planner.recommend(desired)
        direction = normalize_angle(direction)
        distance = obstacle_distance(self.planner.points, direction, self.corridor_width)
        speed = speed_limit(self.speed, distance, self.stop_dist, self.slow_dist)
        angle = max(-MAX_WHEEL_ANGLE, min(MAX_WHEEL_ANGLE, direction))
        self.last_command = (speed, angle, distance)
        if self.verbose:
            self.history.append((self.pose, tuple(self.waypoint), direction))
        self.send_command(speed, angle)
