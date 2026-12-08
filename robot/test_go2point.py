import math
import unittest
from unittest.mock import MagicMock

import numpy as np

from osgar.bus import Bus

from robot.go2point import Go2Point, obstacle_distance, speed_limit

N = 100  # 20 m map with 0.2 m cells
HALF = N // 2


def make_app(config=None):
    cfg = {'waypoint': [10, 0], 'speed': 0.5, 'resolution': 0.2}
    cfg.update(config or {})
    bus = Bus(MagicMock())
    app = Go2Point(config=cfg, bus=bus.handle('app'))
    tester = bus.handle('tester')
    bus.connect('app.desired_steering', 'tester.desired_steering')
    return app, tester


def pose(x=0.0, y=0.0, yaw=0.0):
    return [[x, y, 0], [0, 0, math.sin(yaw / 2), math.cos(yaw / 2)]]


def empty_map():
    return np.zeros((N, N), dtype=int)


def wall(grid, x, half_width=1.5):
    """Wall across the world x axis at x meters from the robot, with y in +-half_width."""
    i = HALF + int(round(x / 0.2))
    j = np.arange(HALF - int(half_width / 0.2), HALF + int(half_width / 0.2) + 1)
    grid[i, j] = 1
    return grid


def ring(grid, radius):
    """Closed wall at the given radius around the robot, there is no way out."""
    for a in np.linspace(0, 2 * math.pi, 720, endpoint=False):
        grid[HALF + int(round(radius * math.cos(a) / 0.2)), HALF + int(round(radius * math.sin(a) / 0.2))] = 1
    return grid


def command(tester):
    _, channel, data = tester.queue.get_nowait()
    assert channel == 'desired_steering'
    return data


class TestHelpers(unittest.TestCase):
    def test_speed_limit(self):
        self.assertEqual(speed_limit(0.5, 5.0, 1.6, 3.0), 0.5)
        self.assertEqual(speed_limit(0.5, math.inf, 1.6, 3.0), 0.5)
        self.assertEqual(speed_limit(0.5, 1.6, 1.6, 3.0), 0.0)
        self.assertEqual(speed_limit(0.5, 0.5, 1.6, 3.0), 0.0)
        self.assertAlmostEqual(speed_limit(0.5, 2.3, 1.6, 3.0), 0.25)

    def test_obstacle_distance(self):
        points = (np.array([2.0, 5.0, -1.0, 3.0]), np.array([0.2, 0.0, 0.0, 2.0]))
        self.assertAlmostEqual(obstacle_distance(points, 0.0, 1.0), 2.0)  # (3, 2) is outside, (-1, 0) behind
        self.assertEqual(obstacle_distance(points, math.pi / 2, 1.0), math.inf)
        self.assertEqual(obstacle_distance((np.array([]), np.array([])), 0.0, 1.0), math.inf)


class TestGo2Point(unittest.TestCase):
    def test_no_data(self):
        app, tester = make_app()
        app.on_gridmap(empty_map().tolist())  # no pose yet
        self.assertTrue(tester.queue.empty())
        app.on_pose3d(pose())
        self.assertTrue(tester.queue.empty())  # nothing is sent without a map

    def test_free_way_straight(self):
        app, tester = make_app()
        app.on_pose3d(pose())
        app.on_gridmap(empty_map().tolist())
        self.assertEqual(command(tester), [500, 0])

    def test_free_way_turns_to_waypoint(self):
        app, tester = make_app({'waypoint': [0, 10]})
        app.on_pose3d(pose())  # waypoint is on the left
        app.on_gridmap(empty_map().tolist())
        speed, angle = command(tester)
        self.assertEqual(speed, 500)
        self.assertEqual(angle, 8000)  # limited to 80 deg, the desired direction is 90 deg

    def test_waypoint_relative_to_yaw(self):
        app, tester = make_app({'waypoint': [10, 0]})
        app.on_pose3d(pose(yaw=math.pi / 4))  # the waypoint is 45 deg to the right
        app.on_gridmap(empty_map().tolist())
        speed, angle = command(tester)
        self.assertLess(angle, 0)
        self.assertAlmostEqual(angle / 100, -45, delta=3)

    def test_obstacle_everywhere_stops(self):
        app, tester = make_app()
        app.on_pose3d(pose())
        app.on_gridmap(ring(empty_map(), 1.2).tolist())
        self.assertEqual(command(tester)[0], 0)

    def test_obstacle_slows_down(self):
        app, tester = make_app()
        app.on_pose3d(pose())
        app.on_gridmap(ring(empty_map(), 2.4).tolist())
        speed = command(tester)[0]
        self.assertGreater(speed, 0)
        self.assertLess(speed, 500)

    def test_wall_ahead_is_bypassed_or_stopped(self):
        # a wide wall right ahead: the planner turns away, the robot never drives into it at full speed
        app, tester = make_app({'corridor_width': 3.0})
        app.on_pose3d(pose())
        app.on_gridmap(wall(empty_map(), 1.2, half_width=3).tolist())
        speed, angle = command(tester)
        self.assertEqual(speed, 0)
        self.assertNotEqual(angle, 0)

    def test_far_obstacle_keeps_speed(self):
        app, tester = make_app()
        app.on_pose3d(pose())
        app.on_gridmap(wall(empty_map(), 3.6, half_width=3).tolist())
        self.assertEqual(command(tester)[0], 500)

    def test_avoids_obstacle_ahead(self):
        app, tester = make_app()
        app.on_pose3d(pose())
        grid = wall(empty_map(), 2.5, half_width=0.6)  # small wall right on the way
        app.on_gridmap(grid.tolist())
        speed, angle = command(tester)
        self.assertNotEqual(angle, 0)

    def test_unknown_cells_are_not_obstacles(self):
        app, tester = make_app()
        app.on_pose3d(pose())
        app.on_gridmap((empty_map() - 1).tolist())
        self.assertEqual(command(tester), [500, 0])

    def test_arrival(self):
        app, tester = make_app({'arrival_dist': 0.5})
        app.on_pose3d(pose(9.7, 0.1))
        app.on_gridmap(empty_map().tolist())
        self.assertEqual(command(tester), [0, 0])
        app.on_pose3d(pose(8.0, 0.0))  # stays arrived
        app.on_gridmap(empty_map().tolist())
        self.assertEqual(command(tester), [0, 0])

    def test_follows_pose(self):
        app, tester = make_app({'waypoint': [4, 0]})
        app.on_pose3d(pose(2.0, 0.0))
        app.on_gridmap(empty_map().tolist())
        self.assertEqual(command(tester)[0], 500)
        app.on_pose3d(pose(3.8, 0.0))
        app.on_gridmap(empty_map().tolist())
        self.assertEqual(command(tester), [0, 0])

    def test_direction_adherence_is_degrees(self):
        app, tester = make_app({'direction_adherence': 90})
        self.assertAlmostEqual(app.planner.direction_adherence, math.pi / 2)


if __name__ == '__main__':
    unittest.main()
