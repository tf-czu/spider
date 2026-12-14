import math
import os
import unittest

try:
    import irsim
except ImportError:
    irsim = None

WORLDS = os.path.join(os.path.dirname(__file__), 'worlds')


@unittest.skipIf(irsim is None, 'ir-sim is not installed')
class SimulatorTest(unittest.TestCase):
    def run_steps(self, sim, count, command=None):
        msgs = []
        if command:
            sim.on_message('desired_steering', command)
        for __ in range(count):
            msgs.extend(sim.step())
        return msgs

    def test_drive_straight(self):
        from sim.sim_node import Simulator
        sim = Simulator(os.path.join(WORLDS, 'go2point.yaml'))
        msgs = self.run_steps(sim, 60, [500, 0])  # 3 s, the speed ramps up
        x, y, yaw = sim.pose
        self.assertGreater(x, 0.5)
        self.assertAlmostEqual(y, 0.0, places=2)
        pose2d = [m for ch, m in msgs if ch == 'pose2d'][-1]
        self.assertAlmostEqual(pose2d[0] / 1000, x, delta=0.05)
        scans = [m for ch, m in msgs if ch == 'scan']
        self.assertEqual(len(scans), 30)
        self.assertEqual(len(scans[0]), 512)

    def test_scan_front_obstacle(self):
        from sim.sim_node import Simulator
        sim = Simulator(os.path.join(WORLDS, 'go2point.yaml'))
        msgs = self.run_steps(sim, 2)
        scan = [m for ch, m in msgs if ch == 'scan'][-1]
        # the circle with r=0.5 at (3, 0.2) is in front of the robot (middle of the scan)
        self.assertAlmostEqual(scan[256] / 1000, 2.5, delta=0.2)
        self.assertEqual(scan[0], 0)  # nothing behind within 15 m

    def test_collision_stops_robot_and_triggers_bumpers(self):
        from sim.sim_node import Simulator
        sim = Simulator(os.path.join(WORLDS, 'go2point.yaml'))
        sim.on_message('desired_steering', [1500, 0])
        bumpers = []
        for __ in range(400):
            bumpers.extend(m for ch, m in sim.step() if ch == 'bumpers')
            if sim.collision:
                break
        self.assertTrue(sim.collision)
        self.assertEqual(bumpers[-1], [1, 1])
        self.assertLess(sim.pose[0], 3.0)

    def test_gps_and_reset(self):
        from sim.sim_node import Simulator
        sim = Simulator(os.path.join(WORLDS, 'invasive.yaml'), gps_ref=(14.37, 50.12), gps_outages=[(0.5, 1.0)])
        msgs = self.run_steps(sim, 40)
        gps = [m for ch, m in msgs if ch == 'nmea_data']
        self.assertEqual(len(gps), 10)
        self.assertIn(0, [g['quality'] for g in gps])
        self.assertIn(4, [g['quality'] for g in gps])
        self.run_steps(sim, 20, [500, 0])
        sim.on_message('reset', True)
        self.assertEqual(sim.odometry.pose2d, (0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
