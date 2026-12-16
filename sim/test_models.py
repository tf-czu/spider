import math
import unittest

from osgar.platforms.spider import get_desired_angle

from sim.models import SpiderDrive, Odometry, Gps, yaw_rate, yaw_to_quaternion
from osgar.lib.quaternion import heading
from osgar.lib.route import Convertor


class ModelsTest(unittest.TestCase):
    def test_yaw_rate_is_inverse_of_platform(self):
        angle = get_desired_angle(0.5, 0.3)
        self.assertAlmostEqual(yaw_rate(0.5, angle), 0.3)

    def test_quaternion(self):
        self.assertAlmostEqual(heading(yaw_to_quaternion(1.0)), 1.0)

    def test_drive_ramps_to_command(self):
        drive = SpiderDrive(max_accel=1.0, max_steering_rate=math.radians(10))
        drive.set_command(500, 3000)
        speed, omega = drive.step(0.1)
        self.assertAlmostEqual(speed, 0.1)
        self.assertAlmostEqual(drive.angle, math.radians(1))
        for __ in range(100):
            speed, omega = drive.step(0.1)
        self.assertAlmostEqual(speed, 0.5)
        self.assertAlmostEqual(drive.angle, math.radians(30))

    def test_odometry_straight_and_turn(self):
        odo = Odometry()
        for __ in range(200):
            odo.update(0.01, 0.0)
        x, y, heading_ = odo.pose2d
        self.assertAlmostEqual(x, 2.0, delta=0.01)
        self.assertAlmostEqual(y, 0.0, delta=0.01)
        for __ in range(100):
            odo.update(0.0, 0.01)
        self.assertAlmostEqual(odo.pose2d[2], 1.0, delta=0.01)
        odo.reset()
        self.assertEqual(odo.pose2d_msg(), [0, 0, 0])

    def test_gps(self):
        conv = Convertor((14.0, 50.0))
        gps = Gps(conv, noise_std=0.0, outages=[(5, 10)])
        msg = gps.measure(1, 10.0, 20.0)
        self.assertEqual(msg['quality'], 4)
        x, y = conv.geo2planar((msg['lon'], msg['lat']))
        self.assertAlmostEqual(x, 10.0, places=3)
        self.assertAlmostEqual(y, 20.0, places=3)
        self.assertEqual(gps.measure(6, 0, 0)['quality'], 0)


if __name__ == '__main__':
    unittest.main()
