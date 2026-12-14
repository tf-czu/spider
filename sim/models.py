"""
  Simple models of the Spider robot and its sensors used by the ir-sim based simulator.
"""
import math
import random

from osgar.platforms.spider import (SPIDER_ENC_SCALE, WHEEL_DISTANCE, AXLE_DISTANCE, MAX_WHEEL_ANGLE)


def yaw_to_quaternion(yaw):
    return [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]


def yaw_rate(speed, wheel_angle):
    """Inverse of osgar.platforms.spider.get_desired_angle()."""
    return 2 * speed * math.sin(wheel_angle / 2) / AXLE_DISTANCE


class SpiderDrive:
    """Speed and steering with limited acceleration/steering rate, following desired_steering commands."""
    def __init__(self, max_accel=0.5, max_steering_rate=math.radians(40)):
        self.max_accel = max_accel
        self.max_steering_rate = max_steering_rate
        self.desired_speed = 0.0
        self.desired_angle = 0.0
        self.speed = 0.0
        self.angle = 0.0

    def set_command(self, speed_mm, angle_cdeg):
        self.desired_speed = speed_mm / 1000.0
        angle = math.radians(angle_cdeg / 100.0)
        self.desired_angle = max(-MAX_WHEEL_ANGLE, min(MAX_WHEEL_ANGLE, angle))

    def step(self, dt):
        """Return (speed m/s, yaw rate rad/s) for the next time step."""
        ds = self.max_accel * dt
        self.speed += max(-ds, min(ds, self.desired_speed - self.speed))
        da = self.max_steering_rate * dt
        self.angle += max(-da, min(da, self.desired_angle - self.angle))
        return self.speed, yaw_rate(self.speed, self.angle)


class Odometry:
    """Wheel encoders (integer counts) and pose2d computed from them in the same way as the Spider driver."""
    def __init__(self):
        self.remainder = [0.0, 0.0]
        self.reset()

    def reset(self):
        self.pose2d = (0.0, 0.0, 0.0)  # x, y (m), heading (rad)

    def update(self, dist, angle):
        """Advance by the travelled distance and heading change, return the encoder counts (left, right)."""
        wanted = [(dist - angle * WHEEL_DISTANCE / 2) / SPIDER_ENC_SCALE + self.remainder[0],
                  (dist + angle * WHEEL_DISTANCE / 2) / SPIDER_ENC_SCALE + self.remainder[1]]
        counts = [round(v) for v in wanted]
        self.remainder = [w - c for w, c in zip(wanted, counts)]

        x, y, heading = self.pose2d
        d = SPIDER_ENC_SCALE * (counts[0] + counts[1]) / 2
        a = SPIDER_ENC_SCALE * (counts[1] - counts[0]) / WHEEL_DISTANCE
        if abs(a) < 1e-7:
            x += d * math.cos(heading)
            y += d * math.sin(heading)
        else:
            r = d / a
            x += -r * math.sin(heading) + r * math.sin(heading + a)
            y += r * math.cos(heading) - r * math.cos(heading + a)
            heading += a
        self.pose2d = (x, y, heading)
        return counts

    def pose2d_msg(self):
        x, y, heading = self.pose2d
        return [round(x * 1000), round(y * 1000), round(math.degrees(heading) * 100)]


class Gps:
    """RTK GPS producing NMEA like dicts (lat/lon from the planar world position).
    outages: list of (start, end) times in seconds with quality 0 (no fix)."""
    def __init__(self, convertor, noise_std=0.02, outages=(), seed=None):
        self.convertor = convertor
        self.noise_std = noise_std
        self.outages = [tuple(o) for o in outages]
        self.rng = random.Random(seed)

    def measure(self, t, x, y):
        if any(a <= t < b for a, b in self.outages):
            return {'identifier': '$GNGGA', 'lon': None, 'lon_dir': None, 'lat': None, 'lat_dir': None,
                    'quality': 0, 'sats': 0, 'alt': None}
        lon, lat = self.convertor.planar2geo((x + self.rng.gauss(0, self.noise_std),
                                              y + self.rng.gauss(0, self.noise_std)))
        return {'identifier': '$GNGGA', 'lon': lon, 'lon_dir': 'E', 'lat': lat, 'lat_dir': 'N',
                'quality': 4, 'sats': 20, 'hdop': 0.6, 'alt': 300.0, 'a_units': 'M', 'undulation': 0.0,
                'u_units': 'M', 'age': 1.0, 'stn_id': '0000'}
