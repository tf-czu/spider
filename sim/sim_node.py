"""
  Real-time Spider simulator based on ir-sim (https://github.com/hanruihua/ir-sim).

  The simulator replaces the Spider hardware side of the ZeroMQ link used in the configs
  (the 'receiver' Pull on 5555 and the 'transmitter' Push on 5556, both in pubsub mode):
    robot -> sim:  desired_steering [speed mm/s, angle 1/100 deg], reset
    sim -> robot:  pose2d, encoders, bumpers, orientation, scan (mm, 0 = no hit, front in the middle), nmea_data

  Run:  PYTHONPATH=<osgar> python -m sim.sim_node sim/worlds/go2point.yaml [--display]
"""
import argparse
import logging
import math
import os
import time

import numpy as np
import yaml
import zmq

from osgar.lib.route import Convertor
from osgar.lib.serialize import deserialize, serialize

from sim.models import SpiderDrive, Odometry, Gps, yaw_to_quaternion

g_logger = logging.getLogger(__name__)

STEP = 0.05  # s, 20 Hz as the Spider encoders; must match step_time in the world file
SCAN_EVERY = 2  # 10 Hz as the lidar
GPS_EVERY = 4  # 5 Hz
LOG_EVERY = 100  # steps, 5 s


class Simulator:
    """Transport independent core, step() returns the messages to be sent to the robot."""
    def __init__(self, world, display=False, rays=512, gps_ref=None, gps_outages=(), gps_noise=0.02,
                 drive=None, seed=None):
        import irsim
        self.display = display
        self.env = irsim.make(world, display=display)
        gps_config = self.load_spider_config(world).get('gps') or {}
        if gps_ref is None:
            gps_ref = gps_config.get('ref')
        if not gps_outages:
            gps_outages = gps_config.get('outages') or ()
        assert abs(self.env.step_time - STEP) < 1e-9, f"step_time in {world} must be {STEP}"
        self.robot = self.env.robot
        self.rays = rays
        assert len(self.robot.lidar.range_data) == rays + 1, "lidar2d must have number = rays + 1 (-pi..pi)"
        self.drive = drive or SpiderDrive()
        self.odometry = Odometry()
        self.gps = None if gps_ref is None else Gps(Convertor(tuple(gps_ref)), gps_noise, gps_outages, seed)
        self.bumpers = None
        self.steps = 0

    @staticmethod
    def load_spider_config(world):
        """Optional <world>.spider.yaml with settings which ir-sim does not know."""
        path = os.path.splitext(world)[0] + '.spider.yaml'
        if not os.path.exists(path):
            return {}
        with open(path) as f:
            return yaml.safe_load(f) or {}

    @property
    def sim_time(self):
        return self.steps * STEP

    @property
    def pose(self):
        x, y, yaw = self.robot.state[:3, 0]
        return float(x), float(y), float(yaw)

    @property
    def collision(self):
        return bool(self.robot.collision)

    def on_message(self, channel, data):
        if channel == 'desired_steering':
            self.drive.set_command(*data)
        elif channel == 'reset':
            self.odometry.reset()

    def scan(self):
        lidar = self.robot.lidar
        ranges = np.where(lidar.valid, lidar.range_data, 0.0)[:self.rays]  # the last ray duplicates the first one
        return np.round(ranges * 1000).astype(int).tolist()

    def step(self):
        speed, omega = self.drive.step(STEP)
        prev_yaw = self.pose[2]
        prev_xy = self.pose[:2]
        self.env.step(np.array([[speed], [omega]]))
        if self.display:
            self.env.render()
        self.steps += 1
        x, y, yaw = self.pose
        moved = math.hypot(x - prev_xy[0], y - prev_xy[1])
        direction = math.cos(prev_yaw) * (x - prev_xy[0]) + math.sin(prev_yaw) * (y - prev_xy[1])
        dyaw = math.atan2(math.sin(yaw - prev_yaw), math.cos(yaw - prev_yaw))
        counts = self.odometry.update(math.copysign(moved, direction), dyaw)

        msgs = [('encoders', counts), ('pose2d', self.odometry.pose2d_msg()),
                ('orientation', yaw_to_quaternion(yaw))]
        bumpers = [1, 1] if self.collision else [0, 0]
        if bumpers != self.bumpers:
            self.bumpers = bumpers
            msgs.append(('bumpers', bumpers))
        if self.steps % SCAN_EVERY == 0:
            msgs.append(('scan', self.scan()))
        if self.gps is not None and self.steps % GPS_EVERY == 0:
            msgs.append(('nmea_data', self.gps.measure(self.sim_time, x, y)))
        return msgs


class ZmqBridge:
    def __init__(self, sim, pub_endpoint='tcp://127.0.0.1:5555', sub_endpoint='tcp://127.0.0.1:5556'):
        ctx = zmq.Context.instance()
        self.pub = ctx.socket(zmq.PUB)
        self.pub.bind(pub_endpoint)
        self.sub = ctx.socket(zmq.SUB)
        self.sub.setsockopt_string(zmq.SUBSCRIBE, '')
        self.sub.bind(sub_endpoint)
        self.sim = sim

    def poll_commands(self):
        while self.sub.poll(0):
            channel, raw = self.sub.recv_multipart()
            self.sim.on_message(channel.decode('ascii'), deserialize(raw))

    def run(self, duration=None):
        start = time.monotonic()
        next_step = start
        try:
            while duration is None or time.monotonic() - start < duration:
                self.poll_commands()
                if self.sim.steps % LOG_EVERY == 0:
                    x, y, yaw = self.sim.pose
                    g_logger.info('t=%.0fs pose=(%.2f, %.2f, %.0f deg)%s', self.sim.sim_time, x, y,
                                  math.degrees(yaw), ' COLLISION' if self.sim.collision else '')
                for channel, data in self.sim.step():
                    self.pub.send_multipart([channel.encode('ascii'), serialize(data)])
                next_step += STEP
                delay = next_step - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_step = time.monotonic()  # cannot keep real time, do not try to catch up
        except KeyboardInterrupt:
            pass
        finally:
            self.pub.close(linger=100)
            self.sub.close(linger=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('world', help='ir-sim world yaml')
    parser.add_argument('--display', action='store_true', help='show the matplotlib window')
    parser.add_argument('--gps-ref', nargs=2, type=float, metavar=('LON', 'LAT'),
                        help='geo position of the world origin, enables nmea_data (default: gps.ref from <world>.spider.yaml)')
    parser.add_argument('--gps-outage', nargs=2, type=float, action='append', default=[], metavar=('FROM', 'TO'),
                        help='GPS without fix in the given simulation time interval (s), can be repeated (adds to the world file)')
    parser.add_argument('--duration', type=float, help='stop after the given real time (s)')
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO)
    sim = Simulator(args.world, display=args.display, gps_ref=args.gps_ref, gps_outages=args.gps_outage)
    g_logger.info('GPS %s', 'enabled' if sim.gps else 'disabled (no nmea_data!)')
    ZmqBridge(sim).run(args.duration)


if __name__ == '__main__':
    main()
