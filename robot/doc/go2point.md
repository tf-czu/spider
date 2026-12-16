# go2point – drive to a waypoint (test node)

The node `robot.go2point:Go2Point` drives the robot to a waypoint given in the configuration. It exists to test
`local_map` and the local planner (`osgar.lib.local_planner`) on a real robot or in `osgar.replay`.

## Overview

| | |
|---|---|
| Inputs | `pose3d`, `gridmap` |
| Output | `desired_steering` = `[speed (mm/s), steering angle (1/100 deg)]` (see `osgar.platforms.spider`) |
| Dependencies | `numpy`, `osgar.lib.local_planner` |

## How it works

1. `pose3d` – `[[x, y, z], [qx, qy, qz, qw]]` in meters. The robot is assumed to start at (0, 0), the waypoint is
   given in the same frame.
2. For every `gridmap` (from `osgar.proc.local_map`, world-aligned, 1 = obstacle, 0 = free, -1 = unknown, robot in
   the middle) the node:
   - computes the desired direction to the waypoint relative to the robot heading,
   - passes the obstacles to `LocalPlanner.update_gridmap(...)` and asks for the recommended direction
     (`recommend`), unknown cells are not obstacles,
   - measures the distance to the nearest obstacle in a corridor of `corridor_width` along the chosen direction,
   - sets the speed: `speed` when the obstacle is farther than `slow_dist`, linearly slower down to zero at
     `stop_dist`, zero when closer. The speed is **only** reduced because of obstacles,
   - publishes `desired_steering`. The direction is used as the steering angle of the wheels and limited to ±80°
     (the limit of the Spider platform).
3. When the robot is closer to the waypoint than `arrival_dist`, it publishes `[0, 0]` and stays stopped.
4. Without `pose3d` nothing is published. With a missing `gridmap` there is no new command.

## Configuration (`init`)

| parameter | default | meaning |
|---|---|---|
| `waypoint` | [0, 0] | Target `[x, y]` in meters, in the `pose3d` frame. |
| `speed` | 0.5 | Cruise speed in m/s. |
| `resolution` | 0.2 | Cell size of `gridmap` in meters. It has to be the same as `resolution` of `local_map` (the map itself does not carry it). |
| `arrival_dist` | 0.5 | The waypoint is reached when the robot is closer than this (m). |
| `stop_dist` | 1.6 | Stop when the nearest obstacle in the driving direction is closer than this (m). |
| `slow_dist` | 3.0 | Start slowing down when the nearest obstacle is closer than this (m). |
| `corridor_width` | 2.0 | Width (m) of the corridor along the driving direction checked for obstacles. The Spider is about 1.6 m wide, so 2 m leaves a margin. |
| `direction_adherence` | 90 | Local planner: how strongly the robot sticks to the direction to the waypoint (degrees). |
| `max_obstacle_distance` | 4.0 | Local planner: obstacles farther than this (m) are ignored. Should be larger than `slow_dist`. |
| `obstacle_influence` | 2.0 | Local planner: how wide a berth the planner gives to obstacles (m). |

## Wiring

See `config/test-go2point.json`:

```
localization.pose3d -> app.pose3d, local_map.pose3d
scan.scan           -> local_map.scan
receiver.bumpers    -> local_map.bumpers
local_map.gridmap   -> app.gridmap
app.desired_steering -> transmitter.desired_steering
```

## Tests

```
PYTHONPATH=<path to osgar> python -m unittest robot.test_go2point
```

## Limitations

- Only the local map is used, so the node can get stuck in a dead end (e.g. a concave obstacle in front of the
  waypoint) – there is no global planning.
- When all directions are blocked the robot stops (the speed is zero within `stop_dist`).
- The waypoint is not checked for reachability.
