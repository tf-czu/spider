# Spider simulator (ir-sim)

Real-time 2D simulator replacing the Spider hardware side of the ZeroMQ link
(`receiver` = SUB `tcp://127.0.0.1:5555`, `transmitter` = PUB `tcp://127.0.0.1:5556`), so the application
nodes run unchanged. Requires `ir-sim` (`pip install ir-sim`) and osgar on `PYTHONPATH`.

Go2Point (waypoint [20, 0], slalom through two rows of posts in `worlds/go2point.yaml`):

    export PYTHONPATH=<osgar>:.
    python -m sim.sim_node sim/worlds/go2point.yaml --display      # terminal 1
    python -m osgar.record config/sim-go2point.json --duration 60  # terminal 2

Invasive (`path_czu_3.json`; the GPS reference and outages are in `worlds/invasive.spider.yaml`,
`--gps-ref`/`--gps-outage FROM TO` override/extend them):

    python -m sim.sim_node sim/worlds/invasive.yaml --gps-outage 20 40
    python -m osgar.record config/sim-invasive.json --duration 150

Sim -> robot channels: `pose2d`, `encoders`, `orientation`, `bumpers`, `scan` (512 rays, mm, 0 = no hit,
front in the middle), `nmea_data` (only when a GPS reference is set). Robot -> sim: `desired_steering`, `reset`.

Worlds: `step_time` must be 0.05 and the robot needs a `lidar2d` with `number: 513` over 2*pi.
Tests: `python -m unittest discover -s sim -t .`
