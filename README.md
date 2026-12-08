# Fleet Health Monitor

A ROS 2 health monitor for a fleet of warehouse robots: it watches every robot's heartbeat,
detects five kinds of fault, and shows the fleet live in Grafana, where an operator can also
E-stop and reset robots. One broken robot does not stop the factory: its order goes to
another robot and the others drive round it.

**Simulation only.** The robots are simulated in MuJoCo; nothing here drives real hardware.

![Ten square AMRs on the one-way lane of the simulated factory](docs/factory_overview.png)

## What it does

- **Simulated fleet.** 1 to 10 square AMRs in a 14 x 10 m factory hall, each with its own
  MuJoCo physics, doing real delivery jobs (racks to CNC cells to packing to shipping) and
  charging when their battery runs low.
- **Health monitor.** Every robot sends a heartbeat at 2 Hz. The monitor turns them into a
  health state per robot (HEALTHY, DEGRADED, FAULTED, OFFLINE or UNKNOWN) and publishes an
  event for every change.
- **Five fault detectors**, tested with a fault injector: radio loss, frozen sensor, motor
  stall, low battery and E-stop (see the [fault table](#faults)).
- **Keeps production going.** A FAULTED or OFFLINE robot's order goes back to the front of
  the queue (re-picked if it was carrying the part), and the robots behind it pull out and
  pass it on the inside of the lane.
- **Telemetry.** Prometheus metrics, MQTT messages and a Grafana dashboard with a built-in
  control panel (E-STOP, RESET and test faults for every robot).
- **Three warehouse layouts** (factory loop, narrow aisle, cross dock), switched from the
  Grafana dashboard; the robots, scene and floor map follow.
- **Runbooks** for every fault, written from real injection sessions.

## Architecture

```mermaid
flowchart LR
  subgraph Fleet["Simulated fleet (one process per robot)"]
    R["robot_node r1..rN<br/>MuJoCo physics, fault injector"]
  end
  M["fleet_monitor<br/>(fleet_core: detectors, latching)"]
  D["dispatcher<br/>orders and charging"]
  C["control panel<br/>localhost:8001"]
  V["fleet viewer<br/>(optional 3D window)"]
  P[("Prometheus<br/>:9090")]
  G["Grafana :3000<br/>Fleet Health dashboard"]
  Q[("MQTT broker<br/>:1883")]

  R -- "/fleet/heartbeat 2 Hz" --> M
  R -- "/fleet/pose" --> R
  R -- "/fleet/pose" --> V
  R -- "/fleet/task_status" --> D
  D -- "/fleet/task" --> R
  M -- "/fleet/summary, /fleet/events" --> D
  M -- "/fleet/summary" --> R
  M -- "/fleet/summary" --> C
  C -- "/rN/inject_fault" --> R
  C -- "/fleet/clear_fault" --> M
  M -- "/metrics :8000" --> P --> G
  M -- "fleet/&lt;id&gt;/state, fleet/events" --> Q
  G -. "embeds" .-> C
```

The fault logic lives in [`fleet_core`](fleet_core/), a plain Python package with no ROS
imports, so it is tested on its own. The ROS 2 packages in [`ros2_ws/src`](ros2_ws/src/)
wrap it:

| Package | What is in it |
|---|---|
| `fleet_interfaces` | Messages and services: Heartbeat, HealthEvent, FleetSummary, Task, ClearFault, InjectFault |
| `fleet_monitor` | The monitor node, Prometheus and MQTT export |
| `fleet_sim` | MuJoCo robots, factory map, dispatcher, fault injector, control panel, fleet viewer |
| `fleet_bringup` | `fleet.launch.py` and the launch test |

## Quickstart

Needs Ubuntu 24.04 with ROS 2 Jazzy (`ros-jazzy-desktop`) and Docker.

```bash
git clone https://github.com/shahriar-tasnim/fleet-health-monitor.git
cd fleet-health-monitor
./install_system.sh                      # apt packages; log out and back in once (docker group)

source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv && touch .venv/COLCON_IGNORE
source .venv/bin/activate
pip install -r requirements.txt
pip install -e "fleet_core[test]"

cd ros2_ws
python -m colcon build --symlink-install
source install/setup.bash
```

Start the dashboards (Prometheus, Grafana, MQTT broker):

```bash
cd telemetry && docker compose up -d && cd ..
```

Start the fleet: 10 robots with the 3D viewer, or leave out `viewer:=true` for none.

```bash
ros2 launch fleet_bringup fleet.launch.py robots:=10 viewer:=true
```

Open **http://localhost:3000** for the Fleet Health dashboard. Press **E-STOP** on a robot and
watch it turn red while the rest carry on; press **RESET** to bring it back. From a terminal:

```bash
ros2 run fleet_sim inject_fault r3 MOTOR_STALL            # break it
ros2 run fleet_sim inject_fault r3 MOTOR_STALL off        # fix it
ros2 service call /fleet/clear_fault fleet_interfaces/srv/ClearFault "{robot_id: r3, fault: MOTOR_STALL}"
```

Launch options: `robots:=N` (default 3), `viewer:=true`, `layout:=<name>` (see
[warehouse layouts](#warehouse-layouts)), `jobs:=false` (robots just drive round the lane),
`control:=false` (no control panel), `world:=arena` (the small test arena),
`metrics_port:=`, `control_port:=`, `mqtt_host:=` / `mqtt_port:=` (`mqtt_host:=off` for none).

## Warehouse layouts

The same fleet can run in three warehouses. Pick one in Grafana: the **Warehouse layout**
list at the top of the fleet control panel, then **Load layout** and **Yes, switch**. The
robots stop, the whole fleet restarts on the new floor plan (about 20 s) and the floor map
redraws itself. For that, start the fleet through the `fleet_layout` service instead of
`ros2 launch` (it takes the same arguments):

![Fleet control panel in Grafana: Warehouse layout list, Load layout, and the confirmation](docs/layout_switch.jpg)

```bash
ros2 run fleet_sim fleet_layout robots:=10 viewer:=true          # starts on factory_loop
ros2 launch fleet_bringup fleet.launch.py robots:=10 layout:=narrow_aisle   # or just one
```

| Layout | What it is | Orders |
|---|---|---|
| `factory_loop` (default) | the original factory: a one-way loop round the conveyor line, CNC cells, racks, packing and shipping | raw stock, machined parts, spare parts, packed orders |
| `narrow_aisle` | five rack rows with four two-way picking aisles across the loop; receiving on the north side, packing and shipping on the south | inbound pallets to the aisles, picked totes to packing, packed orders to shipping |
| `cross_dock` | inbound truck doors on the north wall, outbound doors on the south, two sorting aisles in between | inbound pallets to sorting, sorted pallets out, some straight across |

| factory_loop | narrow_aisle | cross_dock |
|---|---|---|
| ![Floor map, factory loop](docs/layout_factory_loop.png) | ![Floor map, narrow aisle](docs/layout_narrow_aisle.png) | ![Floor map, cross dock](docs/layout_cross_dock.png) |
| ![The factory hall](docs/factory_overview.png) | ![Narrow aisle in MuJoCo: rack rows, picking aisles, pack benches](docs/scene_narrow_aisle.jpg) | ![Cross dock in MuJoCo: truck doors north and south, sorting tables](docs/scene_cross_dock.jpg) |

Each layout is one YAML file in
[`ros2_ws/src/fleet_sim/layouts/`](ros2_ws/src/fleet_sim/layouts/): the lane graph (a one-way
loop, two-way aisles and a one-way charging dock), stations, charging pads, what the
dispatcher orders, and the scenery (racks, benches, doors). The robots, dispatcher, monitor
zones, MuJoCo scene and floor map all come from that file; `factory_loop` keeps its
hand-made scene. Robots take the shortest drive on the graph. In a two-way aisle they keep
left of the centre line (the loop runs counter-clockwise, so every turn into or out of an
aisle is a left turn and keeping left means those turns never cross), never U-turn, and
wait 1 m before the loop until loop traffic has passed. To add a layout, copy one of the
files, run `python tools/make_floor_map.py`, and `python -m pytest ros2_ws/src/fleet_sim/test`
checks that every station and pad can be reached.

How a switch works: the control panel publishes `{"layout": name}` on MQTT
`fleet/layout/set`; `fleet_layout` stops the whole launch (Ctrl-C, then SIGTERM if needed),
starts it again with `layout:=name` and keeps the state on `fleet/layout/active` (retained).
The monitor exports the active layout as `fleet_layout_info{layout}`, which the floor map
reads.

Known limits (deadlock handling is planned for a later phase): in `narrow_aisle` robots
sometimes wait several seconds at an aisle mouth or queue for the dock, and the fleet starts
over on a switch (orders in progress are dropped, batteries start full again).

## Faults

| Fault | Detected when | State | Latched | Clears | Runbook |
|---|---|---|---|---|---|
| HEARTBEAT_TIMEOUT | no heartbeat for 3.0 s (monitor's receive time) | OFFLINE | no | next heartbeat | [heartbeat_timeout.md](docs/runbooks/heartbeat_timeout.md) |
| SENSOR_FREEZE | `sensor_value` identical for 5.0 s | DEGRADED | no | value changes | [sensor_freeze.md](docs/runbooks/sensor_freeze.md) |
| MOTOR_STALL | motion commanded, encoders still for 2.0 s | FAULTED | yes | operator clear | [motor_stall.md](docs/runbooks/motor_stall.md) |
| LOW_BATTERY | battery below 20 % | DEGRADED | no | above 25 % | [low_battery.md](docs/runbooks/low_battery.md) |
| ESTOP | robot reports its E-stop pressed | FAULTED | yes | operator clear, once released | [estop.md](docs/runbooks/estop.md) |

State priority: a latched fault makes a robot FAULTED, then a timeout makes it OFFLINE, then
any other fault makes it DEGRADED. A robot that has never sent a heartbeat is UNKNOWN.

## Measured detection latency

Time from injecting a fault to the monitor's event, measured on the running fleet with
[`tools/measure_latency.py`](tools/measure_latency.py): 10 trials per fault on r1 to r3,
raw data in [`results/latency.csv`](results/latency.csv).

| Fault | Window | Median | Min | Max | Missed |
|---|---|---|---|---|---|
| HEARTBEAT_TIMEOUT | 3.0 s | 2.76 s | 2.67 s | 3.14 s | 0 / 10 |
| SENSOR_FREEZE | 5.0 s | 5.18 s | 2.47 s | 5.48 s | 0 / 10 |
| MOTOR_STALL | 2.0 s | 2.58 s | 2.24 s | 3.52 s | 0 / 10 |
| LOW_BATTERY | none | 0.40 s | 0.18 s | 0.56 s | 0 / 10 |
| ESTOP | none | 0.42 s | 0.23 s | 0.54 s | 0 / 10 |

Results land within about half a second of the window: the window counts from the last good
heartbeat (up to 0.5 s before the injection), and detection waits for the next heartbeat
(every 0.5 s) and the next evaluation tick (every 0.1 s). One exception: the first
SENSOR_FREEZE trial fired after 2.47 s, so that robot's reading must already have stopped
changing before the injection; the other nine took 4.7 to 5.5 s. To measure again, with the
fleet running:

```bash
python tools/measure_latency.py              # about 10 minutes
```

## Dashboard

![Grafana Fleet Health dashboard: state tiles, fleet control panel, health timeline, battery and faults](docs/grafana_dashboard.jpg)

State tiles, the fleet control panel (health, job, battery and buttons for every robot), the
health timeline per robot, battery levels and faults raised per 30 s. Prometheus metrics on
`localhost:8000/metrics`: `fleet_robots{state}`, `robot_state{robot}`,
`robot_battery_pct{robot}`, `robot_x_m{robot}`, `robot_y_m{robot}`, `robot_yaw_rad{robot}`,
`fault_events_total{fault,zone}`, `fleet_layout_info{layout}`. MQTT: one retained JSON message per robot on
`fleet/<id>/state` every second, and every health change (with its zone) on `fleet/events`.

### Fleet Floor Map

![Fleet Floor Map: robots on the factory lane, r4 E-stopped in red, faults by zone](docs/floor_map_estop.png)

A second dashboard (linked from Fleet Health) draws the active layout's lanes, aisles,
charging dock and stations, every robot as a dot coloured by health state, a 2-minute trail
behind each, and faults by zone for the last hour. A zone is the station or pad a robot was
at, else its lane or aisle segment (`RACK-B → RACK-C`, `A4-N ↔ A4-S`), the dock or open
floor, from its last pose (`factory_map.zone`). It refreshes every second; in a 10-robot run
the positions it showed were at most 1.3 s behind the real ones (plus up to 1 s until the
next refresh). The map holds every layout and shows the one the monitor reports; after a
switch the old layout's trails fade out within 2 minutes. It is generated from the layout
files: after changing one, run `python tools/make_floor_map.py`.

## When a robot breaks down

With 2 of 10 robots broken (one E-stopped, one stalled), the other 8 kept delivering at about
85 % of the normal rate in a 3-minute test, and the broken robots rejoined after a reset:

- the dispatcher hands the broken robot's order to the next free robot, and if the part was
  already on board, a fresh one is picked up again;
- robots behind it pull out on the inside of the lane, drive past and rejoin (the CNC
  machines leave a gap for this);
- a robot that comes back after a radio loss is told its old order was given away.

Limits: a robot that breaks down inside the charging dock blocks the dock, and with half
the fleet broken at once the lane can still jam.

## Tests and quality

```bash
cd fleet_core && python -m pytest -q --cov=fleet_core && cd ..   # 25 tests, 99 % coverage
cd ros2_ws && ROS_DOMAIN_ID=99 python -m colcon test && python -m colcon test-result
ruff check .                                              # lint, settings in ruff.toml
```

- `fleet_core`: 25 unit tests, **99 % line coverage**.
- ROS workspace: 121 tests, including real-physics tests (a robot delivers a part, passes a
  broken robot), checks that every layout is drivable and its scene compiles, a launch test
  that brings up the whole fleet, injects faults and checks the events, and a switch test
  that restarts a real fleet through every layout and waits for all robots HEALTHY.
- CI on every push ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)): lint and core
  tests with coverage, the core tests in the Docker image, and a fresh build and test of
  the ROS workspace in the `ros:jazzy` container.

Run the ROS tests on their own `ROS_DOMAIN_ID` (as above) so a fleet you have running does
not answer the launch test.

## Repository layout

```
fleet_core/            fault logic, no ROS (detectors, health records, demo)
ros2_ws/src/           ROS 2 packages (interfaces, monitor, sim, bringup)
telemetry/             docker compose: Prometheus, Grafana (dashboard provisioned), Mosquitto
tools/                 measure_latency.py, make_floor_map.py
results/               measured latency
docs/runbooks/         one runbook per fault
docker/                test image
```
