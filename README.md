# Fleet Health Monitor

[![CI](https://github.com/shahriar-tasnim/fleet-health-monitor/actions/workflows/ci.yml/badge.svg)](https://github.com/shahriar-tasnim/fleet-health-monitor/actions/workflows/ci.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![MuJoCo](https://img.shields.io/badge/sim-MuJoCo-orange)
![Grafana](https://img.shields.io/badge/Grafana-Prometheus-F46800?logo=grafana&logoColor=white)
![Tests](https://img.shields.io/badge/tests-224%20passing-brightgreen)
![Coverage](https://img.shields.io/badge/core%20coverage-98%25-brightgreen)
[![License: Apache 2.0](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

A ROS 2 health monitor for a fleet of warehouse robots: it watches every robot's heartbeat,
detects seven kinds of fault (including traffic jams), and shows the fleet live in Grafana,
where an operator can also E-stop and reset robots. One broken robot does not stop the
factory: its order goes to another robot and the others drive round it.

**Simulation only.** The robots are simulated in MuJoCo; nothing here drives real hardware.

![Demo: r4 is E-stopped, turns red on the live floor map, its order goes to another robot and the other nine drive round it; RESET brings it back](docs/demo/estop.gif)

## At a glance

| | |
|---|---|
| **Fleet** | 10 simulated AMRs, each its own MuJoCo process, doing real delivery jobs in three warehouse layouts |
| **Detection** | 7 fault types; measured median latency 0.4 to 5.2 s, 0 missed in 50 injected faults |
| **Resilience** | 2 of 10 robots broken, the other 8 kept delivering at about 85 % of normal |
| **Dispatch** | V2 delivers **6 to 11 % more orders** than V1 and rush orders arrive **56 to 61 % sooner** |
| **Alerts** | Critical faults on your phone in under a second, with escalation, and no account anywhere |
| **Quality** | 224 tests (62 core at 98 % coverage, 162 ROS incl. launch and real-physics tests), CI on every push |

### How it fits together

```mermaid
flowchart LR
  R["10 robots<br/>(MuJoCo + ROS 2)"] -- "heartbeat 2 Hz" --> M["Health monitor<br/>7 fault detectors"]
  M -- "faults, summary" --> D["Dispatcher<br/>re-assigns orders"]
  D -- "tasks" --> R
  M -- "metrics" --> G["Prometheus + Grafana<br/>live floor map"]
  G -- "E-STOP / RESET / layout" --> R
  M -- "critical faults" --> A["Alerts<br/>ntfy phone + desktop"]
```

The robot-free core ([`fleet_core`](fleet_core/)) holds all the fault and alert logic as plain
Python, so it is unit tested without ROS; the full topic-level diagram is under
[Architecture](#architecture).

### V2 in 30 seconds

| Traffic jams caught and cleared | Same software, three warehouses |
|---|---|
| ![A test obstacle stops r3, the robots behind it queue with yellow rings, JAM is raised and after 60 s r3 is taken out of service so the jam clears](docs/demo/traffic_jam.gif) | ![Factory loop, narrow aisle and cross dock running the same fleet software side by side](docs/demo/three_layouts.png) |

## What it does

- **Simulated fleet.** 1 to 10 square AMRs in a 14 x 10 m factory hall, each with its own
  MuJoCo physics, doing real delivery jobs (racks to CNC cells to packing to shipping) and
  charging when their battery runs low.
- **Health monitor.** Every robot sends a heartbeat at 2 Hz. The monitor turns them into a
  health state per robot (HEALTHY, DEGRADED, FAULTED, OFFLINE or UNKNOWN) and publishes an
  event for every change.
- **Seven fault detectors**, tested with a fault injector: radio loss, frozen sensor, motor
  stall, low battery, E-stop, no progress and traffic jam (see the [fault table](#faults)).
- **Keeps production going.** A FAULTED or OFFLINE robot's order goes back to the front of
  the queue (re-picked if it was carrying the part), and the robots behind it pull out and
  pass it on the inside of the lane.
- **Telemetry.** Prometheus metrics, MQTT messages and a Grafana dashboard with a built-in
  control panel (E-STOP, RESET and test faults for every robot).
- **Three warehouse layouts** (factory loop, narrow aisle, cross dock), switched from the
  Grafana dashboard; the robots, scene and floor map follow.
- **Alerts with escalation, no accounts.** A critical fault is pushed at once to a
  self-hosted ntfy server (phone app or browser) and as a desktop notification; if nobody
  acknowledges it, it comes back louder every 5 minutes. Ack from the phone or from Grafana.
- **Traffic jams handled.** Robots that are healthy but not getting anywhere are caught
  (NO_PROGRESS, JAM), merge points are one robot at a time, and a jam that lasts takes its
  robot out of service so the others drive round it. Waiting robots get a ring on the map.
- **Smarter dispatch and charging.** Free robots and waiting orders are matched fleet-wide,
  rush orders go first, a robot only takes a job it can finish above a 20% battery reserve,
  and charging is staggered so the fleet never runs low at once.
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
  A["fleet_alerts<br/>(fleet_core.alerts)<br/>ack + metrics :8002"]
  N[("ntfy :8090<br/>phone / browser")]
  K["desktop<br/>notify-send"]
  V["fleet viewer<br/>(optional 3D window)"]
  P[("Prometheus<br/>:9090")]
  G["Grafana :3000<br/>Fleet Health dashboard"]
  Q[("MQTT broker<br/>:1883")]

  R -- "/fleet/heartbeat 2 Hz" --> M
  R -- "/fleet/pose" --> R
  R -- "/fleet/zone_claims" --> R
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
  M -- "/fleet/events" --> A
  A -- "push" --> N
  A --> K
  N -. "Ack button" .-> A
  C -- "Ack" --> A
  A -- "/metrics :8002" --> P
```

The fault logic lives in [`fleet_core`](fleet_core/), a plain Python package with no ROS
imports, so it is tested on its own. The ROS 2 packages in [`ros2_ws/src`](ros2_ws/src/)
wrap it:

| Package | What is in it |
|---|---|
| `fleet_interfaces` | Messages and services: Heartbeat, HealthEvent, FleetSummary, Task, ZoneClaim, ClearFault, InjectFault |
| `fleet_monitor` | The monitor node, Prometheus and MQTT export, the alerts node (ntfy and desktop) |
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
pip install -e "fleet_bench[test,ml]"      # benchmark harness (bench_recorder, bench_injector); ml: B4

cd ros2_ws
python -m colcon build --symlink-install
source install/setup.bash
```

Start the dashboards (Prometheus, Grafana, MQTT broker, ntfy for alerts):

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
Alert options are listed under [alerts](#alerts), traffic options under
[traffic](#traffic-jams-and-merge-points).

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
wait 1 m before the loop for their turn at the merge point (see
[traffic](#traffic-jams-and-merge-points)). To add a layout, copy one of the
files, run `python tools/make_floor_map.py`, and `python -m pytest ros2_ws/src/fleet_sim/test`
checks that every station and pad can be reached.

How a switch works: the control panel publishes `{"layout": name}` on MQTT
`fleet/layout/set`; `fleet_layout` stops the whole launch (Ctrl-C, then SIGTERM if needed),
starts it again with `layout:=name` and keeps the state on `fleet/layout/active` (retained).
The monitor exports the active layout as `fleet_layout_info{layout}`, which the floor map
reads.

Known limits: the fleet starts over on a switch (orders in progress are dropped, batteries
start full again). Traffic at merge points and jams: see [traffic](#traffic-jams-and-merge-points).

## Traffic: jams and merge points

![Fleet Floor Map: a queue of robots behind r3, each ringed in yellow while it waits](docs/traffic_jam_rings.png)

Robots can be perfectly healthy and still get nowhere: queued behind a robot that is
waiting for something, or two robots each waiting for the other. The monitor catches that,
and the fleet clears it by itself.

- **NO_PROGRESS** (warning, DEGRADED): a robot with somewhere to go (a pickup, drop-off or
  pad) whose route distance has not shrunk by 0.3 m for 20 s, even with no motor command.
  Every heartbeat carries the robot's remaining route (`route_remaining_m`).
- **JAM** (critical, DEGRADED): two or more robots have been waiting 15 s behind one robot
  that is not moving, or robots wait for each other in a circle (a deadlock). Each waiting
  robot says whom it waits for (`blocked_by` in the heartbeat: the robot just ahead, or the
  robot whose turn it is at a merge point), and the monitor follows those links to the robot
  at the front: the JAM is raised on that one, with its zone and layout, and the log names
  the queue (`r3: ... (JAM raised) at CNC-2, queued behind it: r1 r2`).
- **Recovery.** The robot at the front is nudged when the JAM is raised and every 20 s
  after: it forgets the pass it planned, drives on round the loop if it has gone past its
  stop, gives up its merge claim, and backs off a little if there is room behind it. If the
  JAM is still there after 60 s, it is latched: the robot goes FAULTED and stands still, its
  order goes to another robot, the others drive round it, and an operator presses RESET
  (see the [JAM runbook](docs/runbooks/jam.md)).
- **Merge points are one robot at a time.** The dock exit and both ends of every aisle are
  zones (plus any `reserve:` nodes in a layout file). A robot claims the zone 1.8 m before it
  and enters only when nobody is inside and nobody claimed it earlier; otherwise it waits at
  the edge (first come, first served; robots tell each other on `/fleet/zone_claims`). This
  replaced "loop traffic always goes first", so robots waiting at an aisle exit or the dock
  exit get their turn. The old rule is still there as a second planner for the
  [benchmark](docs/benchmark.md#traffic-planners): `traffic:=priority`.
- **The PACK-2 bug** is fixed: a robot passing a broken robot never pulls out past its own
  station (it stops there first), and if a pass ever does carry it beyond its stop it drives
  on round the loop instead of turning back against the one-way lane.
- **Obstacle test fault**: the **Obstacle** button in the control panel (or
  `ros2 run fleet_sim inject_fault r3 OBSTACLE`) puts something in front of a robot: it waits,
  nothing is broken, and the robots behind it queue up, which is how the jam handling was
  tested live.

On the floor map a robot that has waited more than 3 s for another one gets a yellow ring.
Metrics on `localhost:8000/metrics`: `jam_events_total{zone}`, `robot_blocked_s{robot}`
(waiting right now) and `robot_blocked_seconds_total{robot}`. Launch options:
`no_progress_s:=20`, `jam_s:=15`, `jam_fault_s:=60` (0 = never fault a jammed robot),
`traffic:=zones` (or `priority`: no merge zones, loop traffic first).

## Dispatch and charging

Every half second the dispatcher (`fleet_sim/dispatch.py`, no ROS) matches the free robots
and the waiting orders fleet-wide, cheapest pair first. A pair costs the drive to the
pickup, minus 0.1 m for every second the order has waited, minus 15 m for a rush order
(about one in ten), plus 3 m for every robot already heading to that pickup.

- **Battery check.** A robot only takes an order if its battery after the job and the drive
  back to the dock stays above 20%. Each robot's drain rate is measured from its own
  reports while it drives.
- **Charge scheduling.** A robot charges when no waiting order is safe for it, or below
  45%. When the dock is idle, the lowest robot in the fleet tops up early (below 65%), so
  charging is spread out instead of everyone running low together.
- **V1 rules kept** for comparison: `ros2 run fleet_sim dispatcher --ros-args -p policy:=v1`
  (nearest pickup, charge below 50%). The fleet launch uses v2.

Benchmark: `python -m fleet_sim.benchmark` (in `ros2_ws/src/fleet_sim`) runs both policies
on every layout, 10 robots, 30 minutes, seeds 1 to 6, on a simple fleet model: the real
dispatcher, robots driving the layout's routes at 0.44 m/s, 3 s to load or unload, one robot
per station, battery drain and charging as in the sim, but no traffic between robots. The
model is for comparing policies on the same orders; MuJoCo runs are slower in absolute terms.
Results in [`results/dispatch_benchmark.csv`](results/dispatch_benchmark.csv), averaged:

| Layout | Deliveries per 10 min (V1 → V2) | Mean order lead time | Rush order lead time | Lowest battery |
| --- | --- | --- | --- | --- |
| factory_loop | 87.4 → 95.4 (+9%) | 205 → 188 s | 209 → 93 s | 4.9 → 12.3% |
| cross_dock | 97.8 → 103.7 (+6%) | 186 → 176 s | 186 → 78 s | 14.8 → 20.4% |
| narrow_aisle | 126.0 → 139.8 (+11%) | 146 → 131 s | 148 → 57 s | 13.2 → 20.8% |

![V1 vs V2 dispatch: deliveries per 10 min up 6 to 11 %, rush orders 56 to 61 % faster, lowest battery 5.6 to 7.6 points higher](docs/demo/dispatch_results.png)

The trade-off: the slowest order waits longer with V2 (worst case 445 s against 345 s in the
factory), because distance now counts for more than age.

## Faults

| Fault | Detected when | State | Latched | Clears | Runbook |
|---|---|---|---|---|---|
| HEARTBEAT_TIMEOUT | no heartbeat for 3.0 s (monitor's receive time) | OFFLINE | no | next heartbeat | [heartbeat_timeout.md](docs/runbooks/heartbeat_timeout.md) |
| SENSOR_FREEZE | `sensor_value` identical for 5.0 s | DEGRADED | no | value changes | [sensor_freeze.md](docs/runbooks/sensor_freeze.md) |
| MOTOR_STALL | motion commanded, encoders still for 2.0 s | FAULTED | yes | operator clear | [motor_stall.md](docs/runbooks/motor_stall.md) |
| LOW_BATTERY | battery below 20 % | DEGRADED | no | above 25 % | [low_battery.md](docs/runbooks/low_battery.md) |
| ESTOP | robot reports its E-stop pressed | FAULTED | yes | operator clear, once released | [estop.md](docs/runbooks/estop.md) |
| NO_PROGRESS | has somewhere to go, route not 0.3 m shorter for 20 s | DEGRADED | no | gets closer | [no_progress.md](docs/runbooks/no_progress.md) |
| JAM | 2+ robots waiting 15 s behind it while it stands still, or a deadlock | DEGRADED, FAULTED after 60 s | after 60 s | queue moves on; operator clear once latched | [jam.md](docs/runbooks/jam.md) |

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
`fault_events_total{fault,zone}`, `fleet_layout_info{layout}`, `jam_events_total{zone}`,
`robot_blocked_s{robot}`, `robot_blocked_seconds_total{robot}`; and from the alerts node on
`localhost:8002/metrics`: `fleet_alert_unacked{robot,fault,severity,zone,layout,runbook}`
(value: when it was raised) and `fleet_alerts_sent_total{kind}`. MQTT: one retained JSON message per robot on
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

## Alerts

![ntfy in the browser: an E-stop alert and its escalation, each with Ack and Runbook buttons](docs/alerts_ntfy.png)

When a robot breaks down, the `fleet_alerts` node tells you, with nothing to sign up for:
no email, no phone number, no account anywhere.

| Fault | What happens |
|---|---|
| ESTOP, MOTOR_STALL, HEARTBEAT_TIMEOUT (offline), JAM | **critical**: sent at once. Not acknowledged after 5 min, it is sent again as urgent (ntfy top priority, critical desktop notification), and again every 5 min, up to 6 reminders |
| LOW_BATTERY, SENSOR_FREEZE, NO_PROGRESS | **warning**: collected for 60 s and sent as one message; never escalates |
| any fault cleared | a "Resolved" message (only if the alert had been sent) |

Every alert says which robot, the fault, the zone it was in, the layout, the time and a link
to the [runbook](docs/runbooks/). The same fault on the same robot is one alert while it
lasts. Acknowledging stops the reminders; the alert stays on the list until the fault is
cleared.

Where alerts go:

- **ntfy** ([ntfy.sh](https://ntfy.sh), open source), run by `docker compose` on
  **http://localhost:8090**, topic `fleet-alerts`. No login: anyone who can reach the port
  can read the topic, so keep it on your own network.
- **Desktop notifications** with `notify-send` (on by default on Ubuntu; `libnotify-bin`).
- **Grafana**: an *Active alerts* table on Fleet Health and the Floor Map lists every
  unacknowledged alert with a runbook link, and the fleet control panel shows them with an
  **Ack** button.

![Fleet Health: Active alerts table and the control panel's alert list with Ack buttons](docs/alerts_fleet_health.png)

### Subscribe, no account needed

- **Browser on this computer:** open **http://localhost:8090/fleet-alerts**. Click
  *Grant now* if you want the browser to pop up notifications too.
- **Android phone** on the same Wi-Fi: install the free *ntfy* app (Google Play or
  F-Droid), tap **+**, enter topic `fleet-alerts`, tick *Use another server* and enter
  `http://<laptop IP>:8090` (find the IP with `hostname -I`). The app asks for no account.
  If nothing arrives, allow port 8090 and 8002 through the firewall (`sudo ufw allow 8090`,
  `sudo ufw allow 8002`).
- **Any phone or tablet browser** on the same Wi-Fi: `http://<laptop IP>:8090/fleet-alerts`.
- **iPhone:** the ntfy iOS app works with a self-hosted server only while the app is open
  (iOS background push goes through ntfy.sh); use the browser page, or the public option
  below.

**Ack** on an alert (phone app or web page) sends a POST to the alerts node on
`http://<laptop IP>:8002/alerts/<id>/ack`, so the phone has to be on the same network.
**Ack** in the Grafana control panel does the same. Both are verified to stop the reminders.

**Away from home (optional, off by default):** `ntfy_public_topic:=<long random name>` also
sends every alert to the public server ntfy.sh, still without an account. Make the topic
long and random (`python3 -c "import secrets; print('fleet-' + secrets.token_urlsafe(18))"`)
and subscribe to it in the app without changing the server. Privacy: anyone who knows or
guesses the topic can read the alerts (robot names, faults, zones, runbook links), and they
pass through a server you do not run. Ack buttons still only work on your own network.

Launch options (for `ros2 launch fleet_bringup fleet.launch.py` and `fleet_layout`):

| Option | Default | |
|---|---|---|
| `alerts:=` | `true` | `false` for no alerts node |
| `ntfy_url:=` | `http://localhost:8090` | `off` for no self-hosted ntfy |
| `ntfy_topic:=` | `fleet-alerts` | |
| `ntfy_public_topic:=` | `off` | topic on ntfy.sh, see above |
| `desktop_alerts:=` | `true` | |
| `escalate_after_s:=` | `300` | seconds before the first reminder (and between reminders) |
| `alerts_port:=` | `8002` | ack endpoint, `/alerts` (JSON) and `/metrics` |

From a terminal: `curl localhost:8002/alerts` lists them,
`curl -X POST localhost:8002/alerts/3/ack` acknowledges alert 3, and
`curl -X POST 'localhost:8002/alerts/ack?robot=r4'` acknowledges all of r4's.

Measured on a test stack (10 robots, reminders after 30 s): E-STOP pressed in Grafana showed
up in the ntfy web page in 0.6 s and on the desktop in 0.7 s; the reminder came 30 s later at
top priority with a critical desktop notification; Ack from the ntfy page and from Grafana
each stopped the reminders; RESET sent "Resolved" about 1.4 s later.

The rules are in [`fleet_core/alerts.py`](fleet_core/fleet_core/alerts.py) (no ROS, unit
tested); the node is
[`fleet_monitor/alerts_node.py`](ros2_ws/src/fleet_monitor/fleet_monitor/alerts_node.py).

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

## Commands cheat sheet

Every new terminal needs these three lines first (from the repository folder):

```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source ros2_ws/install/setup.bash
```

After pulling new code (stop the fleet first with Ctrl-C):

```bash
git checkout main && git pull
cd ros2_ws && python -m colcon build --symlink-install && source install/setup.bash && cd ..
cd telemetry && docker compose up -d && cd ..        # also starts anything new, like ntfy
```

Run it:

```bash
ros2 run fleet_sim fleet_layout robots:=10 viewer:=true       # fleet, layouts switchable from Grafana
```

| Open | What |
|---|---|
| http://localhost:3000 | Grafana: Fleet Health and Fleet Floor Map |
| http://localhost:8090/fleet-alerts | ntfy alerts in the browser |
| http://localhost:8001 | fleet control panel on its own |
| http://localhost:9090 | Prometheus |

Useful extras:

```bash
ros2 run fleet_sim inject_fault r3 MOTOR_STALL        # break a robot (add "off" to fix)
ros2 run fleet_sim inject_fault r3 OBSTACLE           # block a robot: watch the jam handling
curl localhost:8002/alerts                            # open alerts as JSON
curl -s localhost:8000/metrics | grep robot_blocked_s # who is waiting for another robot
cd telemetry && docker compose down && cd ..          # stop the dashboards
```

## Tests and quality

```bash
cd fleet_core && python -m pytest -q --cov=fleet_core && cd ..   # 62 tests, 98 % coverage
cd ros2_ws && ROS_DOMAIN_ID=99 python -m colcon test && python -m colcon test-result
ruff check .                                              # lint, settings in ruff.toml
```

- `fleet_core`: 62 unit tests, **98 % line coverage**, including NO_PROGRESS and JAM
  (queues, deadlocks, the 60 s latch).
- ROS workspace: 162 tests, including the alerts node with fake channels (escalation, ack
  over HTTP, resolved, metrics), the ntfy and desktop channels, real-physics tests (a robot
  delivers a part, passes a broken robot, the PACK-2 overshoot case, two robots meeting at
  the dock exit and at an aisle exit), merge-zone rules, checks that every layout is drivable and its scene compiles, a launch test
  that brings up the whole fleet, injects faults and checks the events, and a switch test
  that restarts a real fleet through every layout and waits for all robots HEALTHY.
- CI on every push ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)): lint and core
  tests with coverage, the core tests in the Docker image, and a fresh build and test of
  the ROS workspace in the `ros:jazzy` container.

Run the ROS tests on their own `ROS_DOMAIN_ID` (as above) so a fleet you have running does
not answer the launch test.

## Repository layout

```
fleet_core/            fault logic and alert rules, no ROS (detectors, health records, alerts, demo)
fleet_bench/           benchmark harness, no ROS: telemetry tap, schedules, labels, scoring, detector, baselines, grid
fleet_fastsim/         fast offline runner: the real fleet code on a simulated clock, no ROS
ros2_ws/src/           ROS 2 packages (interfaces, monitor, sim, bringup)
telemetry/             docker compose: Prometheus, Grafana (dashboards provisioned), Mosquitto, ntfy
tools/                 measure_latency.py, make_floor_map.py
results/               measured latency
docs/runbooks/         one runbook per fault
docs/demo/             README demo GIFs and V2 result cards
docker/                test image
```

## License

[Apache License 2.0](LICENSE), the same licence the ROS 2 packages already declare.
