# Benchmark harness

Tooling for the fleet-incident benchmark: inject labelled incidents into the simulated
fleet, record what an outside monitor may see, label the ground truth from data it may not
see, and score any monitor's alerts. No experiments are defined here, only the pipeline.

```
schedule.json ──► bench_injector ──► applied.jsonl ─┐
                                                    ├─► fleet_bench.labels ──► incidents.json ─┐
fleet ──► bench_recorder ──► privileged.jsonl ──────┘                                          ├─► fleet_bench.score
                         ├─► telemetry.jsonl ──► monitor under test ──► alerts.jsonl ──────────┤
                         └─► events.jsonl (the V2 monitor, scored as a baseline) ──────────────┘
```

## The rule that keeps it fair

A monitor under test reads **only `telemetry.jsonl`**: one VDA 5050 v2.1-shaped `state`
record per heartbeat (pose, velocity, driving, battery and charging, order progress, errors,
safetyState). It must never
read `privileged.jsonl`, which carries each robot's own `blocked_by` (from the merge locks
and queue logic). The labeller uses that to build ground truth. The existing V2 jam detector
reads `blocked_by` directly, so as it stands it is the **Oracle** baseline, not a
telemetry-only one.

`driving` means what VDA 5050 says: the vehicle is really moving or turning. It is not "told to
move", so a robot with a jammed motor reports `driving: false`, just like one that waits.
`orderId`, `lastNodeId` and `nodeStates` (the nodes still to drive to) come from the robot's own
job status; a robot with no job that drives round the loop reports the order `roam`. The
reference detector does not read these order fields; they are recorded so an ablation can
measure how much they would add.

## Scenarios

| ID | Scenario | Label | Injected with | Status |
|---|---|---|---|---|
| S1 | Transient merge congestion | congestion (benign) | order rate | found by the labeller, not injected |
| S2 | Head-on deadlock | deadlock | `WRONG_WAY` (new) | ready |
| S3 | Livelock (emulated) | livelock | `YIELD_LOOP` (new) on two neighbours | ready |
| S4 | Breakdown in an aisle | single_robot_stop | `MOTOR_STALL` | ready |
| S5 | Single-robot E-stop | estop | `ESTOP` | ready |
| S6 | Zone E-stop | estop | `ESTOP` on every robot near one point | ready |
| S7 | External obstruction | single_robot_stop | `OBSTACLE` | ready |
| S8 | Telemetry dropout | comms_loss | `TELEMETRY_DROPOUT` (new) | ready |
| S9 | Battery drop | single_fault | `LOW_BATTERY` | ready |

S4 and S7 share one class. With `driving` as the standard defines it, a jammed motor and an
object in front of the robot give the same telemetry: a robot that stands still for no visible
reason. `sid` in incidents.json still tells them apart, for per-scenario recall.

`WRONG_WAY` turns a robot round to drive against the lane until it meets another robot
head-on; both stop and each waits for the other, a real circular wait. If no robot comes the
other way before the injection ends, the robot only blocks the lane: the labeller sees no
waiting ring and labels the incident `single_robot_stop` instead of `deadlock` (`ring` in
incidents.json says which happened).

`YIELD_LOOP` makes a robot edge forward and back off by the same distance every 1.5 s. It is
given to two neighbouring robots at once, chosen when it fires. This reproduces what a
livelock looks like from outside (both robots moving, no net progress, a queue behind) but
not its cause, so the paper should call S3 emulated.

`TELEMETRY_DROPOUT` stops heartbeats and job status while the robot keeps driving and
still shares its pose and zone claims with the other robots, so traffic stays safe and only
the monitor loses sight of it.

## One run

```bash
source /opt/ros/jazzy/setup.bash && source .venv/bin/activate && source ros2_ws/install/setup.bash
RUN=bench_runs/factory_loop_r10_s1

python -m fleet_bench.scenarios --robots 10 --minutes 120 --seed 1 --out $RUN/schedule.json
ros2 run fleet_sim fleet_layout robots:=10 layout:=factory_loop jam_fault_s:=0 &   # the fleet
ros2 run fleet_sim bench_recorder --ros-args -p out_dir:=$RUN &              # start before the injector
ros2 run fleet_sim bench_injector --ros-args -p schedule:=$RUN/schedule.json -p out_dir:=$RUN
# let the recorder run on for the cooldown (2 min), then Ctrl-C the recorder and the fleet

python -m fleet_bench.labels --privileged $RUN/privileged.jsonl \
    --injections $RUN/applied.jsonl --out $RUN/incidents.json
python -m fleet_bench.score --incidents $RUN/incidents.json --alerts $RUN/events.jsonl \
    --robots 10 --hours 2 --json $RUN/score_v2.json
```

`--alerts` takes either a monitor's alerts (`{"t", "robot", "label", "root"}` per line) or
the V2 monitor's `events.jsonl`, which is converted automatically (JAM and NO_PROGRESS
count as detected but unclassified).

## Traffic planners

The detector under test must not depend on how the fleet plans its traffic, so every run is
repeated under two planners, chosen with the `traffic` launch argument:

| `traffic:=` | Rule at merge points (aisle exits, dock exit) |
|---|---|
| `zones` (default) | Each merge point is a zone that one robot holds at a time; robots claim it over `/fleet/zone_claims` and take turns first come, first served. JAM nudges back the robot others queue behind. |
| `priority` | No reservations and no claims: a robot joining the loop waits until no loop robot is coming towards the merge point (loop traffic has right of way). |

Under both, the heartbeat's `blocked_by` names the robot a waiting robot waits for (the zone
holder, or the loop robot it gives way to), so the ground truth labeller works unchanged.
Neither planner's internals reach `telemetry.jsonl`.

```bash
ros2 run fleet_sim fleet_layout robots:=10 layout:=factory_loop traffic:=priority
```

**Keep the old monitor's recovery off** (`jam_fault_s:=0`). Otherwise the V2 monitor latches
long jams as faults that wait for an operator RESET, nobody presses it in a benchmark run,
and the fleet can freeze for the rest of the run (seen in a development run under
`traffic:=priority`), which changes the run for every monitor scored on it.

## Reference detector

`fleet_bench.detector` is the proposed method: it reads only `telemetry.jsonl` and writes
`alerts.jsonl`, one alert per incident, with a class and the robot to blame.

```bash
python -m fleet_bench.detector --telemetry $RUN/telemetry.jsonl --out $RUN/alerts.jsonl
python -m fleet_bench.score --incidents $RUN/incidents.json --alerts $RUN/alerts.jsonl \
    --robots 10 --hours 2 --json $RUN/score_ours.json
```

Every 0.5 s of telemetry it:

1. marks robots stopped (under 0.03 m/s for 1 s) or silent (no report for 3 s while the
   rest of the fleet still reports);
2. learns the normal traffic direction on a 0.5 m grid from how robots drive (no map, no
   planner);
3. builds an inferred wait-for graph: a stopped robot waits for the nearest robot in front
   of it within 1.2 m; with nobody in front but a moving robot within 2 m (or one in the
   last 10 s) it is giving way, which is normal;
4. raises an incident on the robot to blame:

| Class | Telemetry evidence | Blamed |
|---|---|---|
| comms_loss | no reports for 3 s | the silent robot |
| estop | `safetyState.eStop` set (E-stops within 5 m join the first) | first robot to stop |
| single_fault | battery falls 10 points at once (or goes below `battery_low_pct`, off by default) | that robot |
| deadlock | a cycle in the wait-for graph for 10 s | the robot in the cycle going most against the traffic |
| livelock | kept moving for 20 s but stayed within 0.4 m | that robot (others within 3 m join) |
| single_robot_stop | stopped 15 s with nobody in front, not giving way, not charging | that robot |

A queue whose head is moving or giving way is congestion: no alert. A robot that an active
incident already explains (its root, or waiting on it through the graph) raises nothing
new, and a root whose inferred incident just ended raises no new inferred one for 60 s (silence, E-stop and battery drop always raise). All thresholds are in
`Config` and can be overridden with `--config file.json`, for the threshold sweeps. The CLI
also prints CPU time per tick for the cost metric.

**Tuning discipline.** Thresholds so far were set on development runs on factory_loop and
narrow_aisle only (seed 11 and earlier smoke seeds). They were checked on 540 tuning episodes
of those two layouts (seeds 101 to 105, experiments/README.md). 14 variants of the stop and
giving-way rules, tried on seeds 101 and 102, gave a mean F1 between 0.884 and 0.898 against
0.891 for the defaults, so the defaults were kept. **They are frozen at tag `paper-v1`.** The
paper's runs use seeds 1 to 10, and cross_dock, which nobody looked at before the freeze.

**First development numbers** (out of date, and not for the paper: these are the runs the
thresholds were set on, and they were made while `driving` still meant "told to move" and
motor stalls had their own class). 10 robots, 60 simulated minutes, all scenarios S2 to S9 (schedule seed 11, 10 per hour),
`jam_fault_s:=0`, scored with `fleet_bench.score`:

| Layout, planner | Monitor | Recall | Precision | Alerts per incident | Class macro-F1 | Root cause |
|---|---|---|---|---|---|---|
| factory_loop, zones | V2 monitor | 0.90 | 0.75 | 3.0 | 0.50 | 0.89 |
| | Telemetry-only | 1.00 | 0.92 | 1.1 | 1.00 | 1.00 |
| factory_loop, priority | V2 monitor | 1.00 | 0.57 | 2.7 | 0.50 | 0.90 |
| | Telemetry-only | 1.00 | 0.85 | 1.1 | 1.00 | 1.00 |
| narrow_aisle, zones | V2 monitor | 0.58 | 0.87 | 6.6 | 0.60 | 0.67 |
| | Telemetry-only | 0.58 | 1.00 | 1.7 | 1.00 | 1.00 |
| narrow_aisle, priority | V2 monitor | 0.64 | 0.91 | 16.4 | 0.67 | 0.83 |
| | Telemetry-only | 0.64 | 0.82 | 1.3 | 0.65 | 1.00 |

Median detection latency is about 3 s for V2 and 4.5 to 9 s for the telemetry-only
detector (it waits for evidence to persist). Known misses: a merge-zone reservation ring
where the robot waited for is behind it (invisible in telemetry: it looks like an
obstruction), an obstacle hit while already in a queue, and S9 when the battery was already
below 15 % (the injection then changes nothing; the schedule should skip it).

## Metrics

`fleet_bench.score` reports event recall over non-benign incidents, alert precision, F1,
detection latency (median and p90), false alarms per robot-hour (alerts on congestion or on
nothing), classification macro-F1, root-cause accuracy, alerts per detected incident, and
peak alerts in any 10-minute window (ISA 18.2 calls more than 10 per operator a flood).

## Baselines

`fleet_bench.baselines` holds the comparison monitors. They read the same `telemetry.jsonl`
and write the same alerts, so every monitor is scored the same way.

```bash
python -m fleet_bench.baselines --monitor B2 --param timeout_s=30 \
    --telemetry $RUN/telemetry.jsonl --out $RUN/alerts_B2.jsonl
```

| # | Rule | Output |
|---|---|---|
| B1 | Speed under 0.03 m/s for `timeout_s` (10, 30, 60 s swept) | unclassified, per robot |
| B2 | Never more than 0.3 m from where it was over the last `timeout_s` (swept) | unclassified, per robot |
| B3 | B2 plus what a VDA 5050 state reports: eStop → estop, `errors` → single_fault, no message for 3 s → comms_loss, battery ≤ 15 % → single_fault | classified, per robot |
| B4 | Isolation Forest (scikit-learn) on 8 per-robot window features, fitted on a fault-free run (or the first 110 s), alert after 3 s anomalous | unclassified, per robot |
| B5 | Progress Kalman filter with NIS test, stall gate, uncertainty gate and debounce, after Cline, Macaranas and Farzan 2026 ([arXiv:2603.14622](https://arxiv.org/abs/2603.14622)) | unclassified, per robot |

B5 is adapted: the telemetry has no task progress, so progress is the distance driven along
the robot's own heading (reversing undoes it), normalised by the cruise speed. The paper
gives no numeric gate values; ours are in `B5Config` (α = 0.01, stall rate 0.1 for 3 s,
5 s to fault). B4 needs `pip install -e "fleet_bench[ml]"`.

## Experiment grid

`fleet_bench.grid` plans, runs, scores and summarises the whole grid:

```bash
python -m fleet_bench.grid plan --out grid --robots 10 15 20 --seeds 1-10
python -m fleet_bench.grid run --out grid --jobs 8        # fast offline runner, no ROS needed
python -m fleet_bench.grid run --out grid --jobs 2 --backend ros   # or real ROS 2, real time
python -m fleet_bench.grid score --out grid --jobs 8      # no ROS
python -m fleet_bench.grid summary --out grid             # grid/summary.md and summary.csv
python -m fleet_bench.ablation --out grid --jobs 8        # the detector with one part off at a time
```

**Short runs, one incident each.** For every layout, fleet size, policy and seed there are nine
episodes of 8.5 minutes: one per scenario S2 to S9, and one with no fault. An episode is 3
minutes of healthy traffic, an incident that starts within the next 2 minutes and lasts 30 to
90 s, and what follows it. Each starts from a fresh fleet with its own order stream, start
positions and timing. Earlier 40-minute development runs with many incidents each were no use:
in 5 of 6 the fleet froze after an incident and stayed frozen, so later faults hit robots that
were already stuck. A seed's nine episodes are scored together, so the seed is still the unit
for means and tests.

**When a queue is an incident.** A queue of two or more robots behind one robot is normal
congestion if it clears within 30 s (`labels.JAM_S`), and otherwise a `single_robot_stop` of
the robot at its head. The value comes from healthy traffic, not from any monitor's score: in
72 fault-free runs (factory_loop and narrow_aisle; 10, 15 and 20 robots; both planners) the
longest of 5,310 queues lasted 11 s with 10 robots, 21.5 s with 15 and 29 s with 20. To show how much the choice matters,
score again at other values; the results go to separate files:

```bash
python -m fleet_bench.grid score --out grid --jobs 8 --jam-s 20      # results_q20.csv
python -m fleet_bench.grid summary --out grid --jam-s 20             # summary_q20.md
```

`plan` also adds one fault-free 20-minute run per layout, size and policy, which B4 fits
on. `run` uses the fast offline runner by default (below). With `--backend ros` it executes
each run's `run.sh` instead, which starts the real ROS fleet with `jam_fault_s:=0` and its
web, metrics and alert outputs off, under its own `ROS_DOMAIN_ID`, records, injects, and
stops.

An interrupted run (crash, power cut, Ctrl-C) has no `done` file. `run` starts it again from
nothing, deleting what it left behind, and `score` skips it until it is done. Grids planned
before the `single_robot_stop` class existed carry the old labels: plan them again.

`score` labels each
episode and scores V2, the reference detector, B1 and B2 at every timeout, B3, B4 and B5 into
`results.csv`, and counts detections per scenario in `scenarios.csv`. `summary` reports mean ± 95 % CI over seeds per layout, policy and fleet size,
B1 and B2 at their best timeout per layout, and (with scipy) a paired Wilcoxon test of each
monitor against the reference detector on per-run F1.

## Fast offline runner

`fleet_fastsim` runs the real fleet code (robot nodes with MuJoCo physics, the V2 monitor,
the dispatcher, bench_recorder and bench_injector, all from `ros2_ws/src` and `fleet_core`)
in one process on a simulated clock. Only `rclpy` and the message types are replaced, by
small stand-ins in `fleet_fastsim/fakeros`. It needs `requirements.txt` and PyYAML (`pip install pyyaml`; a ROS install already has it), not ROS.

```bash
python -m fleet_fastsim.run --layout factory_loop --robots 10 --traffic zones \
    --schedule $RUN/schedule.json --out $RUN
```

Per CPU core it runs about 10× faster than real time at 10 robots and about 4× at 20
(robot-to-robot checks grow with fleet size). The full grid (1,620 episodes of 8.5 min plus 18 training
runs, 236 simulated hours) is roughly 40 CPU-hours: about 5 hours on an 8-core machine with
`--jobs 8` (or run it on GitHub: experiments/README.md). On ROS, in real time, it would be 236 hours divided by the parallel jobs.

What differs from ROS: messages arrive at once and are never dropped, and nodes run one at a
time in a fixed order, so a run is deterministic (the same schedule gives the same files).
For the paper, run a few configurations with `--backend ros` as well and show that the
scores agree, so a reviewer can see the shortcut does not change the result.

## Still to build

- A few real-ROS runs to check the fast runner against.
