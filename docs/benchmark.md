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
record per heartbeat (pose, velocity, driving, battery, errors, safetyState). It must never
read `privileged.jsonl`, which carries each robot's own `blocked_by` (from the merge locks
and queue logic). The labeller uses that to build ground truth. The existing V2 jam detector
reads `blocked_by` directly, so as it stands it is the **Oracle** baseline, not a
telemetry-only one.

## Scenarios

| ID | Scenario | Label | Injected with | Status |
|---|---|---|---|---|
| S1 | Transient merge congestion | congestion (benign) | order rate | found by the labeller, not injected |
| S2 | Deadlock at a merge | deadlock | needs a lock-disable switch | not yet |
| S3 | Livelock | livelock | needs a symmetric-yield mode | not yet |
| S4 | Breakdown in an aisle | single_fault | `MOTOR_STALL` | ready |
| S5 | Single-robot E-stop | estop | `ESTOP` | ready |
| S6 | Zone E-stop | estop | `ESTOP` on every robot near one point | ready |
| S7 | External obstruction | obstruction | `OBSTACLE` | ready |
| S8 | Telemetry dropout | comms_loss | `TELEMETRY_DROPOUT` (new) | ready |
| S9 | Battery drop | single_fault | `LOW_BATTERY` | ready |

`TELEMETRY_DROPOUT` stops heartbeats and job status while the robot keeps driving and
still shares its pose and zone claims with the other robots, so traffic stays safe and only
the monitor loses sight of it.

## One run

```bash
source /opt/ros/jazzy/setup.bash && source .venv/bin/activate && source ros2_ws/install/setup.bash
RUN=bench_runs/factory_loop_r10_s1

python -m fleet_bench.scenarios --robots 10 --minutes 120 --seed 1 --out $RUN/schedule.json
ros2 run fleet_sim fleet_layout robots:=10 layout:=factory_loop &             # the fleet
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

## Metrics

`fleet_bench.score` reports event recall over non-benign incidents, alert precision, F1,
detection latency (median and p90), false alarms per robot-hour (alerts on congestion or on
nothing), classification macro-F1, root-cause accuracy, alerts per detected incident, and
peak alerts in any 10-minute window (ISA 18.2 calls more than 10 per operator a flood).

## Still to build

- S2 and S3: a switch in `reservation.py` to disable a merge lock or force a circular wait,
  and a symmetric-yield mode for livelock.
- A second traffic policy, for the planner-agnostic claim.
- The telemetry-only reference detector and baselines B1 to B5, each reading
  `telemetry.jsonl` and writing `alerts.jsonl`.
- A batch runner for the full grid (layouts × fleet sizes × policies × seeds).
