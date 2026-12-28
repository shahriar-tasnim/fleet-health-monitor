# Running the experiment on GitHub

`.github/workflows/experiment.yml` runs the benchmark grid (docs/benchmark.md) on GitHub's
runners. It starts when `run.json` changes on the `paper-fixes` branch. One job runs one layout,
fleet size, planner and entry of `seeds`; the last job joins the tables.

- `tune`: factory_loop and narrow_aisle, seeds 101-105. For setting thresholds only.
- `paper`: all three layouts, seeds 1-10, run once after the thresholds are frozen.

Each run leaves two kinds of artifacts, kept for 90 days: `<name>-tables` (results, detections
per scenario and summaries at queue cutoffs of 20, 30 and 60 s) and `<name>-raw-*` (telemetry,
ground truth and every monitor's alerts, so runs can be scored again without simulating).
