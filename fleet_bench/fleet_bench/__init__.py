"""Benchmark harness for fleet monitors. No ROS imports, ever.

    vda        what an outside monitor may see: VDA 5050-shaped state records
    scenarios  the incident catalogue (S1-S9) and random injection schedules
    labels     ground truth from privileged simulator data the monitor never reads
    player     play a schedule against a running fleet (the ROS wrapper is bench_injector)
    score      match a monitor's alerts to the labelled incidents and compute the metrics
"""
