"""Stand-in for rclpy: one simulated clock, timers in time order, topics delivered in order.

A message published during a callback is delivered once that callback returns, before the
next timer fires, so there is no transport delay and nothing is dropped.
"""
import heapq
import itertools


class _Bus:
    def __init__(self):
        self.t = 0.0
        self.timers = []            # heap of (next fire time, seq, timer)
        self.seq = itertools.count()
        self.subs = {}              # topic -> [callback]
        self.queue = []             # (topic, msg) published, not yet delivered
        self.services = {}          # name -> (type, callback)
        self.nodes = []
        self.log = None             # optional f(node, t, level, text)
        self.exited = []            # (t, timer) of callbacks that raised SystemExit


BUS = _Bus()


def init(*_args, **_kwargs):
    pass


def ok():
    return True


def try_shutdown():
    pass


def shutdown():
    pass


def deliver():
    """Deliver everything published so far (and whatever that publishes in turn)."""
    while BUS.queue:
        batch, BUS.queue = BUS.queue, []
        for topic, msg in batch:
            for cb in list(BUS.subs.get(topic, [])):
                cb(msg)


def run_until(t_end):
    """Fire every timer due up to t_end (simulated seconds), in time order."""
    while BUS.timers and BUS.timers[0][0] <= t_end + 1e-9:
        t, _, timer = heapq.heappop(BUS.timers)
        BUS.t = t
        try:
            timer.cb()
        except SystemExit:                  # the node quit (bench_injector when it is done):
            timer.cancelled = True          # its timer stops, everything else runs on
            BUS.exited.append((t, timer))
        deliver()
        if not timer.cancelled:
            heapq.heappush(BUS.timers, (t + timer.period, next(BUS.seq), timer))
    BUS.t = t_end
