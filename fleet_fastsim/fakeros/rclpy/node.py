"""Stand-in for rclpy.node.Node, on the simulated clock of fleet_fastsim's rclpy."""
import heapq
from typing import ClassVar

from rclpy import BUS


class _Time:
    def __init__(self, ns):
        self.nanoseconds = ns

    def to_msg(self):
        from builtin_interfaces.msg import Time
        return Time(int(self.nanoseconds // 1_000_000_000), int(self.nanoseconds % 1_000_000_000))


class _Clock:
    def now(self):
        return _Time(round(BUS.t * 1e9))


class _Param:
    def __init__(self, value):
        self.value = value


class _Publisher:
    def __init__(self, topic):
        self.topic = topic

    def publish(self, msg):
        BUS.queue.append((self.topic, msg))


class _Timer:
    def __init__(self, period, cb):
        self.period, self.cb, self.cancelled = period, cb, False

    def cancel(self):
        self.cancelled = True


class _Logger:
    def __init__(self, name):
        self.name, self.lines = name, []

    def _log(self, level, text):
        self.lines.append((BUS.t, level, text))
        if BUS.log:
            BUS.log(self.name, BUS.t, level, text)

    def info(self, text):
        self._log("I", text)

    def warning(self, text):
        self._log("W", text)

    warn = warning

    def error(self, text):
        self._log("E", text)

    def debug(self, text):
        pass


class _Client:
    def __init__(self, name):
        self.name = name

    def wait_for_service(self, timeout_sec=None):
        return self.name in BUS.services

    def service_is_ready(self):
        return self.name in BUS.services

    def call_async(self, request):
        typ, cb = BUS.services[self.name]
        return _Future(cb(request, typ.Response()))


class _Future:
    def __init__(self, result):
        self._result = result

    def done(self):
        return True

    def result(self):
        return self._result

    def add_done_callback(self, cb):
        cb(self)

    def __getattr__(self, name):            # code that treats the call as returning the
        return getattr(self._result, name)  # response directly still works


class Node:
    """Parameters come from Node.NEXT_PARAMS, set by the runner before each node is made."""

    NEXT_PARAMS: ClassVar[dict] = {}

    def __init__(self, name, **_kwargs):
        self._name = name
        self._params = dict(Node.NEXT_PARAMS)
        self._logger = _Logger(name)
        BUS.nodes.append(self)

    def get_name(self):
        return self._name

    def declare_parameter(self, name, default=None):
        return _Param(self._params.get(name, default))

    def get_clock(self):
        return _Clock()

    def get_logger(self):
        return self._logger

    def create_publisher(self, _typ, topic, _qos=None):
        return _Publisher(topic)

    def create_subscription(self, _typ, topic, cb, _qos=None):
        BUS.subs.setdefault(topic, []).append(cb)

    def create_timer(self, period, cb):
        timer = _Timer(period, cb)
        heapq.heappush(BUS.timers, (BUS.t + period, next(BUS.seq), timer))
        return timer

    def create_service(self, typ, name, cb):
        BUS.services[name] = (typ, cb)

    def create_client(self, _typ, name):
        return _Client(name)

    def destroy_node(self):
        pass
