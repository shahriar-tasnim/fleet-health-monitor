class QoSProfile:
    def __init__(self, **_kwargs):
        pass


class _Enum:
    def __getattr__(self, name):
        return name


ReliabilityPolicy = DurabilityPolicy = HistoryPolicy = _Enum()
