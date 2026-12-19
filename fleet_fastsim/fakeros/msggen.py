"""Message classes made from the .msg and .srv files of fleet_interfaces."""
import os

_DEFAULTS = {"string": "", "bool": False}


def fields(path):
    """[(type, name)] per line; None marks the --- between a request and a response."""
    out = []
    with open(path, encoding="utf-8") as f:
        for raw in f:
            line = raw.split("#")[0].strip()
            if line.startswith("---"):
                out.append(None)
            elif line:
                typ, name = line.split()[:2]
                out.append((typ, name))
    return out


def _default(typ):
    if typ.endswith("]"):
        return list
    if typ in _DEFAULTS:
        return lambda: _DEFAULTS[typ]
    if typ.startswith("float"):
        return lambda: 0.0
    if typ.startswith(("int", "uint", "byte")):
        return lambda: 0
    if typ == "builtin_interfaces/Time":
        def time():
            from builtin_interfaces.msg import Time
            return Time()
        return time
    return lambda: None


def make_class(name, spec):
    defaults = [(n, _default(t)) for t, n in spec]

    def __init__(self, **kwargs):
        for n, d in defaults:
            setattr(self, n, kwargs.get(n, d()))

    return type(name, (), {"__init__": __init__})


def iface_dir(kind):
    return os.path.join(os.environ["FLEET_IFACE"], kind)
