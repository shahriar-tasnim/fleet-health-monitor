"""fleet_interfaces.srv, made from ros2_ws/src/fleet_interfaces/srv/*.srv."""
import os

from msggen import fields, iface_dir, make_class

for _f in sorted(os.listdir(iface_dir("srv"))):
    if _f.endswith(".srv"):
        _n, _spec = _f[:-4], fields(os.path.join(iface_dir("srv"), _f))
        _i = _spec.index(None)
        globals()[_n] = type(_n, (), {"Request": make_class(_n + "_Request", _spec[:_i]),
                                      "Response": make_class(_n + "_Response", _spec[_i + 1:])})
