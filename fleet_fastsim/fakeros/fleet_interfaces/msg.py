"""fleet_interfaces.msg, made from ros2_ws/src/fleet_interfaces/msg/*.msg."""
import os

from msggen import fields, iface_dir, make_class

for _f in sorted(os.listdir(iface_dir("msg"))):
    if _f.endswith(".msg"):
        globals()[_f[:-4]] = make_class(_f[:-4], fields(os.path.join(iface_dir("msg"), _f)))
