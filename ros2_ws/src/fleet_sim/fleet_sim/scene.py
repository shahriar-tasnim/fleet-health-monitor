"""Build a MuJoCo scene from a warehouse layout file. No ROS.

    python -m fleet_sim.scene narrow_aisle /tmp/scenes     # writes the scene, prints its path

A layout with `scene:` (factory_loop) keeps its hand-made scene from models/. Any other
layout gets a generated hall: floor, walls, the painted loop (yellow), two-way aisles
(a lane line each side), the charging dock (dashed), white station bars, blue pads, and the
scenery listed in the layout (racks with cartons, benches and pallets, dock doors).

Each robot simulates in "<layout>_robot.xml": the hall plus one AMR (models/fleet_amr.xml).
"""
import itertools
import math
import random
import shutil
import sys
from pathlib import Path

from fleet_sim import factory_map as fm

MATERIALS = """
    <texture name="concrete" type="2d" builtin="flat" rgb1="0.62 0.63 0.62" rgb2="0.55 0.56 0.55" mark="random" random="0.08" markrgb="0.5 0.5 0.5" width="512" height="512"/>
    <material name="floor" texture="concrete" texrepeat="8 6" reflectance="0.05"/>
    <material name="wall" rgba="0.78 0.80 0.82 1"/>
    <material name="paint" rgba="0.98 0.80 0.05 1"/>
    <material name="paint_white" rgba="0.95 0.95 0.95 1"/>
    <material name="paint_aisle" rgba="0.20 0.55 0.95 1"/>
    <material name="rack_blue" rgba="0.10 0.25 0.60 1"/>
    <material name="rack_orange" rgba="0.95 0.45 0.05 1"/>
    <material name="carton" rgba="0.72 0.55 0.33 1"/>
    <material name="steel" rgba="0.55 0.57 0.60 1" specular="0.6"/>
    <material name="bench" rgba="0.80 0.78 0.72 1"/>
    <material name="wood" rgba="0.60 0.45 0.28 1"/>
    <material name="door" rgba="0.30 0.33 0.36 1"/>
    <material name="door_post" rgba="0.98 0.82 0.05 1"/>
    <material name="dock_pad" rgba="0.10 0.55 0.95 1" emission="0.2"/>
"""
FLAT = 'contype="0" conaffinity="0"'      # paint and trim: seen, never touched


class Scene:
    def __init__(self):
        self.lines = []
        self.count = itertools.count()

    def box(self, name, x, y, z, sx, sy, sz, material, yaw=0.0, solid=True):
        quat = f' quat="{math.cos(yaw / 2):.4f} 0 0 {math.sin(yaw / 2):.4f}"' if yaw else ""
        self.lines.append(
            f'    <geom name="{name}_{next(self.count)}" type="box" pos="{x:.3f} {y:.3f} {z:.3f}" '
            f'size="{sx:.3f} {sy:.3f} {sz:.3f}"{quat} material="{material}"'
            f'{"" if solid else " " + FLAT}/>')

    def strip(self, name, a, b, width, material, offset=0.0, dash=None):
        """A painted line from a to b, shifted `offset` to the right; dashed if dash=(on, off)."""
        (ax, ay), (bx, by) = a, b
        length = math.dist(a, b)
        dx, dy = (bx - ax) / length, (by - ay) / length
        ax, ay = ax + offset * dy, ay - offset * dx
        yaw = math.atan2(dy, dx)
        pieces = [(0.0, length)]
        if dash:
            on, off = dash
            pieces = [(s, min(s + on, length)) for s in _frange(0.0, length, on + off)
                      if length - s > 0.02]
        for s0, s1 in pieces:
            mid = (s0 + s1) / 2
            self.box(name, ax + dx * mid, ay + dy * mid, 0.001, (s1 - s0) / 2, width / 2, 0.001,
                     material, yaw, solid=False)


def _frange(start, stop, step):
    v = start
    while v < stop:
        yield v
        v += step


def build_scene(spec):
    """The MuJoCo world XML for a layout spec (from factory_map.load)."""
    pts = {k: (float(v[0]), float(v[1])) for k, v in spec["nodes"].items()}
    x0, x1, y0, y1 = spec["hall"]
    cx, cy, hx, hy = (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2
    s = Scene()
    # Walls.
    s.box("wall", cx, y1 + 0.1, 0.6, hx + 0.2, 0.1, 0.6, "wall")
    s.box("wall", cx, y0 - 0.1, 0.6, hx + 0.2, 0.1, 0.6, "wall")
    s.box("wall", x1 + 0.1, cy, 0.6, 0.1, hy, 0.6, "wall")
    s.box("wall", x0 - 0.1, cy, 0.6, 0.1, hy, 0.6, "wall")
    # The one-way loop (yellow), the aisles (a blue line down each side: keep left) and the
    # charging dock (dashed yellow).
    loop = spec["loop"]
    for a, b in zip(loop, loop[1:] + loop[:1], strict=True):
        s.strip("lane", pts[a], pts[b], 0.08, "paint")
    for aisle in spec.get("aisles") or []:
        for a, b in itertools.pairwise(aisle):
            for side in (-fm.KEEP_LEFT_M, fm.KEEP_LEFT_M):
                s.strip("aisle", pts[a], pts[b], 0.05, "paint_aisle", offset=side)
            s.strip("aisle_mid", pts[a], pts[b], 0.03, "paint_white", dash=(0.25, 0.25))
    for a, b in itertools.pairwise(spec["dock"]):
        s.strip("dock", pts[a], pts[b], 0.06, "paint", dash=(0.3, 0.2))
    # Stations: a white bar across the way robots arrive; pads: blue squares.
    for name in spec["stations"]:
        x, y = pts[name]
        s.box(f"station_{_safe(name)}", x, y, 0.002, 0.04, 0.32, 0.001, "paint_white",
              yaw=_heading(spec, pts, name), solid=False)
    for name in spec["pads"]:
        x, y = pts[name]
        s.box(f"pad_{_safe(name)}", x, y, 0.003, 0.28, 0.28, 0.002, "dock_pad", solid=False)
    scenery = spec.get("scenery") or {}
    rng = random.Random(spec["name"])
    for k, rack in enumerate(scenery.get("racks") or []):
        _rack(s, f"rack{k}", *rack, rng)
    for k, (bx0, bx1, by0, by1, height, material) in enumerate(scenery.get("blocks") or []):
        _block(s, f"block{k}", bx0, bx1, by0, by1, height, material, rng)
    for k, (x, wall) in enumerate(scenery.get("doors") or []):
        y = y1 if wall == "n" else y0
        inward = -1 if wall == "n" else 1
        s.box(f"door{k}", x, y + 0.01 * inward, 0.58, 1.2, 0.02, 0.58, "door", solid=False)
        for side in (-1.28, 1.28):
            s.box(f"door{k}_post", x + side, y + 0.05 * inward, 0.6, 0.08, 0.05, 0.6, "door_post",
                  solid=False)
        s.box(f"door{k}_leveler", x, y + 0.35 * inward, 0.01, 1.1, 0.35, 0.01, "steel", solid=False)
    cam_d = max(hx, hy) * 1.5
    return f"""<mujoco model="{spec['name']}">
  <!-- {spec['title']}: generated by fleet_sim/scene.py from layouts/{spec['name']}.yaml.
       Do not edit: change the layout file instead. -->
  <compiler angle="radian"/>
  <option timestep="0.002" integrator="implicitfast"/>
  <visual>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.4 0.4 0.4"/>
    <quality shadowsize="4096"/>
    <global offwidth="1600" offheight="900"/>
  </visual>
  <asset>{MATERIALS}  </asset>
  <worldbody>
    <light name="sun" directional="true" pos="0 0 10" dir="-0.3 0.4 -1" diffuse="0.6 0.6 0.6" castshadow="true"/>
    <light name="bay1" pos="{cx - hx / 2:.2f} {cy:.2f} 6" dir="0 0 -1" diffuse="0.25 0.25 0.25" castshadow="false"/>
    <light name="bay2" pos="{cx + hx / 2:.2f} {cy:.2f} 6" dir="0 0 -1" diffuse="0.25 0.25 0.25" castshadow="false"/>
    <geom name="floor" type="plane" size="{hx:.2f} {hy:.2f} 0.1" pos="{cx:.2f} {cy:.2f} 0" material="floor"/>
    <camera name="overview" pos="{cx:.2f} {cy - cam_d:.2f} {cam_d:.2f}" xyaxes="1 0 0 0 0.72 0.69"/>
    <camera name="top" pos="{cx:.2f} {cy:.2f} {cam_d * 1.1:.2f}" xyaxes="1 0 0 0 1 0"/>
{chr(10).join(s.lines)}
  </worldbody>
</mujoco>
"""


def _safe(name):
    return "".join(c if c.isalnum() else "_" for c in name)


def _heading(spec, pts, name):
    """Direction robots travel through a station (for the bar across it): its graph neighbour."""
    seq = spec["loop"] + [spec["loop"][0]]
    for aisle in spec.get("aisles") or []:
        if name in aisle:
            seq = aisle
    i = seq.index(name)
    a, b = (seq[i - 1], name) if i > 0 else (name, seq[i + 1])
    (ax, ay), (bx, by) = pts[a], pts[b]
    return math.atan2(by - ay, bx - ax)


def _rack(s, name, rx0, rx1, ry0, ry1, rng):
    """Pallet racking: blue uprights, orange beams on three levels, cartons on the shelves."""
    along_x = (rx1 - rx0) >= (ry1 - ry0)
    length = (rx1 - rx0) if along_x else (ry1 - ry0)
    bays = max(1, round(length / 1.1))
    for b in range(bays):
        if along_x:
            bx0, bx1, by0, by1 = rx0 + b * length / bays, rx0 + (b + 1) * length / bays, ry0, ry1
        else:
            bx0, bx1, by0, by1 = rx0, rx1, ry0 + b * length / bays, ry0 + (b + 1) * length / bays
        mx, my = (bx0 + bx1) / 2, (by0 + by1) / 2
        for ux, uy in itertools.product((bx0 + 0.03, bx1 - 0.03), (by0 + 0.03, by1 - 0.03)):
            s.box(f"{name}_up", ux, uy, 1.0, 0.025, 0.025, 1.0, "rack_blue")
        for level, z in enumerate((0.12, 0.8, 1.45)):
            s.box(f"{name}_beam", mx, my, z, (bx1 - bx0) / 2 - 0.02, (by1 - by0) / 2 - 0.02, 0.02,
                  "rack_orange")
            for c in range(rng.randint(1, 3)):
                h = rng.uniform(0.12, 0.2)
                if along_x:
                    x, y = bx0 + (c + 0.5) * (bx1 - bx0) / 3, my + rng.uniform(-0.05, 0.05)
                    sx, sy = min(0.18, (bx1 - bx0) / 7), (by1 - by0) / 2 - 0.08
                else:
                    x, y = mx + rng.uniform(-0.05, 0.05), by0 + (c + 0.5) * (by1 - by0) / 3
                    sx, sy = (bx1 - bx0) / 2 - 0.08, min(0.18, (by1 - by0) / 7)
                s.box(f"{name}_box{level}", x, y, z + 0.02 + h, sx, sy, h, "carton", solid=False)


def _block(s, name, bx0, bx1, by0, by1, height, material, rng):
    """A bench or table (top on legs) or, for wood, a stacked pallet."""
    mx, my, sx, sy = (bx0 + bx1) / 2, (by0 + by1) / 2, (bx1 - bx0) / 2, (by1 - by0) / 2
    if material == "wood":
        s.box(f"{name}_pallet", mx, my, 0.07, sx, sy, 0.07, "wood")
        s.box(f"{name}_load", mx, my, 0.14 + (height - 0.14) / 2, sx - 0.05, sy - 0.05,
              (height - 0.14) / 2, "carton")
        return
    s.box(f"{name}_top", mx, my, height, sx, sy, 0.03, material)
    for lx, ly in itertools.product((bx0 + 0.05, bx1 - 0.05), (by0 + 0.05, by1 - 0.05)):
        s.box(f"{name}_leg", lx, ly, height / 2, 0.03, 0.03, height / 2, "steel")
    # A solid skirt so the rangefinder and bumpers see the bench, not just its legs.
    s.box(f"{name}_skirt", mx, my, 0.25, sx - 0.05, sy - 0.05, 0.25, "steel")
    for k in range(rng.randint(1, 3)):
        s.box(f"{name}_box", bx0 + (k + 0.6) * (bx1 - bx0) / 4, my + rng.uniform(-0.1, 0.1),
              height + 0.13, 0.15, 0.12, 0.1, "carton", solid=False)


def robot_wrapper(world_file):
    return f"""<mujoco model="robot_in_{Path(world_file).stem}">
  <!-- One robot's own world: the hall plus one AMR. Generated by fleet_sim/scene.py. -->
  <include file="{world_file}"/>
  <include file="fleet_amr.xml"/>
</mujoco>
"""


def write_scene(name, models_dir, out_dir):
    """Write the scene for layout `name`. Returns (world_xml, robot_xml) paths.

    A layout with a hand-made scene uses it from models_dir (and its "<scene>_robot.xml").
    """
    spec = fm.load(name)
    models_dir, out_dir = Path(models_dir), Path(out_dir)
    if spec.get("scene"):
        world = models_dir / spec["scene"]
        return str(world), str(models_dir / f"{world.stem}_robot.xml")
    out_dir.mkdir(parents=True, exist_ok=True)
    world = out_dir / f"{name}.xml"
    robot = out_dir / f"{name}_robot.xml"
    world.write_text(build_scene(spec))
    shutil.copyfile(models_dir / "fleet_amr.xml", out_dir / "fleet_amr.xml")
    robot.write_text(robot_wrapper(world.name))
    return str(world), str(robot)


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else fm.DEFAULT
    out = sys.argv[2] if len(sys.argv) > 2 else str(Path.home() / ".cache" / "fleet_sim" / "scenes")
    models = Path(__file__).resolve().parents[1] / "models"
    print(write_scene(name, models, out)[0])


if __name__ == "__main__":
    main()
