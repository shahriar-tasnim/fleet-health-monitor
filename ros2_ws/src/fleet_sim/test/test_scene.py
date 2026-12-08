"""Scenes generated from layouts: they compile in MuJoCo and a robot can drive in them."""
from pathlib import Path

import mujoco
import pytest
from fleet_sim import factory_map as fm
from fleet_sim.amr import AMRSim
from fleet_sim.scene import build_scene, write_scene

MODELS = Path(__file__).resolve().parents[1] / "models"


@pytest.mark.parametrize("name", fm.available())
def test_every_layout_has_a_scene_that_compiles(name, tmp_path):
    world, robot = write_scene(name, MODELS, tmp_path)
    assert Path(world).is_file() and Path(robot).is_file()
    model = mujoco.MjModel.from_xml_path(robot)
    assert model.ngeom > 50
    assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "overview") >= 0   # the viewer's


def test_factory_loop_keeps_its_hand_made_scene(tmp_path):
    world, robot = write_scene("factory_loop", MODELS, tmp_path)
    assert Path(world) == MODELS / "factory.xml"
    assert Path(robot) == MODELS / "factory_robot.xml"
    assert not list(tmp_path.iterdir())                  # nothing generated


def geom_names(xml_path):
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    return [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or "" for i in range(model.ngeom)]


@pytest.mark.parametrize("name", ["narrow_aisle", "cross_dock"])
def test_generated_scene_draws_the_layout(name, tmp_path):
    spec = fm.load(name)
    world, _ = write_scene(name, MODELS, tmp_path)
    names = geom_names(world)
    for pad in spec["pads"]:
        assert any(n.startswith(f"pad_{pad.replace('-', '_')}") for n in names), pad
    for station in spec["stations"]:
        assert any(n.startswith(f"station_{station.replace('-', '_')}") for n in names), station
    assert sum(n.startswith("aisle") for n in names) >= len(spec["aisles"])
    assert "Do not edit" in build_scene(spec)


def test_narrow_aisle_has_its_racks(tmp_path):
    world, _ = write_scene("narrow_aisle", MODELS, tmp_path)
    racks = {n.split("_")[0] for n in geom_names(world) if n.startswith("rack")}
    assert racks == {f"rack{k}" for k in range(5)}


@pytest.mark.parametrize("name", ["narrow_aisle", "cross_dock"])
def test_a_robot_drives_in_the_generated_scene(name, tmp_path):
    fm.use(name)
    try:
        _, robot = write_scene(name, MODELS, tmp_path)
        sim = AMRSim(robot)
        x, y, yaw, _ = fm.lane_start(0.1)
        sim.set_pose(x, y, yaw)
        sim.drive(4.0, 4.0)
        sim.step(1.0)
        (x2, y2, _), _ = sim.pose()
        assert (x2 - x) ** 2 + (y2 - y) ** 2 > 0.2 ** 2
    finally:
        fm.use(fm.DEFAULT)
