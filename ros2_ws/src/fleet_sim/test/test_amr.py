import os

from fleet_sim.amr import AMRSim

MODEL = os.path.join(os.path.dirname(__file__), "..", "models", "arena.xml")


def test_driving_forward_turns_wheels_and_closes_on_the_wall():
    sim = AMRSim(MODEL)
    start_range = None
    sim.drive(8.0, 8.0)
    sim.step(0.5)
    start_range = sim.range_m()
    sim.step(2.0)
    assert sim.encoder_ticks() > 1000          # wheels turned
    assert sim.position()[0] > 0.5             # robot moved forward
    assert 0 < sim.range_m() < start_range     # wall is getting closer


def test_stopped_robot_keeps_its_ticks():
    sim = AMRSim(MODEL)
    sim.step(1.0)
    before = sim.encoder_ticks()
    sim.step(1.0)
    assert abs(sim.encoder_ticks() - before) < 5


def test_ticks_rise_while_spinning_in_place():
    sim = AMRSim(MODEL)
    sim.drive(-4.0, 4.0)                       # wheels in opposite directions
    sim.step(0.5)
    before = sim.encoder_ticks()
    sim.step(1.0)
    assert sim.encoder_ticks() - before > 300
