"""Step 9 check: load the AMR, drive it forward, print what its sensors read.

    ros2 run fleet_sim check_model            # headless, prints readings
    ros2 run fleet_sim check_model --viewer   # also opens the MuJoCo viewer
"""
import argparse
import os
import time

from ament_index_python.packages import get_package_share_directory

from fleet_sim.amr import AMRSim


def default_model() -> str:
    return os.path.join(get_package_share_directory("fleet_sim"), "models", "arena.xml")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default=None)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--seconds", type=float, default=4.0)
    args = parser.parse_args()

    sim = AMRSim(args.model or default_model())
    sim.drive(8.0, 8.0)                        # both wheels forward at 8 rad/s

    viewer = None
    if args.viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(sim.model, sim.data)

    print("  time   x(m)   ticks   range(m)")
    while sim.time < args.seconds:
        sim.step(0.5)
        x, _ = sim.position()
        print(f"{sim.time:6.2f} {x:6.2f} {sim.encoder_ticks():7d} {sim.range_m():9.3f}")
        if viewer is not None:
            viewer.sync()
            time.sleep(0.5)                    # roughly real time, so you can watch it

    if viewer is not None:
        input("Press Enter to close the viewer...")
        viewer.close()


if __name__ == "__main__":
    main()
