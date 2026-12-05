---
name: fleet-monitor-setup
description: Set up or repair the ROS 2 Fleet Health Monitor dev environment (Ubuntu 24.04, ROS 2 Jazzy, MuJoCo via pip, project venv) through Step 1 passing. Use when setting up a new machine, recreating the venv, or when pip install / pytest / rclpy / mujoco imports fail in this repo.
---

# Fleet Health Monitor: environment setup

Target: Ubuntu 24.04, ROS 2 Jazzy from apt (/opt/ros/jazzy), system Python 3.12,
MuJoCo from pip. Repo lives at ~/fleet-health-monitor. Check each stage before
doing it; every step below is safe to re-run.

## 1. System packages (check first, then run only if needed)

Check:
```bash
for p in ros-jazzy-ros-base ros-dev-tools ros-jazzy-launch-testing mosquitto-clients docker.io docker-compose-v2 libgl1 libglfw3 python3-venv; do
  printf "%s: " $p; dpkg-query -W -f='${Status}\n' $p 2>/dev/null || echo missing; done
getent group docker   # user should be listed
ls /etc/ros/rosdep/sources.list.d   # 20-default.list means rosdep init done
```
If anything is missing, run `bash install_system.sh` (needs sudo). Afterwards the
user must log out and back in once before `docker` works without sudo; `id -nG`
in an old shell will not show the docker group even when /etc/group does.

## 2. Venv (must see ROS from apt)

```bash
cd ~/fleet-health-monitor
python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE          # keep colcon from crawling the venv
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
pip install -r requirements.txt
```

## 3. Step 1 package

The files must exist BEFORE `pip install -e`. Running it on an empty
`fleet_core/` fails ("does not appear to be a Python project"). Required:
- fleet_core/pyproject.toml
- fleet_core/fleet_core/__init__.py and models.py
- fleet_core/tests/test_models.py

Then:
```bash
pip install -e "fleet_core[test]"
pytest fleet_core -q               # expect: 3 passed
```

## 4. Verify the stack

Run from any directory OTHER than the repo root (see gotchas):
```bash
source /opt/ros/jazzy/setup.bash && source ~/fleet-health-monitor/.venv/bin/activate
cd /tmp && python -c "
import mujoco, numpy, rclpy, fleet_core
print(mujoco.__version__, numpy.__version__, rclpy.__file__, fleet_core.__file__)
rclpy.init(); n = rclpy.create_node('setup_check'); n.destroy_node(); rclpy.shutdown(); print('ok')"
```
Expected: mujoco 4.1.0, numpy 1.26.4 from .venv, rclpy from /opt/ros/jazzy,
fleet_core from fleet_core/fleet_core/__init__.py.

## Gotchas (all hit for real)

- **Never `pip install rclpy`** or any ROS package. They come from apt; a pip copy
  shadows /opt/ros and breaks message types. If rclpy is not importable, you forgot
  `source /opt/ros/jazzy/setup.bash` or created the venv without
  `--system-site-packages`.
- **numpy warnings from ~/.local are harmless.** pip reports that
  opencv-contrib-python and pandas in ~/.local want numpy>=2. The venv pins
  numpy 1.26.4 to match Ubuntu's python3-numpy, which ROS is built against. Do not
  "fix" it by upgrading numpy in the venv.
- **Repo-root import shadowing.** `python -c "import fleet_core"` run from the repo
  root imports the outer `fleet_core/` folder as an empty namespace package
  (`__file__` is None). pytest and other directories are fine. Run ad-hoc checks
  from elsewhere, or use `pytest`.
- **Deactivate Conda first.** If a Conda env (e.g. `(base)`) is active, `python`/`pip`
  may resolve to Conda instead of .venv. Run `conda deactivate` until no env shows,
  then source ROS and the venv; confirm with `which python`.
- **Docker group needs a fresh login shell.** After `usermod -aG docker`, shells
  started before re-login still get "permission denied"; open a new terminal,
  or use `newgrp docker`.
- **Disk is tight (30 GB root, ~1 GB free on 2026-12-04).** The Step 7 Docker image
  (ros:jazzy-ros-base + MuJoCo) takes ~1.8 GB; a test build filled the disk once.
  Check `df -h /` first and keep 4 GB free; `pip cache purge` (~700 MB) and
  `docker image rm <old test images>` are the safe things to reclaim.
- **gh needs the `workflow` scope to push CI files.** A default `gh auth login` push of
  `.github/workflows/ci.yml` is rejected ("without `workflow` scope"). Fix:
  `gh auth refresh -h github.com -s workflow`, then `git push -u origin main`.
- **Build ROS packages with `python -m colcon build`, venv active.** Plain `colcon build`
  writes `#!/usr/bin/python3` into ament_python scripts, which cannot see the venv's
  mujoco (`ModuleNotFoundError: No module named 'mujoco'` from `ros2 run`).
  `python -m colcon` makes the shebang the venv python. A `[build_scripts]` entry in
  setup.cfg does NOT help with `--symlink-install`.
- **`colcon test` says "NO TESTS RAN"** for an ament_python package unless its setup.py
  has `tests_require=["pytest"]`; without it colcon falls back to unittest.
- **Stopping nodes in scripts:** a background `ros2 launch ... &` ignores SIGINT (use
  SIGTERM), and `pgrep -f <pattern>` inside `bash -c '...'` also matches that bash
  itself. List PIDs with `ps` and kill exact PIDs. Use `ROS_DOMAIN_ID` to isolate tests.
- **A running fleet breaks `colcon test`.** The launch test counts robots on the ROS domain; a fleet
  still running on domain 0 (e.g. `robots:=10`) makes it fail with `10 != 3`. Run tests with
  `ROS_DOMAIN_ID=99 python -m colcon test`, or stop the fleet first.
- `pip check` also lists `pynacl requires cffi` from ~/.local; unrelated, ignore.
