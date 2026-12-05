"""Thin wrapper around the MuJoCo AMR model. No ROS imports: easy to test alone."""
import math

import mujoco

TICKS_PER_REV = 1024          # a typical wheel encoder resolution
PEER_PARK = (50.0, 50.0)      # where unseen peers wait, far outside any world
PEER_Z = 0.1                  # centre height of a peer's collision cylinder


class AMRSim:
    def __init__(self, model_path: str, peers: int = 0):
        """peers: how many other robots to add as solid stand-ins.

        Each robot simulates alone, so the others are mocap bodies that we move to their
        published poses. Our rangefinder sees them, and we bump into them if we get that far.
        """
        if peers:
            spec = mujoco.MjSpec.from_file(model_path)
            for k in range(peers):
                body = spec.worldbody.add_body(
                    name=f"peer{k}", mocap=True, pos=[PEER_PARK[0] + k, PEER_PARK[1], PEER_Z])
                body.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.23, 0.07, 0],
                              rgba=[0.55, 0.57, 0.62, 1])
            self.model = spec.compile()
        else:
            self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self._peer_mocap = [int(self.model.body(f"peer{k}").mocapid[0]) for k in range(peers)]
        self._left = self.model.actuator("left_wheel_vel").id
        self._right = self.model.actuator("right_wheel_vel").id
        self._last_wheels = self._wheel_angles()
        self._travel_rad = 0.0    # odometer: total wheel rotation, either direction

    def set_pose(self, x: float, y: float, yaw: float) -> None:
        """Place the robot (call before driving). yaw in radians, 0 = facing +x."""
        adr = self.model.jnt_qposadr[self.model.joint("root").id]
        self.data.qpos[adr:adr + 3] = [x, y, 0.055]
        self.data.qpos[adr + 3:adr + 7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        mujoco.mj_forward(self.model, self.data)
        self._last_wheels = self._wheel_angles()

    def set_peer(self, k: int, x: float, y: float, yaw: float) -> None:
        """Move stand-in k to another robot's latest pose."""
        m = self._peer_mocap[k]
        self.data.mocap_pos[m] = [x, y, PEER_Z]
        self.data.mocap_quat[m] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]

    def pose(self):
        """(x, y, z) position and (w, x, y, z) orientation quaternion of the chassis."""
        return (tuple(float(v) for v in self.data.body("base").xpos),
                tuple(float(v) for v in self.data.body("base").xquat))

    @property
    def time(self) -> float:
        return float(self.data.time)

    def drive(self, left_rad_s: float, right_rad_s: float) -> None:
        """Set wheel speed targets in rad/s (the velocity actuators track them)."""
        self.data.ctrl[self._left] = left_rad_s
        self.data.ctrl[self._right] = right_rad_s

    def step(self, seconds: float) -> None:
        """Advance physics by `seconds` (in 2 ms MuJoCo steps)."""
        n = max(1, round(seconds / self.model.opt.timestep))
        mujoco.mj_step(self.model, self.data, nstep=n)
        left, right = self._wheel_angles()
        self._travel_rad += (abs(left - self._last_wheels[0]) + abs(right - self._last_wheels[1])) / 2
        self._last_wheels = (left, right)

    def _wheel_angles(self):
        return (float(self.data.sensor("left_encoder").data[0]),
                float(self.data.sensor("right_encoder").data[0]))

    def encoder_ticks(self) -> int:
        """Odometer in ticks: total wheel travel, so it rises even when spinning in place.

        (An average of the two wheels would stand still during a spin and look like a stall.)
        """
        return int(self._travel_rad * TICKS_PER_REV / (2 * math.pi))

    def range_m(self) -> float:
        """Front rangefinder distance in metres (-1 means nothing in range)."""
        return float(self.data.sensor("front_range").data[0])

    def position(self):
        x, y = self.data.body("base").xpos[:2]
        return float(x), float(y)
