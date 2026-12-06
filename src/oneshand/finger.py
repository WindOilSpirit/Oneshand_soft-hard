"""Single-joint mechanism configuration and local analytic smoke backend."""
from dataclasses import dataclass
from math import cos, sin
from pathlib import Path

from .core import Channel

DATA = Path(__file__).with_name("data")


@dataclass(frozen=True)
class Finger:
    arm_m: float
    radius_m: float
    torque_limit_nm: float
    q_limit_rad: float
    slide_limit_m: float
    slide_stiffness_n_m: float
    slide_damping_ns_m: float
    pad_mass_kg: float
    analytic_inertia_kg_m2: float
    analytic_joint_damping_nms: float
    analytic_contact_stiffness_n_m: float
    analytic_contact_damping_ns_m: float
    robot_prim: str
    pad_prim: str
    plate_prim: str
    active_joint: str
    passive_joint: str
    rigid_asset: str
    soft_asset: str

    @property
    def channels(self):
        return {"hinge": Channel(-self.torque_limit_nm, self.torque_limit_nm, 0.0,
                                 "N*m", "effort")}

    def asset(self, variant):
        return DATA / (self.soft_asset if variant == "soft" else self.rigid_asset)


class AnalyticFinger:
    """A lumped planar model for testing the loop before running PhysX."""
    def __init__(self, finger: Finger, variant: str, physics_hz: int):
        self.finger = finger
        self.soft = variant == "soft"
        self.physics_hz = physics_hz
        self.channels = finger.channels

    def reset(self, scenario):
        self.gap = scenario["gap_m"]
        self.q = self.qd = self.z = self.zd = 0.0
        return self._read()

    def _contact(self):
        f = self.finger
        penetration = f.arm_m * sin(self.q) - self.z * cos(self.q) - self.gap
        if penetration <= 0:
            return 0.0
        speed = ((f.arm_m * cos(self.q) + self.z * sin(self.q)) * self.qd
                 - self.zd * cos(self.q))
        return max(0.0, f.analytic_contact_stiffness_n_m * penetration
                   + f.analytic_contact_damping_ns_m * speed)

    def _read(self):
        return {"q_rad": self.q, "qd_rad_s": self.qd, "z_m": self.z,
                "zd_m_s": self.zd, "normal_force_n": self._contact(), "gap_m": self.gap}

    def tick(self, action):
        f = self.finger
        dt = 1 / self.physics_hz
        force = self._contact()
        lever = f.arm_m * cos(self.q) + self.z * sin(self.q)
        self.qd += dt * (action["hinge"] - lever * force
                         - f.analytic_joint_damping_nms * self.qd) / f.analytic_inertia_kg_m2
        self.q, self.qd = limit(self.q + dt * self.qd, self.qd, -f.q_limit_rad, f.q_limit_rad)
        if self.soft:
            self.zd += dt * (force * cos(self.q) - f.slide_stiffness_n_m * self.z
                             - f.slide_damping_ns_m * self.zd) / f.pad_mass_kg
            self.z, self.zd = limit(self.z + dt * self.zd, self.zd, 0.0, f.slide_limit_m)
        return self._read()

    def close(self):
        pass


def limit(position, velocity, low, high):
    if position < low:
        return low, max(0.0, velocity)
    if position > high:
        return high, min(0.0, velocity)
    return position, velocity
