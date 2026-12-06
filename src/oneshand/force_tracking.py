"""Dynamic normal-force tracking, independent of the simulator."""
from bisect import bisect_right
from math import isfinite, sqrt
from random import Random

from .core import Status

GROUPS = {
    "R": ("rigid", ("q_rad", "qd_rad_s")),
    "S0": ("soft", ("q_rad", "qd_rad_s")),
    "S1": ("soft", ("q_rad", "qd_rad_s", "z_m")),
}


class ForceTracking:
    def __init__(self, config: dict, fields: tuple[str, ...]):
        self.config = config
        self.fields = fields
        self.times, self.targets = zip(*config["target_knots"])
        if (any(not isfinite(time) for time in self.times) or self.times[0] != 0
                or any(a >= b for a, b in zip(self.times, self.times[1:]))):
            raise ValueError("target knot times must start at zero and increase")
        if any(not isfinite(force) or force < 0 for force in self.targets):
            raise ValueError("target forces must be finite and nonnegative")

    def reset(self, seed, scenario):
        if scenario is not None and set(scenario) != {"gap_m"}:
            raise ValueError("expected a scenario containing only gap_m")
        gap = (scenario["gap_m"] if scenario is not None else
               self.config["gap_m"] + Random(seed).uniform(-1, 1) * self.config["gap_jitter_m"])
        if not isfinite(gap) or not 0 < gap < 0.03:
            raise ValueError("gap_m must be between 0 and 0.03 m")
        self.in_contact = self.in_band = False
        self.band_since = None
        self.held = False
        return {"gap_m": gap}

    def target(self, time_s):
        right = bisect_right(self.times, time_s)
        if right == len(self.times):
            return self.targets[-1]
        left = right - 1
        fraction = (time_s - self.times[left]) / (self.times[right] - self.times[left])
        return self.targets[left] + fraction * (self.targets[right] - self.targets[left])

    def signals(self, time_s):
        return {"target_force_n": self.target(time_s)}

    def observe(self, truth, time_s):
        return {**{key: truth[key] for key in self.fields}, **self.signals(time_s)}

    def inspect(self, truth, time_s):
        force = truth["normal_force_n"]
        contact = force >= self.config["contact_threshold_n"]
        in_band = (contact and time_s >= self.config["evaluation_start_s"]
                   and abs(force - self.target(time_s)) <= self.config["tolerance_n"])
        events = []
        if contact != self.in_contact:
            events.append("contact_established" if contact else "contact_lost")
        if in_band != self.in_band:
            events.append("entered_band" if in_band else "left_band")
            self.band_since = time_s if in_band else None
        held = self.band_since is not None and time_s - self.band_since >= self.config["hold_s"]
        if held and not self.held:
            events.append("hold_achieved")
        self.in_contact, self.in_band, self.held = contact, in_band, held
        if force > self.config["force_limit_n"]:
            return Status(tuple(events + ["force_limit_exceeded"]), terminated=True,
                          reason="force_limit")
        return Status(tuple(events), success=self.held)

    def reward(self, truth, time_s, action, previous):
        error = truth["normal_force_n"] - self.target(time_s)
        effort = action["hinge"]
        return (-error**2 - self.config["reward_effort"] * effort**2
                - self.config["reward_effort_change"] * (effort - previous["hinge"])**2)

    def finish(self):
        return Status(success=self.held, reason="time_limit")


def tracking_samples(rows):
    start = rows[0]["task"]["evaluation_start_s"]
    return [row for row in rows if row["kind"] == "physics" and row["time_s"] >= start]


def tracking_errors(rows):
    return [row["truth"]["normal_force_n"] - row["signals"]["target_force_n"]
            for row in tracking_samples(rows)]


def rmse(rows):
    errors = tracking_errors(rows)
    return sqrt(sum(error**2 for error in errors) / len(errors)) if errors else None


def overshoot(rows):
    errors = tracking_errors(rows)
    return max(0.0, max(errors)) if errors else None


def settling_time(rows):
    config = rows[0]["task"]
    knots = config["target_knots"]
    final_change = max((right[0] for left, right in zip(knots, knots[1:])
                        if left[1] != right[1]), default=0.0)
    suffix_start = None
    for row in tracking_samples(rows):
        if row["time_s"] < final_change:
            continue
        if row["status"]["terminated"] or row["truth"]["normal_force_n"] < config["contact_threshold_n"]:
            suffix_start = None
        elif abs(row["truth"]["normal_force_n"] - knots[-1][1]) > config["tolerance_n"]:
            suffix_start = None
        elif suffix_start is None:
            suffix_start = row["time_s"]
    if suffix_start is not None and rows[-1]["reason"] == "time_limit":
        if rows[-1]["time_s"] - suffix_start >= config["hold_s"]:
            return suffix_start - final_change
    return None


METRICS = {
    "rmse_n": rmse,
    "overshoot_n": overshoot,
    "settling_time_s": settling_time,
    "success": lambda rows: rows[-1]["success"],
}


class ScriptController:
    def __init__(self, arm_m: float, mode: str, update_every: int = 1):
        if update_every < 1:
            raise ValueError("update_every must be positive")
        self.arm_m = arm_m
        self.mode = mode
        self.update_every = update_every

    def reset(self, seed):
        pass

    def act(self, observation, step, time_s):
        if step % self.update_every:
            return None
        if self.mode == "zero":
            return {"hinge": 0.0}
        if self.mode == "sweep":
            effort = 0.3 * min(1.0, max(0.0, time_s - 0.4)) if time_s < 2.6 else -0.08
        else:
            force = observation["target_force_n"]
            # A small approach bias brings the finger into contact at the first ramp.
            effort = self.arm_m * force + (0.018 if 0.4 <= time_s < 1.0 else 0.0)
        return {"hinge": effort - 0.18 * observation["qd_rad_s"]}
