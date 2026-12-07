import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from oneshand.core import Channel, Environment, Status, run_episode
from oneshand.finger import DATA, AnalyticFinger, Finger
from oneshand.force_tracking import ForceTracking, GROUPS, METRICS, ScriptController
from oneshand.recording import EpisodeLog, evaluate, read_episode


class ExperimentTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((DATA / "force_tracking.json").read_text())
        self.finger = Finger(**json.loads((DATA / "finger.json").read_text()))

    def episode(self, group, mode="reference"):
        variant, fields = GROUPS[group]
        simulator = AnalyticFinger(self.finger, variant, self.config["physics_hz"])
        task = ForceTracking(self.config, fields)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "episode.jsonl"
            with EpisodeLog(path, {"task": self.config}) as log:
                env = Environment(simulator, task, self.config["control_hz"],
                                  self.config["control_steps"], log.write)
                controller = ScriptController(self.finger.arm_m, mode, update_every=2)
                run_episode(env, controller, 3, {"gap_m": 0.012})
            return read_episode(path)

    def test_groups_preserve_truth_boundary_and_soft_dynamics(self):
        rigid, soft0, soft1 = (self.episode(group) for group in GROUPS)
        for rows in (rigid, soft0, soft1):
            self.assertTrue(evaluate(rows, METRICS, ["success"])["success"])
            for row in rows:
                if "observation" in row:
                    self.assertNotIn("normal_force_n", row["observation"])
                    self.assertNotIn("zd_m_s", row["observation"])
                    self.assertNotIn("gap_m", row["observation"])
            self.assertIsNone([row for row in rows if row["kind"] == "control"][1]["requested"])
        self.assertEqual(rigid[1]["observation"].keys(), soft0[1]["observation"].keys())
        self.assertEqual(set(soft1[1]["observation"]) - set(soft0[1]["observation"]), {"z_m"})
        samples = [[row["truth"] for row in rows if row["kind"] == "physics"]
                   for rows in (rigid, soft0, soft1)]
        self.assertEqual(samples[1], samples[2])
        self.assertEqual(max(row["z_m"] for row in samples[0]), 0)
        self.assertGreater(max(row["z_m"] for row in samples[1]), 0.002)

    def test_no_contact_is_a_completed_unsuccessful_episode(self):
        rows = self.episode("R", "zero")
        result = evaluate(rows, METRICS, METRICS)
        self.assertFalse(result["success"])
        self.assertIsNone(result["settling_time_s"])
        self.assertGreater(result["rmse_n"], 0)
        self.assertEqual(rows[-1]["reason"], "time_limit")

    def test_sinusoid_evaluates_complete_cycles_after_contact_ramp(self):
        config = json.loads((DATA / "force_tracking_sine.json").read_text())
        task = ForceTracking({**self.config, **config}, ())
        hz = config["physics_hz"]
        ticks = config["control_steps"] * hz // config["control_hz"]
        for time, force in ((0, 0), (0.5, 0.2), (1, 0.4), (1.5, 0.7), (2, 1.0), (3, 0.4)):
            self.assertAlmostEqual(task.target(time), force)
        for matches in (True, False):
            task.reset(0, {"gap_m": 0.001})
            for tick in range(1, ticks + 1):
                time = tick / hz
                force = task.target(time) if matches or time > 10.5 else 0.0
                self.assertFalse(task.inspect({"normal_force_n": force}, time).terminated)
            self.assertEqual(task.evaluation_samples, 4800)
            self.assertEqual(task.finish().success, matches)

    def test_generic_runner_supports_partial_commands_and_substep_terminal(self):
        class Sim:
            physics_hz = 8
            channels = {"joint_a": Channel(-1, 1, 0, "rad", "position"),
                        "joint_b": Channel(-2, 2, 0.5, "rad", "position")}

            def reset(self, scenario):
                return {"position": 0}

            def tick(self, action):
                return {"position": action["joint_a"] + action["joint_b"]}

        class Task:
            def reset(self, seed, scenario):
                return {}

            def observe(self, truth, time_s):
                return dict(truth)

            def signals(self, time_s):
                return {}

            def inspect(self, truth, time_s):
                return Status(terminated=time_s >= 0.625, reason="done")

            def reward(self, truth, time_s, action, previous):
                return truth["position"]

        log = []
        env = Environment(Sim(), Task(), 2, 2, log.append)
        env.reset(0)
        with self.assertRaises(ValueError):
            env.step({"joint_a": "invalid"})
        first = env.step({"joint_a": 5})
        second = env.step({"joint_b": -1})
        self.assertFalse(first.terminated)
        self.assertEqual(first.observation["position"], 1.5)
        self.assertTrue(second.terminated)
        self.assertFalse(second.truncated)
        self.assertEqual(env.tick, 5)
        issued = [row["action"] for row in log if row["kind"] == "applied"]
        self.assertEqual(issued, [{"joint_a": 1, "joint_b": 0.5},
                                  {"joint_a": 1, "joint_b": -1}])

    def test_usd_joint_and_drive_match_configuration(self):
        try:
            from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils
        except ImportError:
            self.skipTest("OpenUSD is optional")
        f = self.finger
        for variant in ("rigid", "soft"):
            path = f.asset(variant)
            stage = Usd.Stage.Open(str(path))
            _, _, unresolved = UsdUtils.ComputeAllDependencies(str(path))
            self.assertFalse(unresolved)
            self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1)
            root = stage.GetDefaultPrim()
            self.assertTrue(root.HasAPI(UsdPhysics.ArticulationRootAPI))
            hinge = UsdPhysics.RevoluteJoint.Get(stage, root.GetPath().AppendChild("Hinge"))
            self.assertAlmostEqual(hinge.GetUpperLimitAttr().Get(), 20.053523, places=5)
            pad = stage.GetPrimAtPath("/Finger/Pad")
            self.assertAlmostEqual(UsdPhysics.MassAPI(pad).GetMassAttr().Get(), f.pad_mass_kg)
            self.assertAlmostEqual(UsdGeom.Sphere.Get(stage, "/Finger/Pad/Contact")
                                   .GetRadiusAttr().Get(), f.radius_m)
            slide = stage.GetPrimAtPath("/Finger/Compression")
            self.assertEqual(bool(slide), variant == "soft")
            if slide:
                drive = UsdPhysics.DriveAPI.Get(slide, "linear")
                self.assertEqual(drive.GetStiffnessAttr().Get(), f.slide_stiffness_n_m)
                self.assertEqual(drive.GetDampingAttr().Get(), f.slide_damping_ns_m)


if __name__ == "__main__":
    unittest.main()
