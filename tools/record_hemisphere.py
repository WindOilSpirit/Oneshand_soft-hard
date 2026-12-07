"""Run the SolidWorks-derived hemisphere pilot and record RTX camera frames."""
import argparse
import json
import traceback
from dataclasses import asdict
from hashlib import sha256
from math import degrees, pi, radians
from pathlib import Path

import numpy as np

from oneshand.core import Environment, run_episode
from oneshand.finger import DATA, Finger
from oneshand.force_tracking import GROUPS, METRICS, ForceTracking, ScriptController
from oneshand.isaac_backend import IsaacFinger
from oneshand.recording import EpisodeLog, evaluate, read_episode

FPS = 24
RESOLUTION = (768, 432)
TARGET = "/World/Target"
CAMERA = "/World/ExperimentCamera"
SETTLING_SECONDS = 10
STILLNESS_WINDOW_SECONDS = 0.5
HINGE_SPEED_TOLERANCE_RAD_S = 1e-4
COMPRESSION_SPEED_TOLERANCE_M_S = 1e-5
HORIZONTAL_TOLERANCE_RAD = radians(0.001)
LINK_PARTS = {"Pivot_Shaft", "Flat_Finger_With_Tip_Socket"}
TIP = "Fingertip_Hemisphere"


def rotation(q):
    c, s = np.cos(q), np.sin(q)
    return np.array(((c, 0, -s), (0, 1, 0), (s, 0, c)))


def part_placements(cad):
    """Express the saved CAD component transforms at the horizontal pose."""
    cad_pose = cad["link_pose_deg"] if "link_pose_deg" in cad else cad["hinge"]["neutral_deg"]
    inverse_cad_pose = rotation(-radians(cad_pose))
    for name, instance in sorted(cad["instances"].items()):
        part = instance["part"]
        t = np.array(instance["transform"])
        basis, origin = t[:9].reshape(3, 3), t[9:12]
        if part in LINK_PARTS or part == TIP:
            basis, origin = basis @ inverse_cad_pose, origin @ inverse_cad_pose
        yield name, part, basis, origin


def combine_mass(parts):
    """Combine component masses and inertia tensors about the combined COM."""
    mass = sum(m for m, _, _ in parts)
    center = sum(m * c for m, c, _ in parts) / mass
    inertia = np.zeros((3, 3))
    for m, c, tensor in parts:
        offset = c - center
        inertia += tensor + m * (offset @ offset * np.eye(3) - np.outer(offset, offset))
    return {"mass_kg": mass, "center_m": center.tolist(), "inertia_kg_m2": inertia.tolist()}


def cad_mass(cad, placements, soft, config):
    """Use analytic SolidWorks integrals at unit density, then apply material density."""
    groups = {name: [] for name in ("base", "link", "pad", "target")}
    for _, part, basis, origin in placements:
        prop = cad["parts"][part]["mass_properties_at_unit_density"]
        density = config["ecoflex_density_kg_m3"] if soft and part == TIP else config["pla"]["density_kg_m3"]
        center = np.array(prop[:3]) @ basis + origin
        xx, yy, zz, xy, zx, yz = prop[6:12]
        tensor = np.array(((xx, xy, zx), (xy, yy, yz), (zx, yz, zz)))
        if part == TIP and soft:
            group, center = "pad", center - origin
        elif part in LINK_PARTS or part == TIP:
            group = "link"
        elif part.startswith("Fixed_Target"):
            group = "target"
        else:
            group = "base"
        groups[group].append((prop[3] * density, center, density * (basis.T @ tensor @ basis)))
    return {group: combine_mass(parts) for group, parts in groups.items() if parts}


class HemisphereFinger(IsaacFinger):
    def __init__(self, finger, variant, rate, cad, config, render=True):
        self.cad = cad
        self.config = config
        self.render = render
        self.gravity = config["gravity_m_s2"]
        self.placements = list(part_placements(cad))
        self.masses = cad_mass(cad, self.placements, variant == "soft", config)
        spring = config["torsion_spring"]
        stiffness = spring["wire_modulus_pa"] * spring["wire_diameter_m"]**4 / (
            64 * spring["mean_coil_diameter_m"] * spring["active_turns"]
        )
        moving = self.masses["link"]
        first_moment = moving["mass_kg"] * moving["center_m"][0]
        if variant == "soft":
            pad = self.masses["pad"]
            tip_x = next(origin[0] for _, part, _, origin in self.placements if part == TIP)
            first_moment += pad["mass_kg"] * (tip_x + pad["center_m"][0])
        preload = self.gravity * first_moment
        self.neutral = -preload / stiffness
        self.hinge = {
            "equilibrium_deg": 0.0,
            "neutral_deg": degrees(self.neutral),
            "stiffness_nm_per_rad": stiffness,
            "damping_nms_per_rad": spring["damping_nms_per_rad"],
            "preload_nm_at_horizontal": preload,
        }
        self.frame_count = 0
        self.pad_elasticity = None
        if variant == "soft":
            self.pad_elasticity = json.loads((DATA / "ecoflex_00_10.json").read_text())
            # Approximate the dome by a cylinder of the same footprint and height
            # under unconfined axial compression. Only E enters this spring model.
            radius = finger.radius_m
            area = pi * radius**2
            self.pad_elasticity.update({
                "model": "unconfined_linear_axial_spring_EA_over_L",
                "effective_area_m2": area,
                "effective_length_m": radius,
                "slide_stiffness_n_m": self.pad_elasticity["youngs_modulus_pa"] * area / radius,
                "slide_damping_ns_m": finger.slide_damping_ns_m,
                "damping_source": "existing_pilot_assumption",
            })
        super().__init__(finger, variant, rate)

    def _build(self, asset):
        import carb
        import omni.kit.app
        from isaacsim.core.api import World
        from isaacsim.core.prims import GeometryPrim, SingleArticulation
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics, UsdShade

        self.np = np
        carb.settings.get_settings().set_bool("/app/asyncRendering", False)
        self.world = World(physics_dt=self.dt, rendering_dt=self.dt,
                           stage_units_in_meters=1.0, backend="numpy")
        self.world.get_physics_context().set_gravity(-self.gravity)
        stage = get_current_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        root = self.finger.robot_prim
        base, link = root + "/Base", root + "/Link"
        pad = self.finger.pad_prim if self.soft else link + "/Pad"
        UsdPhysics.ArticulationRootAPI.Apply(UsdGeom.Xform.Define(stage, root).GetPrim())

        def rigid_body(path, properties):
            prim = UsdGeom.Xform.Define(stage, path).GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
            api = UsdPhysics.MassAPI.Apply(prim)
            moments, axes = np.linalg.eigh(properties["inertia_kg_m2"])
            if min(moments) <= 0:
                raise RuntimeError(f"Nonpositive principal inertia on {path}")
            if np.linalg.det(axes) < 0:
                axes[:, 2] *= -1
            orientation = Gf.Matrix3d(*axes.T.ravel()).ExtractRotation().GetQuat()
            api.CreateMassAttr(properties["mass_kg"])
            api.CreateDiagonalInertiaAttr(Gf.Vec3f(*moments))
            api.CreateCenterOfMassAttr(Gf.Vec3f(*properties["center_m"]))
            api.CreatePrincipalAxesAttr(Gf.Quatf(orientation))
            if path != base:
                solver = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
                solver.CreateSolverPositionIterationCountAttr(32)
                solver.CreateSolverVelocityIterationCountAttr(8)

        rigid_body(base, self.masses["base"])
        rigid_body(link, self.masses["link"])
        if self.soft:
            rigid_body(pad, self.masses["pad"])
        else:
            UsdGeom.Xform.Define(stage, pad)
        UsdGeom.Xform.Define(stage, TARGET)

        def contact_material(name, density):
            material = UsdShade.Material.Define(stage, f"/World/Materials/{name}")
            physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
            physics.CreateDensityAttr(density)
            physics.CreateStaticFrictionAttr(0.0)
            physics.CreateDynamicFrictionAttr(0.0)
            physics.CreateRestitutionAttr(0.0)
            return material

        pla = contact_material("Printed_PLA", self.config["pla"]["density_kg_m3"])
        pla.GetPrim().SetCustomDataByKey("tensileModulusPa", self.config["pla"]["tensile_modulus_pa"])
        ecoflex = contact_material("Ecoflex_00_10", self.config["ecoflex_density_kg_m3"]) if self.soft else None
        tip, target = self._meshes(stage, base, link, pad, pla, ecoflex)
        anchor = UsdPhysics.FixedJoint.Define(stage, root + "/Anchor")
        anchor.CreateBody1Rel().SetTargets([base])
        hinge = UsdPhysics.RevoluteJoint.Define(stage, root + "/Hinge")
        hinge.CreateAxisAttr("Y")
        hinge.CreateBody0Rel().SetTargets([base])
        hinge.CreateBody1Rel().SetTargets([link])
        hinge.CreateLowerLimitAttr(-20.053523)
        hinge.CreateUpperLimitAttr(20.053523)
        for name, value in self.hinge.items():
            hinge.GetPrim().SetCustomDataByKey(name, value)
        if self.soft:
            pad_transform = UsdGeom.Xformable(stage.GetPrimAtPath(pad))
            pad_transform.AddTranslateOp().Set(Gf.Vec3d(*self.pad_origin))
            slide = UsdPhysics.PrismaticJoint.Define(stage, root + "/Compression")
            slide.CreateAxisAttr("Z")
            slide.CreateBody0Rel().SetTargets([link])
            slide.CreateBody1Rel().SetTargets([pad])
            slide.CreateLocalPos0Attr(Gf.Vec3f(*self.pad_origin))
            slide.CreateLowerLimitAttr(0.0)
            slide.CreateUpperLimitAttr(self.finger.slide_limit_m)
            drive = UsdPhysics.DriveAPI.Apply(slide.GetPrim(), "linear")
            drive.CreateTypeAttr("force")
            stiffness = self.pad_elasticity["slide_stiffness_n_m"]
            damping = self.pad_elasticity["slide_damping_ns_m"]
            drive.CreateStiffnessAttr(stiffness)
            drive.CreateDampingAttr(damping)
            readback = float(drive.GetStiffnessAttr().Get())
            if not np.isclose(readback, stiffness, rtol=1e-6):
                raise RuntimeError(f"Incorrect Ecoflex spring stiffness in USD: {readback}")
            self.pad_elasticity["usd_stiffness_n_m"] = readback
            drive.CreateTargetPositionAttr(0.0)

        self.robot = self.world.scene.add(SingleArticulation(root, name="finger"))
        self.contact = self.world.scene.add(GeometryPrim(
            tip, name="tip_contact", reset_xform_properties=False,
            collisions=np.array([True]), contact_filter_prim_paths_expr=[target],
            prepare_contact_sensors=True, track_contact_forces=True,
            disable_stablization=False,
        ))
        if not self.render:
            return
        floor = UsdGeom.Cube.Define(stage, "/World/Backdrop")
        floor.CreateSizeAttr(1)
        floor.AddTranslateOp().Set(Gf.Vec3d(.06, 0, -.026))
        floor.AddScaleOp().Set(Gf.Vec3d(4, 4, .00398))
        floor.CreateDisplayColorAttr([(0.14, 0.18, 0.24)])
        dome = UsdLux.DomeLight.Define(stage, "/World/Fill")
        dome.CreateIntensityAttr(650)
        light = UsdLux.SphereLight.Define(stage, "/World/Key")
        light.CreateIntensityAttr(550)
        light.CreateRadiusAttr(.14)
        light.AddTranslateOp().Set(Gf.Vec3d(.04, -.15, .26))
        camera = UsdGeom.Camera.Define(stage, CAMERA)
        view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(.192, -.35, .135),
                                       Gf.Vec3d(.063, 0, .011), Gf.Vec3d(0, 0, 1))
        camera.AddTransformOp().Set(view.GetInverse())
        camera.CreateFocalLengthAttr(38)
        camera.CreateClippingRangeAttr(Gf.Vec2f(.005, 10))
        manager = omni.kit.app.get_app().get_extension_manager()
        manager.set_extension_enabled_immediate("omni.replicator.core", True)
        import omni.replicator.core as rep

        self.product = rep.create.render_product(CAMERA, RESOLUTION)
        self.rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self.rgb.attach([self.product])

    def _meshes(self, stage, base, link, pad, pla, ecoflex):
        from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade, Vt

        tip_path = target_path = None
        for name, part, basis, origin in self.placements:
            color = (.28, .32, .40)
            parent = base
            if part in LINK_PARTS or part == TIP:
                parent = link
                color = (.13, .42, .77)
                if part == TIP:
                    self.pad_origin = origin
                    color = (.94, .33, .09) if self.soft else (.25, .65, .95)
                    parent = pad
                    if self.soft:
                        origin = np.zeros(3)
            elif part.startswith("Fixed_Target"):
                parent = TARGET
                if part == "Fixed_Target_Hemisphere":
                    color = (.77, .70, .42)
                    self.target_origin = origin
            elif part in {"Plain_Bearing_Sleeve", "Thrust_Spacer"}:
                color = (.72, .63, .39)

            data = self.cad["parts"][part]
            world_points = np.array(data["points"]).reshape(-1, 3) @ basis + origin
            normals = np.array(data["normals"]).reshape(-1, 3) @ basis
            points, indices = np.unique(np.round(world_points, 8), axis=0, return_inverse=True)
            path = parent + "/" + name.replace("-", "_")
            mesh = UsdGeom.Mesh.Define(stage, path)
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
            mesh.CreateFaceVertexCountsAttr([3] * (len(indices) // 3))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices.astype(np.int32)))
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals.astype(np.float32)))
            mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
            mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            mesh.CreateDoubleSidedAttr(True)
            mesh.CreateDisplayColorAttr([color])
            body = mesh.GetPrim()
            material = ecoflex if self.soft and part == TIP else pla
            UsdShade.MaterialBindingAPI.Apply(body).Bind(material, materialPurpose="physics")
            if part not in {TIP, "Fixed_Target_Hemisphere"}:
                continue
            if part == TIP:
                tip_path = path
            else:
                target_path = path
            UsdPhysics.CollisionAPI.Apply(body)
            UsdPhysics.MeshCollisionAPI.Apply(body).CreateApproximationAttr("convexHull")
            collision = PhysxSchema.PhysxCollisionAPI.Apply(body)
            collision.CreateContactOffsetAttr(.0005)
            collision.CreateRestOffsetAttr(0)
        if not tip_path or not target_path:
            raise RuntimeError("The two CAD hemisphere meshes are required")
        self.horizontal_gap = float(self.pad_origin[2] - self.target_origin[2]
                                    - 2 * self.finger.radius_m)
        if not np.isclose(self.horizontal_gap, self.config["horizontal_gap_m"], atol=1e-6):
            raise RuntimeError(f"Unexpected CAD gap at horizontal: {self.horizontal_gap}")
        return tip_path, target_path

    def reset(self, scenario):
        self.gap = scenario["gap_m"]
        if not np.isclose(self.gap, self.horizontal_gap, atol=1e-6):
            raise ValueError("Video run uses the original CAD target placement")
        self.world.reset()
        self.active = self.robot.get_dof_index("Hinge")
        self.passive = self.robot.get_dof_index("Compression") if self.soft else None
        count = 2 if self.soft else 1
        if self.robot.num_dof != count:
            raise RuntimeError(f"Expected {count} articulation DOFs")
        zeros = np.zeros(count, dtype=np.float32)
        self.robot.set_joint_positions(zeros)
        self.robot.set_joint_velocities(zeros)
        self.robot.set_joint_efforts(zeros)
        self.active_index = np.array([self.active])
        # Let gravity and the passive joint dynamics find each variant's rest pose.
        # The task clock starts when this method returns.
        steps = self.physics_hz * SETTLING_SECONDS
        window = int(self.physics_hz * STILLNESS_WINDOW_SECONDS)
        settled = []
        for step in range(steps):
            state = self.tick({"hinge": 0.0})
            if step >= steps - window:
                settled.append(state)
        if any(abs(sample["qd_rad_s"]) > HINGE_SPEED_TOLERANCE_RAD_S
               or abs(sample["zd_m_s"]) > COMPRESSION_SPEED_TOLERANCE_M_S
               for sample in settled):
            raise RuntimeError("Passive motion did not settle before the episode")
        if abs(state["q_rad"]) > HORIZONTAL_TOLERANCE_RAD or state["normal_force_n"] > 0.0:
            raise RuntimeError(f"Horizontal no-contact equilibrium was not achieved: {state}")
        self.robot.set_joint_velocities(zeros)
        return self._read(state["normal_force_n"])

    def _read(self, force):
        state = super()._read(force)
        tip = (self.pad_origin + np.array([0, 0, state["z_m"]])) @ rotation(state["q_rad"])
        state["hemisphere_clearance_m"] = float(
            np.linalg.norm(tip - self.target_origin) - 2 * self.finger.radius_m
        )
        return state

    def tick(self, action):
        q = self.robot.get_joint_positions()[self.active]
        qd = self.robot.get_joint_velocities()[self.active]
        passive = (-self.hinge["stiffness_nm_per_rad"] * (q - self.neutral)
                   - self.hinge["damping_nms_per_rad"] * qd)
        effort = np.array([action["hinge"] + passive], dtype=np.float32)
        self.robot.set_joint_efforts(effort, joint_indices=self.active_index)
        before = self.world.current_time_step_index
        self.world.step(render=False)
        if self.world.current_time_step_index != before + 1:
            raise RuntimeError("Expected one physics tick")
        matrix = self.contact.get_contact_force_matrix(dt=self.dt)
        if matrix is None or matrix.shape != (1, 1, 3) or not np.isfinite(matrix).all():
            raise RuntimeError("Invalid tip-to-target normal-force vector")
        return self._read(float(np.linalg.norm(matrix[0, 0])))

    def capture(self, frames, warmup=False):
        from PIL import Image

        before = self.world.current_time_step_index
        for _ in range(12 if warmup else 3):
            self.world.render()
        if self.world.current_time_step_index != before:
            raise RuntimeError("Rendering advanced physics")
        pixels = np.asarray(self.rgb.get_data())
        if pixels.shape[:2] != (RESOLUTION[1], RESOLUTION[0]) or pixels.ndim != 3:
            raise RuntimeError(f"Invalid camera frame: {pixels.shape}")
        if np.ptp(pixels[:, :, :3]) == 0:
            raise RuntimeError("Camera returned a blank frame")
        name = frames / f"{self.frame_count:05d}.png"
        Image.fromarray(pixels[:, :, :3]).save(name, compress_level=1)
        self.frame_count += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("group", choices=tuple(GROUPS))
    parser.add_argument("cad", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--controller", choices=("reference", "zero"), default="reference")
    parser.add_argument("--target-profile", choices=("knots", "sine"),
                        help="defaults to sine for reference and zero target for zero torque")
    parser.add_argument("--duration-s", type=int)
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    variant, fields = GROUPS[args.group]
    finger = Finger(**json.loads((DATA / "finger.json").read_text()))
    config = json.loads((DATA / "hemisphere_experiment.json").read_text())
    profile = args.target_profile or ("knots" if args.controller == "zero" else "sine")
    task_file = "force_tracking_sine.json" if profile == "sine" else "force_tracking.json"
    task_config = json.loads((DATA / task_file).read_text())
    task_config.update(gap_m=config["horizontal_gap_m"], gap_jitter_m=0.0)
    if args.duration_s is not None:
        if args.duration_s <= 0:
            parser.error("--duration-s must be positive")
        task_config["control_steps"] = args.duration_s * task_config["control_hz"]
    if args.controller == "zero":
        if profile == "knots":
            task_config["target_knots"] = [[0.0, 0.0]]
            task_config["evaluation_start_s"] = 0.0
    task = ForceTracking(task_config, fields)
    cad_data = args.cad.read_bytes()
    cad = json.loads(cad_data)
    frames = args.out / "frames"
    args.out.mkdir(parents=True)
    if not args.no_video:
        frames.mkdir()
    path = args.out / "episode.jsonl"
    stride = task_config["physics_hz"] // FPS
    assert stride * FPS == task_config["physics_hz"]

    simulator = HemisphereFinger(finger, variant, task_config["physics_hz"], cad, config,
                                 render=not args.no_video)
    from isaacsim.core.utils.stage import get_current_stage

    get_current_stage().GetRootLayer().Export(str(args.out / "hemisphere-stage.usda"))
    try:
        finger_metadata = asdict(finger)
        if simulator.pad_elasticity is not None:
            finger_metadata["slide_stiffness_n_m"] = simulator.pad_elasticity["usd_stiffness_n_m"]
            finger_metadata["pad_mass_kg"] = simulator.masses["pad"]["mass_kg"]
        with EpisodeLog(path, {
            "group": args.group, "variant": variant, "task": task_config,
            "finger": finger_metadata, "cad_sha256": sha256(cad_data).hexdigest(),
            "observation_fields": [*fields, "target_force_n"],
            "controller": args.controller, "backend": "isaac", "gravity_m_s2": simulator.gravity,
            "hinge": simulator.hinge, "mechanical_config": config, "mass_properties": simulator.masses,
            "camera_fps": None if args.no_video else FPS,
            "camera_size": None if args.no_video else RESOLUTION,
            "pad_elasticity": simulator.pad_elasticity,
            "initialization": {
                "mode": "gravity_loaded_equilibrium",
                "settle_s": SETTLING_SECONDS,
                "stillness_window_s": STILLNESS_WINDOW_SECONDS,
                "hinge_speed_tolerance_rad_s": HINGE_SPEED_TOLERANCE_RAD_S,
                "compression_speed_tolerance_m_s": COMPRESSION_SPEED_TOLERANCE_M_S,
            },
        }) as log:
            def record(row):
                if not args.no_video and row["kind"] == "physics" and (row["tick"] - 1) % stride == 0:
                    simulator.capture(frames, warmup=row["tick"] == 1)
                    row["camera_frame"] = simulator.frame_count - 1
                log.write(row)

            env = Environment(simulator, task, task_config["control_hz"],
                              task_config["control_steps"], record)
            controller = ScriptController(finger.arm_m, args.controller,
                                          **task_config.get("reference_controller", {}))
            run_episode(env, controller, seed=0,
                        scenario={"gap_m": config["horizontal_gap_m"]})
        metrics = evaluate(read_episode(path), METRICS, METRICS)
        (args.out / "metrics.json").write_text(json.dumps(metrics, indent=2))
    except BaseException:
        traceback.print_exc()
        raise
    finally:
        simulator.close()


if __name__ == "__main__":
    main()
