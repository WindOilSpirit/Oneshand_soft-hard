"""Isaac Sim 6.0.1 adapter for the pilot mechanism."""
from math import isclose, isfinite


class IsaacFinger:
    def __init__(self, finger, variant, physics_hz):
        try:
            from isaacsim import SimulationApp
        except ImportError as error:
            raise RuntimeError("Launch the isaac backend with Isaac Sim 6.0.1 Python") from error

        self.finger = finger
        self.soft = variant == "soft"
        self.physics_hz = physics_hz
        self.channels = finger.channels
        self.dt = 1 / physics_hz
        self.app = SimulationApp({"headless": True})
        try:
            self._build(finger.asset(variant))
        except BaseException:
            self.close()
            raise

    def _build(self, asset):
        import numpy as np
        from isaacsim.core.api import World
        from isaacsim.core.prims import GeometryPrim, SingleArticulation
        from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
        from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

        self.np = np
        f = self.finger
        self.world = World(physics_dt=self.dt, rendering_dt=self.dt,
                           stage_units_in_meters=1.0, backend="numpy")
        stage = get_current_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        self.world.get_physics_context().set_gravity(0.0)
        add_reference_to_stage(str(asset.resolve()), f.robot_prim)
        pad_shape = f.pad_prim + "/Contact"
        if not stage.GetPrimAtPath(pad_shape).HasAPI(UsdPhysics.CollisionAPI):
            raise RuntimeError(f"missing pad collider: {pad_shape}")
        plate = UsdGeom.Cube.Define(stage, f.plate_prim)
        plate.CreateSizeAttr(1.0)
        self.plate_translation = plate.AddTranslateOp()
        plate.AddScaleOp().Set(Gf.Vec3d(0.14, 0.20, 0.02))
        UsdPhysics.CollisionAPI.Apply(plate.GetPrim())
        material = UsdShade.Material.Define(stage, "/World/Frictionless")
        physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        physics.CreateStaticFrictionAttr(0.0)
        physics.CreateDynamicFrictionAttr(0.0)
        physics.CreateRestitutionAttr(0.0)
        for prim in (plate.GetPrim(), stage.GetPrimAtPath(pad_shape)):
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, materialPurpose="physics")
        self.robot = self.world.scene.add(SingleArticulation(f.robot_prim, name="finger"))
        self.contact = self.world.scene.add(GeometryPrim(
            pad_shape, name="pad_contact", reset_xform_properties=False,
            collisions=np.array([True]),
            contact_filter_prim_paths_expr=[f.plate_prim], prepare_contact_sensors=True,
            track_contact_forces=True, disable_stablization=False,
        ))
        self.vector = Gf.Vec3d

    def reset(self, scenario):
        self.gap = scenario["gap_m"]
        self.world.stop()
        self.plate_translation.Set(self.vector(self.finger.arm_m, 0.0,
                                               -self.finger.radius_m - self.gap - 0.01))
        self.world.reset()
        if not isclose(self.world.get_physics_dt(), self.dt, rel_tol=1e-7):
            raise RuntimeError("Isaac physics step differs from experiment configuration")
        self.active = self.robot.get_dof_index(self.finger.active_joint)
        self.passive = self.robot.get_dof_index(self.finger.passive_joint) if self.soft else None
        expected = 2 if self.soft else 1
        if self.robot.num_dof != expected:
            raise RuntimeError(f"expected {expected} DOFs, found {self.robot.num_dof}")
        self.active_index = self.np.array([self.active])
        zeros = self.np.zeros(expected, dtype=self.np.float32)
        self.robot.set_joint_positions(zeros)
        self.robot.set_joint_velocities(zeros)
        self.robot.set_joint_efforts(zeros)
        # Contact data at reset would refer to a prior solve. The configured gap
        # keeps the pad separated until the first physics tick.
        return self._read(0.0)

    def _read(self, force):
        positions = self.robot.get_joint_positions()
        velocities = self.robot.get_joint_velocities()
        return {
            "q_rad": float(positions[self.active]),
            "qd_rad_s": float(velocities[self.active]),
            "z_m": float(positions[self.passive]) if self.soft else 0.0,
            "zd_m_s": float(velocities[self.passive]) if self.soft else 0.0,
            "normal_force_n": force,
            "gap_m": self.gap,
        }

    def tick(self, action):
        effort = self.np.array([action["hinge"]], dtype=self.np.float32)
        self.robot.set_joint_efforts(effort, joint_indices=self.active_index)
        previous_tick = self.world.current_time_step_index
        self.world.step(render=False)
        if self.world.current_time_step_index != previous_tick + 1:
            raise RuntimeError("Isaac did not advance exactly one physics tick")
        matrix = self.contact.get_contact_force_matrix(dt=self.dt)
        if matrix is None or matrix.shape != (1, 1, 3):
            raise RuntimeError("expected a single pad-to-plate contact pair")
        # The plate surface normal points along world +Z.
        normal_force = float(matrix[0, 0, 2])
        if not isfinite(normal_force) or normal_force < -1e-5:
            raise RuntimeError(f"unexpected normal force on pad: {normal_force} N")
        return self._read(max(0.0, normal_force))

    def close(self):
        self.app.close()
