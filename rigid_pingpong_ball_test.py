import csv
import math
import sys
import traceback
from pathlib import Path


BALL_RADIUS = 0.020
BALL_MASS = 0.0027
INITIAL_POSITION = [0.0, 0.0, 0.50]
PHYSICS_SCENE_PATH = "/World/physicsScene"
BALL_PRIM_PATH = "/World/RigidPingPongBall"
CSV_PATH = Path("results/rigid_pingpong_ball_fall.csv")


def log(message):
    print(f"[PINGPONG] {message}", flush=True)


def vec_to_list(value):
    return [float(x) for x in value]


def vector_norm(value):
    return math.sqrt(sum(float(x) * float(x) for x in value))


def main():
    simulation_app = None
    close_completed = False

    try:
        log("creating SimulationApp headless=True physics_gpu=0")
        from isaacsim import SimulationApp

        simulation_app = SimulationApp({"headless": True, "physics_gpu": 0})
        log("SimulationApp created")

        import numpy as np
        import torch
        import warp as wp
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicSphere
        from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
        from pxr import PhysxSchema, UsdGeom, UsdPhysics

        CSV_PATH.parent.mkdir(parents=True, exist_ok=True)

        log(f"torch_cuda_available={torch.cuda.is_available()}")
        if torch.cuda.is_available():
            log(f"torch_cuda_device0={torch.cuda.get_device_name(0)}")
        log(f"warp_cuda0={wp.get_device('cuda:0')}")

        World.clear_instance()

        log(f"creating PhysxScene at {PHYSICS_SCENE_PATH}")
        physx_scene = PhysxScene(PHYSICS_SCENE_PATH)
        physx_scene.set_dt(1.0 / 60.0)
        physx_scene.set_broadphase_type("GPU")
        physx_scene.set_enabled_gpu_dynamics(True)

        log("configuring SimulationManager for cuda:0 GPU dynamics")
        SimulationManager.set_device("cuda:0")
        SimulationManager.set_physics_sim_device("cuda:0")
        SimulationManager.set_broadphase_type("GPU", physics_scene=PHYSICS_SCENE_PATH)
        SimulationManager.enable_gpu_dynamics(True, physics_scene=PHYSICS_SCENE_PATH)
        SimulationManager.set_default_physics_scene(PHYSICS_SCENE_PATH)

        log("creating World")
        world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0)

        log("creating default ground plane")
        world.scene.add_default_ground_plane()

        log(f"creating dynamic rigid sphere radius={BALL_RADIUS} mass={BALL_MASS}")
        ball = world.scene.add(
            DynamicSphere(
                prim_path=BALL_PRIM_PATH,
                name="rigid_pingpong_ball",
                position=np.array(INITIAL_POSITION, dtype=float),
                radius=BALL_RADIUS,
                color=np.array([1.0, 0.45, 0.1]),
                mass=BALL_MASS,
            )
        )

        stage = world.stage
        ball_prim = stage.GetPrimAtPath(BALL_PRIM_PATH)
        if not ball_prim.IsValid():
            raise RuntimeError(f"ball prim was not created: {BALL_PRIM_PATH}")

        collision_enabled = ball_prim.HasAPI(UsdPhysics.CollisionAPI)
        rigid_body_enabled = ball_prim.HasAPI(UsdPhysics.RigidBodyAPI)
        mass_api = UsdPhysics.MassAPI.Apply(ball_prim)
        sphere_geom = UsdGeom.Sphere(ball_prim)
        usd_radius = float(sphere_geom.GetRadiusAttr().Get())
        usd_mass = float(mass_api.GetMassAttr().Get())

        log("resetting world")
        world.reset()

        # World reset can touch simulation state; assert GPU physics again and read back.
        SimulationManager.set_device("cuda:0")
        SimulationManager.set_broadphase_type("GPU", physics_scene=PHYSICS_SCENE_PATH)
        SimulationManager.enable_gpu_dynamics(True, physics_scene=PHYSICS_SCENE_PATH)

        physics_device = SimulationManager.get_physics_sim_device()
        physics_device_new_api = str(SimulationManager.get_device())
        gpu_dynamics = SimulationManager.is_gpu_dynamics_enabled(physics_scene=PHYSICS_SCENE_PATH)
        broadphase = SimulationManager.get_broadphase_type(physics_scene=PHYSICS_SCENE_PATH)
        physics_dt = SimulationManager.get_physics_dt(physics_scene=PHYSICS_SCENE_PATH)
        gravity_direction, gravity_magnitude = world.get_physics_context().get_gravity()
        physx_scene_api = PhysxSchema.PhysxSceneAPI.Apply(physx_scene.prim)
        usd_gpu_dynamics = physx_scene_api.GetEnableGPUDynamicsAttr().Get()
        usd_broadphase = physx_scene_api.GetBroadphaseTypeAttr().Get()

        actual_radius = float(ball.get_radius())
        actual_mass = float(ball.get_mass())

        log(f"physics_device={physics_device}")
        log(f"physics_device_new_api={physics_device_new_api}")
        log(f"gpu_dynamics_manager={gpu_dynamics}")
        log(f"gpu_dynamics_usd_attr={usd_gpu_dynamics}")
        log(f"broadphase_manager={broadphase}")
        log(f"broadphase_usd_attr={usd_broadphase}")
        log(f"gravity_direction={list(gravity_direction)}")
        log(f"gravity_magnitude={gravity_magnitude}")
        log(f"physics_timestep={physics_dt}")
        log(f"radius_api={actual_radius}")
        log(f"radius_usd={usd_radius}")
        log(f"mass_api={actual_mass}")
        log(f"mass_usd={usd_mass}")
        log(f"collision_api_enabled={collision_enabled}")
        log(f"rigid_body_api_enabled={rigid_body_enabled}")

        if physics_device != "cuda:0":
            raise RuntimeError(f"physics device is not cuda:0: {physics_device}")
        if not gpu_dynamics or not usd_gpu_dynamics:
            raise RuntimeError("GPU Dynamics is not enabled")
        if broadphase != "GPU" or usd_broadphase != "GPU":
            raise RuntimeError(f"GPU broadphase is not enabled: manager={broadphase}, usd={usd_broadphase}")
        if not collision_enabled or not rigid_body_enabled:
            raise RuntimeError(
                f"ball missing collision or rigid body API: collision={collision_enabled}, rigid={rigid_body_enabled}"
            )
        if abs(actual_radius - BALL_RADIUS) > 1e-7 or abs(usd_radius - BALL_RADIUS) > 1e-7:
            raise RuntimeError(f"radius mismatch: api={actual_radius}, usd={usd_radius}")
        if abs(actual_mass - BALL_MASS) > 1e-7 or abs(usd_mass - BALL_MASS) > 1e-7:
            raise RuntimeError(f"mass mismatch: api={actual_mass}, usd={usd_mass}")

        initial_pose = ball.get_world_pose()[0]
        initial_position = vec_to_list(initial_pose)
        log(f"initial_position={initial_position}")

        rows = []
        min_z = float(initial_pose[2])
        max_abs_position = max(abs(v) for v in initial_position)
        max_speed = 0.0
        report_interval = 10
        total_steps = 360

        def sample(step):
            pose = vec_to_list(ball.get_world_pose()[0])
            lin_vel = vec_to_list(ball.get_linear_velocity())
            ang_vel = vec_to_list(ball.get_angular_velocity())
            sim_time = float(step) * float(physics_dt)
            return {
                "step": step,
                "simulation_time": sim_time,
                "x": pose[0],
                "y": pose[1],
                "z": pose[2],
                "vx": lin_vel[0],
                "vy": lin_vel[1],
                "vz": lin_vel[2],
                "wx": ang_vel[0],
                "wy": ang_vel[1],
                "wz": ang_vel[2],
            }

        rows.append(sample(0))
        log("running free-fall simulation")
        for step in range(1, total_steps + 1):
            world.step(render=False)
            pose = vec_to_list(ball.get_world_pose()[0])
            lin_vel = vec_to_list(ball.get_linear_velocity())
            min_z = min(min_z, pose[2])
            max_abs_position = max(max_abs_position, *(abs(v) for v in pose))
            max_speed = max(max_speed, vector_norm(lin_vel))
            if step % report_interval == 0:
                row = sample(step)
                rows.append(row)
                log(
                    "sample step={step} t={simulation_time:.6f} pos=({x:.6f},{y:.6f},{z:.6f}) "
                    "vel=({vx:.6f},{vy:.6f},{vz:.6f}) ang=({wx:.6f},{wy:.6f},{wz:.6f})".format(**row)
                )

        final_row = rows[-1]
        final_position = [final_row["x"], final_row["y"], final_row["z"]]
        final_linear_velocity = [final_row["vx"], final_row["vy"], final_row["vz"]]
        final_angular_velocity = [final_row["wx"], final_row["wy"], final_row["wz"]]
        fell = final_position[2] < initial_position[2]
        penetration_tolerance = 0.002
        penetrated_ground = min_z < (BALL_RADIUS - penetration_tolerance)
        numerical_divergence = (not all(math.isfinite(v) for row in rows for v in row.values())) or max_abs_position > 10.0

        tail_rows = rows[-6:]
        z_span_tail = max(row["z"] for row in tail_rows) - min(row["z"] for row in tail_rows)
        speed_tail = max(vector_norm([row["vx"], row["vy"], row["vz"]]) for row in tail_rows)
        stable = z_span_tail < 0.002 and speed_tail < 0.05

        with CSV_PATH.open("w", newline="") as csv_file:
            fieldnames = ["step", "simulation_time", "x", "y", "z", "vx", "vy", "vz", "wx", "wy", "wz"]
            writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)

        log(f"csv_path={CSV_PATH.resolve()}")
        log(f"min_z={min_z}")
        log(f"final_position={final_position}")
        log(f"final_linear_velocity={final_linear_velocity}")
        log(f"final_angular_velocity={final_angular_velocity}")
        log(f"fell={fell}")
        log(f"penetrated_ground={penetrated_ground}")
        log(f"numerical_divergence={numerical_divergence}")
        log(f"stable={stable}")
        log(f"tail_z_span={z_span_tail}")
        log(f"tail_max_speed={speed_tail}")

        if not fell:
            raise RuntimeError("ball did not fall")
        if penetrated_ground:
            raise RuntimeError(f"ball penetrated ground: min_z={min_z}, radius={BALL_RADIUS}")
        if numerical_divergence:
            raise RuntimeError("obvious numerical divergence detected")

        log("closing SimulationApp")
        simulation_app.close()
        close_completed = True
        log("SimulationApp close completed")
        return 0

    except Exception as exc:
        log(f"ERROR: {exc}")
        traceback.print_exc()
        return 1

    finally:
        if simulation_app is not None and not close_completed:
            try:
                log("closing SimulationApp in finally")
                simulation_app.close()
                log("SimulationApp close completed in finally")
            except Exception as close_exc:
                log(f"ERROR during SimulationApp close: {close_exc}")


if __name__ == "__main__":
    sys.exit(main())
