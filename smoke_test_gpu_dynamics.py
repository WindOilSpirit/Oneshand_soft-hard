import sys
import traceback


def log(message):
    print(f"[GPU_DYNAMICS] {message}", flush=True)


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
        from isaacsim.core.api.objects import DynamicCuboid
        from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
        from pxr import PhysxSchema

        log(f"torch_cuda_available={torch.cuda.is_available()}")
        if torch.cuda.is_available():
            log(f"torch_cuda_device0={torch.cuda.get_device_name(0)}")
        log(f"warp_cuda0={wp.get_device('cuda:0')}")

        log("clearing prior World instance")
        World.clear_instance()

        physics_scene_path = "/World/physicsScene"
        log(f"creating PhysxScene at {physics_scene_path}")
        physx_scene = PhysxScene(physics_scene_path)
        physx_scene.set_dt(1.0 / 60.0)
        physx_scene.set_broadphase_type("GPU")
        physx_scene.set_enabled_gpu_dynamics(True)

        log("setting SimulationManager device to cuda:0")
        SimulationManager.set_device("cuda:0")
        SimulationManager.set_physics_sim_device("cuda:0")
        SimulationManager.set_broadphase_type("GPU", physics_scene=physics_scene_path)
        SimulationManager.enable_gpu_dynamics(True, physics_scene=physics_scene_path)
        SimulationManager.set_default_physics_scene(physics_scene_path)

        actual_device = SimulationManager.get_physics_sim_device()
        actual_device_new_api = str(SimulationManager.get_device())
        gpu_dynamics_enabled = SimulationManager.is_gpu_dynamics_enabled(physics_scene=physics_scene_path)
        broadphase = SimulationManager.get_broadphase_type(physics_scene=physics_scene_path)
        scene_gpu_dynamics = physx_scene.get_enabled_gpu_dynamics()
        scene_broadphase = physx_scene.get_broadphase_type()
        physx_scene_api = PhysxSchema.PhysxSceneAPI.Apply(physx_scene.prim)
        usd_gpu_dynamics_attr = physx_scene_api.GetEnableGPUDynamicsAttr().Get()
        usd_broadphase_attr = physx_scene_api.GetBroadphaseTypeAttr().Get()

        log(f"physics_scene_path={physics_scene_path}")
        log(f"physics_device_legacy={actual_device}")
        log(f"physics_device_new_api={actual_device_new_api}")
        log(f"gpu_dynamics_enabled_manager={gpu_dynamics_enabled}")
        log(f"gpu_dynamics_enabled_physx_scene={scene_gpu_dynamics}")
        log(f"gpu_dynamics_enabled_usd_attr={usd_gpu_dynamics_attr}")
        log(f"broadphase_manager={broadphase}")
        log(f"broadphase_physx_scene={scene_broadphase}")
        log(f"broadphase_usd_attr={usd_broadphase_attr}")

        if actual_device != "cuda:0":
            raise RuntimeError(f"physics device is not cuda:0: {actual_device}")
        if not (gpu_dynamics_enabled and scene_gpu_dynamics and usd_gpu_dynamics_attr):
            raise RuntimeError("GPU Dynamics is not enabled in all queried locations")
        if not (broadphase == scene_broadphase == usd_broadphase_attr == "GPU"):
            raise RuntimeError(
                f"GPU broadphase not consistently enabled: manager={broadphase}, scene={scene_broadphase}, usd={usd_broadphase_attr}"
            )

        log("creating World")
        world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0)

        log("creating default ground plane")
        world.scene.add_default_ground_plane()

        initial_position = np.array([0.0, 0.0, 2.0], dtype=float)
        log(f"creating dynamic cube at {initial_position.tolist()}")
        cube = world.scene.add(
            DynamicCuboid(
                prim_path="/World/GpuDynamicsSmokeCube",
                name="gpu_dynamics_smoke_cube",
                position=initial_position,
                size=0.5,
                color=np.array([0.1, 0.8, 0.3]),
                mass=1.0,
            )
        )

        log("resetting world")
        world.reset()

        # Re-assert after reset because the World reset path may touch simulation state.
        SimulationManager.set_device("cuda:0")
        SimulationManager.set_broadphase_type("GPU", physics_scene=physics_scene_path)
        SimulationManager.enable_gpu_dynamics(True, physics_scene=physics_scene_path)

        post_reset_device = SimulationManager.get_physics_sim_device()
        post_reset_gpu_dynamics = SimulationManager.is_gpu_dynamics_enabled(physics_scene=physics_scene_path)
        post_reset_broadphase = SimulationManager.get_broadphase_type(physics_scene=physics_scene_path)
        log(f"post_reset_physics_device={post_reset_device}")
        log(f"post_reset_gpu_dynamics_enabled={post_reset_gpu_dynamics}")
        log(f"post_reset_broadphase={post_reset_broadphase}")

        initial_pose = cube.get_world_pose()[0]
        initial_z = float(initial_pose[2])
        log(f"initial_position={initial_pose.tolist()}")

        steps = 180
        log(f"running simulation steps={steps}")
        for _ in range(steps):
            world.step(render=False)

        final_pose = cube.get_world_pose()[0]
        final_z = float(final_pose[2])
        fell = final_z < initial_z

        log(f"final_position={final_pose.tolist()}")
        log(f"fell={fell}")

        if post_reset_device != "cuda:0":
            raise RuntimeError(f"post-reset physics device is not cuda:0: {post_reset_device}")
        if not post_reset_gpu_dynamics:
            raise RuntimeError("post-reset GPU Dynamics is not enabled")
        if post_reset_broadphase != "GPU":
            raise RuntimeError(f"post-reset broadphase is not GPU: {post_reset_broadphase}")
        if not fell:
            raise RuntimeError(f"cube did not fall: initial_z={initial_z}, final_z={final_z}")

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
