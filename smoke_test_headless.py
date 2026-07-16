import sys
import traceback


def log(message):
    print(f"[SMOKE] {message}", flush=True)


def main():
    simulation_app = None
    close_completed = False

    try:
        log("creating SimulationApp headless=True")
        from isaacsim import SimulationApp

        simulation_app = SimulationApp({"headless": True})
        log("SimulationApp created")

        import numpy as np
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicCuboid

        log("creating World")
        World.clear_instance()
        world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0)

        log("creating default ground plane")
        world.scene.add_default_ground_plane()

        initial_position = np.array([0.0, 0.0, 2.0], dtype=float)
        log(f"creating dynamic cube at {initial_position.tolist()}")
        cube = world.scene.add(
            DynamicCuboid(
                prim_path="/World/SmokeCube",
                name="smoke_cube",
                position=initial_position,
                size=0.5,
                color=np.array([0.2, 0.6, 1.0]),
                mass=1.0,
            )
        )

        log("resetting world")
        world.reset()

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
