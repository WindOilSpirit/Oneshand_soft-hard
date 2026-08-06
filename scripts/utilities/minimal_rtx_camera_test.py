import sys
import traceback
from pathlib import Path


OUTPUT_PATH = Path("renders/minimal_rtx_camera.png")
RESOLUTION = (480, 640)
EXPERIENCE_PATH = Path(__file__).with_name("minimal_rtx_camera.kit")


def log(message):
    print(f"[MINIMAL_RTX_CAMERA] {message}", flush=True)


def main():
    simulation_app = None
    close_completed = False
    try:
        log("creating SimulationApp headless=True renderer=RayTracedLighting")
        from isaacsim import SimulationApp

        simulation_app = SimulationApp(
            {
                "headless": True,
                "renderer": "RayTracedLighting",
                "width": RESOLUTION[1],
                "height": RESOLUTION[0],
            },
            experience=str(EXPERIENCE_PATH),
        )
        log("SimulationApp created")

        import numpy as np
        import omni.kit.app
        import omni.replicator.core as rep
        import warp as wp
        from isaacsim.core.experimental.objects import Cube
        import isaacsim.core.experimental.utils.app as app_utils
        import isaacsim.core.experimental.utils.stage as stage_utils
        from isaacsim.core.rendering_manager import ViewportManager
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
        from PIL import Image
        from pxr import UsdLux

        OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)

        log("creating stage")
        stage_utils.create_new_stage()
        stage_utils.define_prim("/World", "Xform")
        stage = stage_utils.get_current_stage()

        log("creating lit scene")
        dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
        dome.CreateIntensityAttr(600.0)
        key = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
        key.CreateIntensityAttr(1800.0)
        key.CreateAngleAttr(0.5)
        Cube("/World/Ground", sizes=4.0, positions=[0.0, 0.0, -0.055], scales=[1.0, 1.0, 0.025], colors=[0.45, 0.48, 0.50])
        Cube("/World/TargetCube", sizes=0.45, positions=[0.0, 0.0, 0.25], colors=[1.0, 0.18, 0.05])

        log("creating RtxCamera and CameraSensor")
        camera = RtxCamera("/World/Camera", tick_rate=0.0, positions=np.array([[1.8, -2.1, 1.15]]))
        ViewportManager.set_camera_view(camera.paths[0], eye=[1.8, -2.1, 1.15], target=[0.0, 0.0, 0.18])
        sensor = CameraSensor(camera, resolution=RESOLUTION, annotators=["rgb"])
        sensor.camera.set_focal_lengths(24.0)
        sensor.camera.set_clipping_ranges(0.01, 100.0)

        log("starting simulation/render loop")
        app_utils.play(commit=True)
        app = omni.kit.app.get_app()

        data = None
        info = {}
        for _ in range(40):
            app.update()

        for attempt in range(1, 61):
            rep.orchestrator.step(rt_subframes=2, delta_time=0.0)
            app.update()
            data, info = sensor.get_data("rgb")
            if data is not None:
                log(f"rgb available after attempt={attempt}")
                break
            if attempt % 10 == 0:
                log(f"rgb still None after attempt={attempt}")

        if data is None:
            raise RuntimeError("rgb annotator returned None after finite retries")

        array = data.numpy() if isinstance(data, wp.array) else np.asarray(data)
        log(f"rgb_type={type(data)}")
        log(f"rgb_shape={array.shape}")
        log(f"rgb_dtype={array.dtype}")
        log(f"rgb_min={array.min()}")
        log(f"rgb_max={array.max()}")
        log(f"rgb_all_zero={bool(np.all(array == 0))}")
        if array.size == 0 or np.all(array == 0):
            raise RuntimeError("rgb image is empty or all zero")

        Image.fromarray(np.clip(array, 0, 255).astype(np.uint8)).save(OUTPUT_PATH)
        log(f"image_path={OUTPUT_PATH.resolve()}")
        log(f"info_keys={sorted(info.keys())}")

        del sensor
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
