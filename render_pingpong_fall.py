import csv
import hashlib
import sys
import traceback
from pathlib import Path


BALL_RADIUS = 0.020
BALL_MASS = 0.0027
INITIAL_POSITION = [0.0, 0.0, 0.50]
PHYSICS_SCENE_PATH = "/World/physicsScene"
BALL_PRIM_PATH = "/World/RigidPingPongBall"
PHYSICS_BALL_PRIM_PATH = "/World/RigidPingPongBallPhysics"
CAMERA_PRIM_PATH = "/World/RenderCamera"
DEBUG_TARGET_PATH = "/World/CameraDebugTarget"
EXPERIENCE_PATH = Path(__file__).with_name("minimal_rtx_camera.kit")
OUTPUT_DIR = Path("renders/pingpong_fall_camera_fixed")
CSV_PATH = Path("results/render_pingpong_fall_camera_fixed.csv")
VIDEO_PATH = Path("renders/pingpong_fall.mp4")
RESOLUTION_HW = (480, 640)
PHYSICS_DT = 1.0 / 60.0
TOTAL_STEPS = 360
CAPTURE_STEPS = [0, 10, 15, 16, 17, 20, 32, 60, 120, 240, 360]
FPS = 10
CAMERA_EYE = [0.70, -0.70, 0.35]
CAMERA_TARGET = [0.0, 0.0, 0.25]
WORLD_UP = [0.0, 0.0, 1.0]


def log(message):
    print(f"[RENDER_PINGPONG] {message}", flush=True)


def prepare_outputs():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    CSV_PATH.parent.mkdir(parents=True, exist_ok=True)
    if VIDEO_PATH.exists():
        VIDEO_PATH.unlink()


def array_to_numpy(array):
    import numpy as np

    if hasattr(array, "numpy"):
        return array.numpy()
    return np.asarray(array)


def save_video(frame_paths):
    import imageio.v2 as imageio

    with imageio.get_writer(VIDEO_PATH, fps=FPS, codec="libx264", quality=8) as writer:
        for frame_path in frame_paths:
            writer.append_data(imageio.imread(frame_path))


def normalize(vec):
    import math

    length = math.sqrt(sum(float(x) * float(x) for x in vec))
    if length == 0:
        raise ValueError("cannot normalize zero vector")
    return [float(x) / length for x in vec]


def dot(a, b):
    return sum(float(x) * float(y) for x, y in zip(a, b))


def image_stats(image):
    import numpy as np

    return {
        "shape": tuple(image.shape),
        "dtype": str(image.dtype),
        "min": int(image.min()),
        "max": int(image.max()),
        "mean": float(image.mean()),
        "std": float(image.std()),
        "sha256": hashlib.sha256(image.tobytes()).hexdigest(),
        "all_zero": bool(np.all(image == 0)),
    }


def count_red_pixels(image):
    import numpy as np

    mask = (image[:, :, 0] > 170) & (image[:, :, 1] < 120) & (image[:, :, 2] < 120)
    return int(np.count_nonzero(mask))


def bind_preview_material(stage, prim, name, rgb, roughness=0.45):
    from pxr import Sdf, UsdShade

    material_path = f"/World/Looks/{name}"
    material = UsdShade.Material.Define(stage, material_path)
    shader = UsdShade.Shader.Define(stage, f"{material_path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(rgb)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI(prim).Bind(material)


def render_tick(app, rep, sensor, ticks=1):
    data = None
    info = {}
    for _ in range(ticks):
        rep.orchestrator.step(rt_subframes=2, delta_time=0.0)
        app.update()
        data, info = sensor.get_data("rgb")
    return data, info


def get_world_matrix(prim):
    from pxr import UsdGeom

    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)


def get_world_position(prim):
    matrix = get_world_matrix(prim)
    t = matrix.ExtractTranslation()
    return [float(t[0]), float(t[1]), float(t[2])]


def camera_forward_from_matrix(matrix):
    forward = matrix.TransformDir((0.0, 0.0, -1.0))
    return normalize([forward[0], forward[1], forward[2]])


def get_render_product_binding(stage, sensor):
    render_product_path = getattr(sensor, "_hydra_texture").path
    render_product_prim = stage.GetPrimAtPath(render_product_path)
    targets = []
    if render_product_prim and render_product_prim.IsValid():
        rel = render_product_prim.GetRelationship("camera")
        if rel:
            targets = [str(path) for path in rel.GetTargets()]
    return render_product_path, targets


def set_prim_visibility(prim, visibility):
    from pxr import UsdGeom

    UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(visibility)


def main():
    simulation_app = None
    close_completed = False

    try:
        prepare_outputs()

        log("creating SimulationApp with RTX realtime rendering")
        from isaacsim import SimulationApp

        simulation_app = SimulationApp(
            {
                "headless": True,
                "renderer": "RayTracedLighting",
                "physics_gpu": 0,
                "width": RESOLUTION_HW[1],
                "height": RESOLUTION_HW[0],
            },
            experience=str(EXPERIENCE_PATH),
        )
        log("SimulationApp created")

        import carb.settings
        import numpy as np
        import omni.kit.app
        import omni.replicator.core as rep
        import omni.timeline
        from PIL import Image
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicSphere
        from isaacsim.core.experimental.objects import Cube
        import isaacsim.core.experimental.utils.app as app_utils
        import isaacsim.core.experimental.utils.stage as stage_utils
        from isaacsim.core.rendering_manager import ViewportManager
        from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
        from pxr import Gf, UsdGeom, UsdLux

        settings = carb.settings.get_settings()
        settings.set("/rtx/rendermode", "RayTracedLighting")

        World.clear_instance()
        stage_utils.create_new_stage()
        stage_utils.define_prim("/World", "Xform")
        stage = stage_utils.get_current_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.Xform.Define(stage, "/World/Looks")

        log(f"creating PhysxScene at {PHYSICS_SCENE_PATH}")
        physx_scene = PhysxScene(PHYSICS_SCENE_PATH)
        physx_scene.set_dt(PHYSICS_DT)
        physx_scene.set_broadphase_type("GPU")
        physx_scene.set_enabled_gpu_dynamics(True)

        log("configuring SimulationManager for cuda:0 GPU dynamics")
        SimulationManager.set_device("cuda:0")
        SimulationManager.set_physics_sim_device("cuda:0")
        SimulationManager.set_broadphase_type("GPU", physics_scene=PHYSICS_SCENE_PATH)
        SimulationManager.enable_gpu_dynamics(True, physics_scene=PHYSICS_SCENE_PATH)
        SimulationManager.set_default_physics_scene(PHYSICS_SCENE_PATH)

        log("creating World and lit scene")
        world = World(stage_units_in_meters=1.0, physics_dt=PHYSICS_DT, rendering_dt=PHYSICS_DT)
        stage = world.stage
        world.scene.add_default_ground_plane()

        Cube("/World/VisualGround", sizes=4.0, positions=[0.0, 0.0, -0.055], scales=[1.0, 1.0, 0.025], colors=[0.35, 0.37, 0.38])
        bind_preview_material(stage, stage.GetPrimAtPath("/World/VisualGround"), "GroundGray", (0.35, 0.37, 0.38))

        dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
        dome.CreateIntensityAttr(750.0)
        key = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
        key.CreateIntensityAttr(2500.0)
        key.CreateAngleAttr(0.5)

        log(f"creating dynamic physics sphere radius={BALL_RADIUS} mass={BALL_MASS}")
        ball = world.scene.add(
            DynamicSphere(
                prim_path=PHYSICS_BALL_PRIM_PATH,
                name="rigid_pingpong_ball_physics",
                position=np.array(INITIAL_POSITION, dtype=float),
                radius=BALL_RADIUS,
                color=np.array([1.0, 0.02, 0.0]),
                mass=BALL_MASS,
            )
        )
        set_prim_visibility(stage.GetPrimAtPath(PHYSICS_BALL_PRIM_PATH), "invisible")

        log(f"creating render sphere at {BALL_PRIM_PATH}")
        render_ball = UsdGeom.Sphere.Define(stage, BALL_PRIM_PATH)
        render_ball.CreateRadiusAttr(BALL_RADIUS)
        render_ball.AddTranslateOp().Set(Gf.Vec3d(*INITIAL_POSITION))
        bind_preview_material(stage, render_ball.GetPrim(), "BallRed", (1.0, 0.02, 0.0))

        log("resetting world")
        world.reset()

        SimulationManager.set_device("cuda:0")
        SimulationManager.set_physics_sim_device("cuda:0")
        SimulationManager.set_broadphase_type("GPU", physics_scene=PHYSICS_SCENE_PATH)
        SimulationManager.enable_gpu_dynamics(True, physics_scene=PHYSICS_SCENE_PATH)

        physics_device = SimulationManager.get_physics_sim_device()
        gpu_dynamics = SimulationManager.is_gpu_dynamics_enabled(physics_scene=PHYSICS_SCENE_PATH)
        broadphase = SimulationManager.get_broadphase_type(physics_scene=PHYSICS_SCENE_PATH)
        log(f"physics_device={physics_device}")
        log(f"gpu_dynamics={gpu_dynamics}")
        log(f"broadphase={broadphase}")
        if physics_device != "cuda:0" or not gpu_dynamics or broadphase != "GPU":
            raise RuntimeError(
                f"GPU physics not configured: device={physics_device}, gpu_dynamics={gpu_dynamics}, broadphase={broadphase}"
            )

        log("creating RtxCamera and CameraSensor after physics reset")
        camera = RtxCamera(CAMERA_PRIM_PATH, tick_rate=0.0, positions=np.array([CAMERA_EYE], dtype=float))
        requested_view_matrix = Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(*CAMERA_EYE),
            Gf.Vec3d(*CAMERA_TARGET),
            Gf.Vec3d(*WORLD_UP),
        )
        requested_camera_world_matrix = requested_view_matrix.GetInverse()
        log(f"requested_setlookat_camera_world_matrix={requested_camera_world_matrix}")
        ViewportManager.set_camera_view(CAMERA_PRIM_PATH, eye=CAMERA_EYE, target=CAMERA_TARGET)
        camera_prim = stage.GetPrimAtPath(CAMERA_PRIM_PATH)
        camera_schema = UsdGeom.Camera(camera_prim)
        camera_schema.GetFocalLengthAttr().Set(24.0)
        camera_schema.GetClippingRangeAttr().Set((0.01, 10.0))
        camera_world_matrix = get_world_matrix(camera_prim)
        sensor = CameraSensor(camera, resolution=RESOLUTION_HW, annotators=["rgb"])

        render_product_path, render_product_targets = get_render_product_binding(stage, sensor)
        camera_position = get_world_position(camera_prim)
        camera_forward = camera_forward_from_matrix(camera_world_matrix)
        direction_to_target = normalize([CAMERA_TARGET[i] - camera_position[i] for i in range(3)])
        forward_dot = dot(camera_forward, direction_to_target)
        log(f"stage_meters_per_unit={UsdGeom.GetStageMetersPerUnit(stage)}")
        log(f"camera_prim_paths={[str(prim.GetPath()) for prim in stage.Traverse() if prim.GetTypeName() == 'Camera']}")
        log(f"ball_prim_path={BALL_PRIM_PATH}")
        log(f"physics_ball_prim_path={PHYSICS_BALL_PRIM_PATH}")
        log(f"ball_initial_world_position={INITIAL_POSITION}")
        log(f"ball_current_world_position={[float(x) for x in ball.get_world_pose()[0]]}")
        log(f"camera_world_position={camera_position}")
        log(f"camera_world_rotation_matrix={camera_world_matrix.ExtractRotationMatrix()}")
        log(f"camera_clipping_range={camera_schema.GetClippingRangeAttr().Get()}")
        log(f"camera_focal_length={camera_schema.GetFocalLengthAttr().Get()}")
        log(f"camera_horizontal_aperture={camera_schema.GetHorizontalApertureAttr().Get()}")
        log(f"camera_vertical_aperture={camera_schema.GetVerticalApertureAttr().Get()}")
        log(f"render_product_path={render_product_path}")
        log(f"render_product_bound_camera_paths={render_product_targets}")
        log(f"camera_forward={camera_forward}")
        log(f"direction_to_target={direction_to_target}")
        log(f"forward_target_dot={forward_dot}")
        if CAMERA_PRIM_PATH not in render_product_targets:
            raise RuntimeError(f"Render Product is not bound to target camera: {render_product_targets}")
        if forward_dot <= 0.95:
            raise RuntimeError(f"camera forward dot target is too low: {forward_dot}")

        timeline = omni.timeline.get_timeline_interface()
        app_utils.play(commit=True)

        app = omni.kit.app.get_app()
        log("warming up RTX camera")
        for _ in range(50):
            render_tick(app, rep, sensor, ticks=1)
        world.play()
        log(f"world_is_playing_after_warmup={world.is_playing()}")

        frame_paths = []
        csv_rows = []
        first_rgb_stats_logged = False

        def capture_frame(frame_index, step):
            nonlocal first_rgb_stats_logged
            position = [float(x) for x in ball.get_world_pose()[0]]
            UsdGeom.XformCommonAPI(stage.GetPrimAtPath(BALL_PRIM_PATH)).SetTranslate(Gf.Vec3d(*position))
            app.update()
            data = None
            for attempt in range(1, 31):
                rep.orchestrator.step(rt_subframes=2, delta_time=0.0)
                app.update()
                data, _info = sensor.get_data("rgb")
                if data is not None:
                    break
            if data is None:
                raise RuntimeError(f"camera returned no rgb data at step {step}")

            image = array_to_numpy(data)
            if image.dtype != np.uint8:
                image = np.clip(image, 0, 255).astype(np.uint8)
            if image.shape[-1] == 4:
                image = image[:, :, :3]

            image_min = int(image.min())
            image_max = int(image.max())
            image_all_zero = bool(np.all(image == 0))
            stats = image_stats(image)
            red_pixels = count_red_pixels(image)
            if not first_rgb_stats_logged:
                log(f"rgb_type={type(data)}")
                log(f"rgb_shape={image.shape}")
                log(f"rgb_dtype={image.dtype}")
                log(f"rgb_min={image_min}")
                log(f"rgb_max={image_max}")
                log(f"rgb_all_zero={image_all_zero}")
                first_rgb_stats_logged = True

            frame_path = OUTPUT_DIR / f"frame_{frame_index:04d}.png"
            Image.fromarray(image).save(frame_path)
            simulation_time = step * PHYSICS_DT
            frame_paths.append(frame_path)
            csv_rows.append(
                {
                    "step": step,
                    "simulation_time": f"{simulation_time:.9f}",
                    "ball_x": f"{position[0]:.9f}",
                    "ball_y": f"{position[1]:.9f}",
                    "ball_z": f"{position[2]:.9f}",
                    "image_path": str(frame_path),
                    "sha256": stats["sha256"],
                    "red_pixels": red_pixels,
                }
            )
            log(
                "saved "
                f"{frame_path} step={step} t={simulation_time:.6f} "
                f"ball_z={position[2]:.6f} shape={stats['shape']} dtype={stats['dtype']} "
                f"min={stats['min']} max={stats['max']} mean={stats['mean']:.3f} std={stats['std']:.3f} "
                f"sha256={stats['sha256']} all_zero={image_all_zero} red_pixels={red_pixels}"
            )
            if image_all_zero:
                raise RuntimeError(f"captured all-zero image at step {step}")
            world.play()

        log("running simulation and capturing representative frames")
        frame_index = 0
        capture_frame(frame_index, 0)
        frame_index += 1

        capture_set = set(CAPTURE_STEPS)
        for step in range(1, TOTAL_STEPS + 1):
            if not world.is_playing():
                world.play()
            world.step(render=False, update_fabric=True)
            if step in capture_set:
                capture_frame(frame_index, step)
                frame_index += 1

        if not frame_paths:
            raise RuntimeError("no frames were captured")

        with CSV_PATH.open("w", newline="") as csv_file:
            writer = csv.DictWriter(
                csv_file,
                fieldnames=["step", "simulation_time", "ball_x", "ball_y", "ball_z", "image_path", "sha256", "red_pixels"],
            )
            writer.writeheader()
            writer.writerows(csv_rows)

        log(f"csv_path={CSV_PATH.resolve()}")
        log(f"captured_frames={len(frame_paths)}")

        try:
            save_video(frame_paths)
            log(f"video_path={VIDEO_PATH.resolve()}")
        except Exception as video_exc:
            log(f"WARNING: failed to write mp4 video: {video_exc}")

        timeline.stop()
        timeline.commit()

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
