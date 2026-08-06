import csv
import hashlib
import math
import sys
import traceback
from pathlib import Path


BALL_RADIUS = 0.020
BALL_MASS = 0.0027
BALL_PRIM_PATH = "/World/RigidPingPongBall"
CAMERA_PRIM_PATH = "/World/RenderCamera"
DEBUG_TARGET_PATH = "/World/CameraDebugTarget"
PHYSICS_SCENE_PATH = "/World/physicsScene"
RESOLUTION_HW = (480, 640)
PHYSICS_DT = 1.0 / 60.0
CAMERA_EYE = [0.70, -0.70, 0.35]
CAMERA_TARGET = [0.0, 0.0, 0.25]
WORLD_UP = [0.0, 0.0, 1.0]
EXPERIENCE_PATH = Path(__file__).with_name("minimal_rtx_camera.kit")
STAGE_A_PATH = Path("renders/debug_camera_target.png")
STAGE_B_PATH = Path("renders/debug_camera_ball.png")
STAGE_C_DIR = Path("renders/pingpong_fall_camera_fixed")
STAGE_C_CSV = Path("results/render_pingpong_fall_camera_fixed.csv")
CAPTURE_STEPS = [0, 10, 15, 16, 17, 20, 32, 60, 120]


def log(message):
    print(f"[CAMERA_DEBUG] {message}", flush=True)


def as_list(value):
    return [float(x) for x in value]


def normalize(vec):
    length = math.sqrt(sum(float(x) * float(x) for x in vec))
    if length == 0:
        raise ValueError("cannot normalize zero vector")
    return [float(x) / length for x in vec]


def dot(a, b):
    return sum(float(x) * float(y) for x, y in zip(a, b))


def array_to_numpy(array):
    import numpy as np

    if hasattr(array, "numpy"):
        return array.numpy()
    return np.asarray(array)


def image_stats(image):
    import numpy as np

    data = image.tobytes()
    return {
        "shape": tuple(image.shape),
        "dtype": str(image.dtype),
        "min": int(image.min()),
        "max": int(image.max()),
        "mean": float(image.mean()),
        "std": float(image.std()),
        "sha256": hashlib.sha256(data).hexdigest(),
        "all_zero": bool(np.all(image == 0)),
    }


def count_color_pixels(image, color_name):
    import numpy as np

    if color_name == "magenta":
        mask = (image[:, :, 0] > 180) & (image[:, :, 1] < 90) & (image[:, :, 2] > 180)
    elif color_name == "red":
        mask = (image[:, :, 0] > 170) & (image[:, :, 1] < 120) & (image[:, :, 2] < 120)
    else:
        raise ValueError(color_name)
    return int(np.count_nonzero(mask))


def set_display_color(prim, rgb):
    from pxr import UsdGeom, Vt

    imageable = UsdGeom.Gprim(prim)
    if imageable:
        primvar = imageable.CreateDisplayColorPrimvar(UsdGeom.Tokens.constant)
        primvar.Set(Vt.Vec3fArray([rgb]))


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


def set_camera_look_at(stage):
    from pxr import Gf, UsdGeom

    camera_prim = stage.GetPrimAtPath(CAMERA_PRIM_PATH)
    view_matrix = Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(*CAMERA_EYE),
        Gf.Vec3d(*CAMERA_TARGET),
        Gf.Vec3d(*WORLD_UP),
    )
    camera_world_matrix = view_matrix.GetInverse()
    xformable = UsdGeom.Xformable(camera_prim)
    xformable.ClearXformOpOrder()
    xformable.AddTransformOp().Set(camera_world_matrix)
    return camera_world_matrix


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


def log_scene_diagnostics(stage, ball, camera_world_matrix, sensor):
    from pxr import UsdGeom

    meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
    camera_paths = [str(prim.GetPath()) for prim in stage.Traverse() if prim.GetTypeName() == "Camera"]
    render_product_path, render_product_targets = get_render_product_binding(stage, sensor)
    camera_prim = stage.GetPrimAtPath(CAMERA_PRIM_PATH)
    camera_schema = UsdGeom.Camera(camera_prim)
    camera_position = get_world_position(camera_prim)
    camera_forward = camera_forward_from_matrix(camera_world_matrix)
    target_direction = normalize([CAMERA_TARGET[i] - camera_position[i] for i in range(3)])
    forward_dot = dot(camera_forward, target_direction)
    clipping = camera_schema.GetClippingRangeAttr().Get()
    focal = camera_schema.GetFocalLengthAttr().Get()
    h_aperture = camera_schema.GetHorizontalApertureAttr().Get()
    v_aperture = camera_schema.GetVerticalApertureAttr().Get()

    log(f"stage_meters_per_unit={meters_per_unit}")
    log(f"camera_prim_paths={camera_paths}")
    log(f"ball_prim_path={BALL_PRIM_PATH}")
    log(f"ball_initial_world_position={[0.0, 0.0, 0.5]}")
    log(f"ball_current_world_position={as_list(ball.get_world_pose()[0]) if ball is not None else None}")
    log(f"camera_world_position={camera_position}")
    log(f"camera_world_rotation_matrix={camera_world_matrix.ExtractRotationMatrix()}")
    log(f"camera_clipping_range={clipping}")
    log(f"camera_focal_length={focal}")
    log(f"camera_horizontal_aperture={h_aperture}")
    log(f"camera_vertical_aperture={v_aperture}")
    log(f"render_product_path={render_product_path}")
    log(f"render_product_bound_camera_paths={render_product_targets}")
    log(f"camera_forward={camera_forward}")
    log(f"direction_to_target={target_direction}")
    log(f"forward_target_dot={forward_dot}")
    if str(CAMERA_PRIM_PATH) not in render_product_targets:
        raise RuntimeError(f"Render Product is not bound to target camera: {render_product_targets}")
    if forward_dot <= 0.95:
        raise RuntimeError(f"camera forward dot target is too low: {forward_dot}")
    return camera_position, camera_forward, forward_dot, render_product_path, render_product_targets


def check_ball_visibility(stage, ball):
    from pxr import Usd, UsdGeom

    ball_prim = stage.GetPrimAtPath(BALL_PRIM_PATH)
    parent_hidden = False
    parent = ball_prim.GetParent() if ball_prim.IsValid() else Usd.Prim()
    while parent and parent.IsValid():
        imageable = UsdGeom.Imageable(parent)
        if imageable and imageable.ComputeVisibility() == UsdGeom.Tokens.invisible:
            parent_hidden = True
            break
        parent = parent.GetParent()

    sphere = UsdGeom.Sphere(ball_prim)
    radius = sphere.GetRadiusAttr().Get() if sphere else None
    scale = get_world_matrix(ball_prim).ExtractRotationMatrix().GetRow(0) if ball_prim.IsValid() else None
    visibility = UsdGeom.Imageable(ball_prim).ComputeVisibility() if ball_prim.IsValid() else None
    renderable = ball_prim.GetTypeName() in {"Sphere", "Mesh"}
    ball_position = as_list(ball.get_world_pose()[0]) if ball is not None else None

    log(f"ball_exists_valid={ball_prim.IsValid()}")
    log(f"ball_type_name={ball_prim.GetTypeName() if ball_prim.IsValid() else None}")
    log(f"ball_visibility={visibility}")
    log(f"ball_parent_hidden={parent_hidden}")
    log(f"ball_radius={radius}")
    log(f"ball_world_position={ball_position}")
    log(f"ball_scale_row0={scale}")
    log(f"ball_renderable_sphere_or_mesh={renderable}")
    if not ball_prim.IsValid() or visibility == UsdGeom.Tokens.invisible or parent_hidden:
        raise RuntimeError("ball prim is hidden or invalid")
    if abs(float(radius) - BALL_RADIUS) > 1e-7:
        raise RuntimeError(f"ball radius mismatch: {radius}")
    if not renderable:
        raise RuntimeError(f"ball prim is not renderable geometry: {ball_prim.GetTypeName()}")


def render_tick(app, rep, sensor, *, ticks=1):
    data = None
    info = {}
    for _ in range(ticks):
        rep.orchestrator.step(rt_subframes=2, delta_time=0.0)
        app.update()
        data, info = sensor.get_data("rgb")
    return data, info


def save_rgb(path, data):
    import numpy as np
    from PIL import Image

    if data is None:
        raise RuntimeError(f"no rgb data for {path}")
    image = array_to_numpy(data)
    if image.dtype != np.uint8:
        image = np.clip(image, 0, 255).astype(np.uint8)
    if image.shape[-1] == 4:
        image = image[:, :, :3]
    Image.fromarray(image).save(path)
    stats = image_stats(image)
    log(
        f"image_stats path={path} shape={stats['shape']} dtype={stats['dtype']} "
        f"min={stats['min']} max={stats['max']} mean={stats['mean']:.3f} "
        f"std={stats['std']:.3f} sha256={stats['sha256']} all_zero={stats['all_zero']}"
    )
    if stats["all_zero"]:
        raise RuntimeError(f"image is all zero: {path}")
    return image, stats


def create_static_scene(stage):
    from isaacsim.core.experimental.objects import Cube
    from pxr import UsdGeom, UsdLux

    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/Looks")
    Cube("/World/Ground", sizes=4.0, positions=[0.0, 0.0, -0.055], scales=[1.0, 1.0, 0.025], colors=[0.35, 0.37, 0.38])
    Cube(DEBUG_TARGET_PATH, sizes=0.15, positions=[0.0, 0.0, 0.25], colors=[1.0, 0.0, 1.0])
    bind_preview_material(stage, stage.GetPrimAtPath("/World/Ground"), "GroundGray", (0.35, 0.37, 0.38))
    bind_preview_material(stage, stage.GetPrimAtPath(DEBUG_TARGET_PATH), "DebugMagenta", (1.0, 0.0, 1.0))

    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(750.0)
    key = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
    key.CreateIntensityAttr(2500.0)
    key.CreateAngleAttr(0.5)


def create_sensor(stage, RtxCamera, CameraSensor):
    import numpy as np
    from isaacsim.core.rendering_manager import ViewportManager
    from pxr import UsdGeom

    camera = RtxCamera(CAMERA_PRIM_PATH, tick_rate=0.0, positions=np.array([CAMERA_EYE], dtype=float))
    ViewportManager.set_camera_view(CAMERA_PRIM_PATH, eye=CAMERA_EYE, target=CAMERA_TARGET)
    camera_world_matrix = get_world_matrix(stage.GetPrimAtPath(CAMERA_PRIM_PATH))
    camera_schema = UsdGeom.Camera(stage.GetPrimAtPath(CAMERA_PRIM_PATH))
    camera_schema.GetClippingRangeAttr().Set((0.01, 10.0))
    camera_schema.GetFocalLengthAttr().Set(24.0)
    sensor = CameraSensor(camera, resolution=RESOLUTION_HW, annotators=["rgb"])
    return camera, sensor, camera_world_matrix


def main():
    simulation_app = None
    close_completed = False
    try:
        from isaacsim import SimulationApp

        log("creating SimulationApp headless=True renderer=RayTracedLighting")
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
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicSphere
        import isaacsim.core.experimental.utils.app as app_utils
        import isaacsim.core.experimental.utils.stage as stage_utils
        from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
        from pxr import UsdGeom

        settings = carb.settings.get_settings()
        settings.set("/rtx/rendermode", "RayTracedLighting")
        STAGE_A_PATH.parent.mkdir(parents=True, exist_ok=True)
        STAGE_C_DIR.mkdir(parents=True, exist_ok=True)
        STAGE_C_CSV.parent.mkdir(parents=True, exist_ok=True)
        app = omni.kit.app.get_app()

        # Stage A: static camera target only.
        World.clear_instance()
        stage_utils.create_new_stage()
        stage_utils.define_prim("/World", "Xform")
        stage = stage_utils.get_current_stage()
        from pxr import UsdGeom as _UsdGeom
        _UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        create_static_scene(stage)
        _camera, sensor, camera_world_matrix = create_sensor(stage, RtxCamera, CameraSensor)
        log_scene_diagnostics(stage, None, camera_world_matrix, sensor)
        timeline = omni.timeline.get_timeline_interface()
        app_utils.play(commit=True)
        for _ in range(50):
            render_tick(app, rep, sensor, ticks=1)
        data, _ = render_tick(app, rep, sensor, ticks=2)
        image_a, stats_a = save_rgb(STAGE_A_PATH, data)
        magenta_pixels = count_color_pixels(image_a, "magenta")
        log(f"stage_a_magenta_pixel_count={magenta_pixels}")
        if magenta_pixels < 100:
            raise RuntimeError("Stage A failed: magenta debug cube is not visible")
        log("Stage A passed")

        # Stage B: add visible red ping-pong sphere.
        ball_debug = UsdGeom.Sphere.Define(stage, BALL_PRIM_PATH)
        ball_debug.CreateRadiusAttr(BALL_RADIUS)
        ball_debug.AddTranslateOp().Set((0.0, 0.0, 0.50))
        set_display_color(ball_debug.GetPrim(), (1.0, 0.02, 0.0))
        bind_preview_material(stage, ball_debug.GetPrim(), "BallRed", (1.0, 0.02, 0.0))
        for _ in range(6):
            render_tick(app, rep, sensor, ticks=1)
        data, _ = render_tick(app, rep, sensor, ticks=2)
        image_b, stats_b = save_rgb(STAGE_B_PATH, data)
        magenta_pixels_b = count_color_pixels(image_b, "magenta")
        red_pixels_b = count_color_pixels(image_b, "red")
        log(f"stage_b_magenta_pixel_count={magenta_pixels_b}")
        log(f"stage_b_red_pixel_count={red_pixels_b}")
        if magenta_pixels_b < 100 or red_pixels_b < 20:
            raise RuntimeError("Stage B failed: debug cube and red ball are not both visible")
        log("Stage B passed")

        # Stage C: rebuild with physics ball, no debug target.
        timeline.stop()
        timeline.commit()
        World.clear_instance()
        stage_utils.create_new_stage()
        stage = stage_utils.get_current_stage()
        _UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        world = World(stage_units_in_meters=1.0, physics_dt=PHYSICS_DT, rendering_dt=PHYSICS_DT)
        stage = world.stage
        physx_scene = PhysxScene(PHYSICS_SCENE_PATH)
        physx_scene.set_dt(PHYSICS_DT)
        physx_scene.set_broadphase_type("GPU")
        physx_scene.set_enabled_gpu_dynamics(True)
        SimulationManager.set_device("cuda:0")
        SimulationManager.set_physics_sim_device("cuda:0")
        SimulationManager.set_broadphase_type("GPU", physics_scene=PHYSICS_SCENE_PATH)
        SimulationManager.enable_gpu_dynamics(True, physics_scene=PHYSICS_SCENE_PATH)
        SimulationManager.set_default_physics_scene(PHYSICS_SCENE_PATH)
        world.scene.add_default_ground_plane()
        create_static_scene(stage)
        debug_prim = stage.GetPrimAtPath(DEBUG_TARGET_PATH)
        if debug_prim.IsValid():
            stage.RemovePrim(DEBUG_TARGET_PATH)
        ball = world.scene.add(
            DynamicSphere(
                prim_path=BALL_PRIM_PATH,
                name="rigid_pingpong_ball",
                position=np.array([0.0, 0.0, 0.50], dtype=float),
                radius=BALL_RADIUS,
                color=np.array([1.0, 0.02, 0.0]),
                mass=BALL_MASS,
            )
        )
        set_display_color(stage.GetPrimAtPath(BALL_PRIM_PATH), (1.0, 0.02, 0.0))
        bind_preview_material(stage, stage.GetPrimAtPath(BALL_PRIM_PATH), "BallRed", (1.0, 0.02, 0.0))
        _camera, sensor, camera_world_matrix = create_sensor(stage, RtxCamera, CameraSensor)
        world.reset()
        SimulationManager.set_device("cuda:0")
        SimulationManager.set_physics_sim_device("cuda:0")
        SimulationManager.set_broadphase_type("GPU", physics_scene=PHYSICS_SCENE_PATH)
        SimulationManager.enable_gpu_dynamics(True, physics_scene=PHYSICS_SCENE_PATH)
        check_ball_visibility(stage, ball)
        camera_position, camera_forward, forward_dot, render_product_path, render_product_targets = log_scene_diagnostics(
            stage, ball, camera_world_matrix, sensor
        )
        timeline.play()
        timeline.commit()
        for _ in range(50):
            render_tick(app, rep, sensor, ticks=1)
        world.play()

        rows = []
        shas = []
        frame_index = 0
        for step in range(0, max(CAPTURE_STEPS) + 1):
            if step > 0:
                if not world.is_playing():
                    world.play()
                world.step(render=True, update_fabric=True)
                render_tick(app, rep, sensor, ticks=1)
            if step in CAPTURE_STEPS:
                data, _ = render_tick(app, rep, sensor, ticks=2)
                frame_path = STAGE_C_DIR / f"frame_{frame_index:04d}.png"
                image, stats = save_rgb(frame_path, data)
                red_pixels = count_color_pixels(image, "red")
                pos = as_list(ball.get_world_pose()[0])
                shas.append(stats["sha256"])
                rows.append(
                    {
                        "step": step,
                        "simulation_time": f"{step * PHYSICS_DT:.9f}",
                        "ball_x": f"{pos[0]:.9f}",
                        "ball_y": f"{pos[1]:.9f}",
                        "ball_z": f"{pos[2]:.9f}",
                        "image_path": str(frame_path),
                        "sha256": stats["sha256"],
                        "red_pixels": red_pixels,
                    }
                )
                log(f"stage_c_frame={frame_path} step={step} ball_z={pos[2]:.9f} red_pixels={red_pixels}")
                frame_index += 1

        with STAGE_C_CSV.open("w", newline="") as f:
            writer = csv.DictWriter(
                f,
                fieldnames=["step", "simulation_time", "ball_x", "ball_y", "ball_z", "image_path", "sha256", "red_pixels"],
            )
            writer.writeheader()
            writer.writerows(rows)
        log(f"stage_c_csv_path={STAGE_C_CSV.resolve()}")
        log(f"stage_c_unique_sha256_count={len(set(shas))}")
        if len(set(shas)) <= 1:
            raise RuntimeError("Stage C failed: all frame SHA256 values are identical")
        if max(row["red_pixels"] for row in rows) < 10:
            raise RuntimeError("Stage C failed: red ball was not visible in any captured frame")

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
