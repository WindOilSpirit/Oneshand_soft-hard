import csv
import math
import shutil
import sys
from pathlib import Path


CSV_PATH = Path("results/rigid_pingpong_ball_fall.csv")
OUTPUT_DIR = Path("renders/pingpong_fall_2d")
FRAMES_DIR = OUTPUT_DIR / "frames"
VIDEO_PATH = OUTPUT_DIR / "pingpong_fall_2d.mp4"
GIF_PATH = OUTPUT_DIR / "pingpong_fall_2d.gif"
PREVIEW_PATH = OUTPUT_DIR / "preview.png"
BALL_RADIUS = 0.020
FPS = 30


def log(message):
    print(f"[VISUALIZE_PINGPONG_2D] {message}", flush=True)


def load_rows():
    with CSV_PATH.open(newline="") as csv_file:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(csv_file)]


def interpolate_rows(rows):
    dense = []
    for left, right in zip(rows[:-1], rows[1:]):
        step_delta = int(round(right["step"] - left["step"]))
        for offset in range(step_delta):
            alpha = offset / step_delta
            dense.append({key: left[key] + alpha * (right[key] - left[key]) for key in left})
    dense.append(rows[-1])
    return dense


def prepare_output_dir():
    if FRAMES_DIR.exists():
        shutil.rmtree(FRAMES_DIR)
    FRAMES_DIR.mkdir(parents=True, exist_ok=True)


def render_frame(row, frame_path, history):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    fig = plt.figure(figsize=(9.6, 5.4), dpi=100)
    ax = fig.add_axes([0.08, 0.13, 0.62, 0.78])
    plot_ax = fig.add_axes([0.76, 0.19, 0.18, 0.64])

    x = row["x"]
    z = row["z"]
    vx = row["vx"]
    vz = row["vz"]
    speed = math.sqrt(vx * vx + row["vy"] * row["vy"] + vz * vz)

    ax.set_facecolor("#f7f7f2")
    ax.add_patch(Rectangle((-0.20, -0.005), 0.40, 0.005, facecolor="#50545a", edgecolor="none"))
    ax.plot([p["x"] for p in history], [p["z"] for p in history], color="#2f6f9f", linewidth=1.5, alpha=0.8)
    ax.add_patch(Circle((x, z), BALL_RADIUS, facecolor="#ff8a2a", edgecolor="#202124", linewidth=1.2))
    ax.set_xlim(-0.10, 0.10)
    ax.set_ylim(0.0, 0.55)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x position (m)")
    ax.set_ylabel("z position (m)")
    ax.grid(True, color="#d6d8d2", linewidth=0.8)
    ax.set_title("Rigid ping-pong ball free fall")
    ax.text(
        -0.095,
        0.515,
        f"t={row['simulation_time']:.2f}s  z={z:.3f}m  speed={speed:.2f}m/s",
        fontsize=10,
        color="#202124",
    )

    plot_ax.set_facecolor("#ffffff")
    plot_ax.plot([p["simulation_time"] for p in history], [p["z"] for p in history], color="#b33a3a", linewidth=1.8)
    plot_ax.set_xlim(0.0, 6.0)
    plot_ax.set_ylim(0.0, 0.55)
    plot_ax.set_xlabel("time (s)")
    plot_ax.set_ylabel("z (m)")
    plot_ax.grid(True, color="#e2e2df", linewidth=0.8)
    plot_ax.set_title("Height")

    fig.savefig(frame_path)
    plt.close(fig)


def save_video(frame_paths):
    try:
        import imageio.v2 as imageio

        with imageio.get_writer(VIDEO_PATH, fps=FPS, codec="libx264", quality=8) as writer:
            for frame_path in frame_paths:
                writer.append_data(imageio.imread(frame_path))
        return VIDEO_PATH
    except Exception as exc:
        log(f"WARNING: failed to write mp4 video, writing gif instead: {exc}")
        from PIL import Image

        images = [Image.open(frame_path).convert("P", palette=Image.Palette.ADAPTIVE) for frame_path in frame_paths]
        images[0].save(
            GIF_PATH,
            save_all=True,
            append_images=images[1:],
            duration=int(1000 / FPS),
            loop=0,
            optimize=True,
        )
        for image in images:
            image.close()
        return GIF_PATH


def main():
    if not CSV_PATH.exists():
        log(f"missing CSV input: {CSV_PATH}")
        return 1

    prepare_output_dir()
    sampled_rows = load_rows()
    rows = interpolate_rows(sampled_rows)
    frame_paths = []
    history = []

    log(f"loaded_rows={len(sampled_rows)} interpolated_frames={len(rows)}")
    for index, row in enumerate(rows):
        history.append(row)
        frame_path = FRAMES_DIR / f"frame_{index:04d}.png"
        render_frame(row, frame_path, history)
        frame_paths.append(frame_path)

    shutil.copyfile(frame_paths[len(frame_paths) // 2], PREVIEW_PATH)
    animation_path = save_video(frame_paths)
    log(f"frames_dir={FRAMES_DIR.resolve()}")
    log(f"preview_path={PREVIEW_PATH.resolve()}")
    log(f"animation_path={animation_path.resolve()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
