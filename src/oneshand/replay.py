"""Render a state replay of the pilot, without importing a simulator."""
from bisect import bisect_right
from math import cos, sin
from pathlib import Path
from shutil import copyfileobj, which
from subprocess import PIPE, Popen
from tempfile import TemporaryDirectory


def render_episode(rows: list[dict], output: Path, fps: int = 30):
    if fps < 1:
        raise ValueError("fps must be positive")
    if rows[0].get("task_name") != "force_tracking":
        raise ValueError("this replay renderer requires the force_tracking task")
    ffmpeg = which("ffmpeg")
    if ffmpeg is None:
        raise RuntimeError("MP4 replay requires ffmpeg on PATH")
    try:
        from PIL import Image, ImageDraw
    except ImportError as error:
        raise RuntimeError("install the bracketed replay extra to render video") from error

    states = [row for row in rows if row["kind"] in ("reset", "physics")]
    if len(states) < 2:
        raise ValueError("record contains no physics trajectory")
    times = [state["time_s"] for state in states]
    peak = max(1, *(row["truth"]["normal_force_n"] for row in states),
               *(row["signals"]["target_force_n"] for row in states))
    finger = rows[0]["finger"]
    width, height = 840, 460
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError(output)

    def frame(index):
        history = states[:index + 1]
        row = history[-1]
        state = row["truth"]
        image = Image.new("RGB", (width, height), "#eff2f5")
        draw = ImageDraw.Draw(image)
        draw.text((30, 22), f"OnesHand force tracking | {rows[0]['group']} | {rows[0]['backend']} state replay",
                  fill="#172a40")
        draw.text((30, 47), f"t = {row['time_s']:.3f} s    normal force = {state['normal_force_n']:.2f} N",
                  fill="#172a40")

        def point(x, z):
            return (118 + 3800 * x, 183 - 3800 * z)

        q, z = state["q_rad"], state["z_m"]
        length = finger["arm_m"]
        radius = 3800 * finger["radius_m"]
        pivot = point(0, 0)
        anchor = point(length * cos(q), -length * sin(q))
        x, y = point(length * cos(q) + z * sin(q), -length * sin(q) + z * cos(q))
        plane_y = point(0, -finger["radius_m"] - state["gap_m"])[1]
        draw.line(((330, plane_y), (745, plane_y)), fill="#576579", width=4)
        draw.line((pivot, anchor), fill="#416b94", width=12)
        draw.line((anchor, (x, y)), fill="#c65f31", width=4)
        draw.ellipse((x - radius, y - radius, x + radius, y + radius), outline="#c65f31", width=3)
        draw.ellipse((pivot[0] - 9, pivot[1] - 9, pivot[0] + 9, pivot[1] + 9), fill="#172a40")

        y0 = 425
        draw.line(((65, 329), (65, y0), (800, y0)), fill="#576579", width=1)
        draw.text((27, 329), f"{peak:.1f}", fill="#576579")
        draw.text((47, 417), "0", fill="#576579")
        draw.text((62, 435), "0", fill="#576579")
        draw.text((72, 306), "Measured (N)", fill="#c65f31")
        draw.text((181, 306), "Target (N)", fill="#416b94")
        draw.text((725, 435), f"{times[-1]:.2f} s", fill="#576579")
        for stream, key, color in (("signals", "target_force_n", "#416b94"),
                                   ("truth", "normal_force_n", "#c65f31")):
            samples = history[::max(1, rows[0]["physics_hz"] // 120)]
            if samples[-1] is not row:
                samples.append(row)
            curve = [(65 + 735 * s["time_s"] / times[-1],
                      y0 - 95 * s[stream][key] / peak) for s in samples]
            if len(curve) > 1:
                draw.line(curve, fill=color, width=2)
        return image.tobytes()

    with TemporaryDirectory(dir=output.parent) as temporary:
        target = Path(temporary) / "replay.mp4"
        args = [ffmpeg, "-nostdin", "-loglevel", "error", "-f", "rawvideo",
                "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", str(fps),
                "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", str(target)]
        with Popen(args, stdin=PIPE) as process:
            for number in range(int(times[-1] * fps) + 1):
                index = bisect_right(times, number / fps) - 1
                process.stdin.write(frame(index))
            process.stdin.close()
            if process.wait():
                raise RuntimeError("ffmpeg failed to render replay")
        # Copy into an exclusive destination, including on POSIX.
        with output.open("xb") as stream, target.open("rb") as encoded:
            copyfileobj(encoded, stream)
