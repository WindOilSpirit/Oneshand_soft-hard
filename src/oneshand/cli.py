"""Command line for the first experiment and its offline tools."""
import argparse
from dataclasses import asdict
from hashlib import sha256
from importlib.metadata import PackageNotFoundError, version
import json
from pathlib import Path

from . import __version__
from .core import Environment, run_episode
from .finger import DATA, AnalyticFinger, Finger
from .force_tracking import GROUPS, METRICS, ForceTracking, ScriptController
from .recording import EpisodeLog, evaluate, read_episode


def read_config(path, default):
    with (path or DATA / default).open(encoding="utf-8") as stream:
        return json.load(stream)


def run(args):
    config = read_config(args.task_config, "force_tracking.json")
    finger = Finger(**read_config(None, "finger.json"))
    variant, fields = GROUPS[args.group]
    task = ForceTracking(config, fields)
    controller = ScriptController(finger.arm_m, args.controller, args.update_every,
                                  **config.get("reference_controller", {}))
    scenario = None if args.gap_m is None else {"gap_m": args.gap_m}
    asset = finger.asset(variant)
    metadata = {
        "package_version": __version__, "task_name": "force_tracking",
        "task": config, "finger": asdict(finger), "group": args.group,
        "variant": variant, "observation_fields": [*fields, "target_force_n"],
        "backend": args.backend, "physics_hz": config["physics_hz"],
        "control_hz": config["control_hz"], "controller": args.controller,
        "update_every": args.update_every,
        "asset": {"name": asset.name, "sha256": sha256(asset.read_bytes()).hexdigest()},
        "channels": {name: asdict(channel) for name, channel in finger.channels.items()},
    }
    if args.backend == "isaac":
        from .isaac_backend import IsaacFinger
        backend = IsaacFinger
        try:
            metadata["isaac_distribution"] = version("isaacsim")
        except PackageNotFoundError:
            metadata["isaac_distribution"] = None
    else:
        backend = AnalyticFinger

    with EpisodeLog(args.output, metadata) as log:
        simulator = backend(finger, variant, config["physics_hz"])
        try:
            env = Environment(simulator, task, config["control_hz"],
                              config["control_steps"], log.write)
            run_episode(env, controller, args.seed, scenario)
        finally:
            simulator.close()
    print(json.dumps(evaluate(read_episode(args.output), METRICS, METRICS), indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    runner = sub.add_parser("run", help="execute one force tracking episode")
    runner.add_argument("--backend", choices=("analytic", "isaac"), required=True)
    runner.add_argument("--group", choices=tuple(GROUPS), required=True)
    runner.add_argument("--output", type=Path, required=True)
    runner.add_argument("--seed", type=int, default=0)
    runner.add_argument("--gap-m", type=float)
    runner.add_argument("--task-config", type=Path)
    runner.add_argument("--controller", choices=("reference", "zero", "sweep"), default="reference")
    runner.add_argument("--update-every", type=int, default=1)
    metrics = sub.add_parser("metrics", help="recalculate selected metrics from an episode")
    metrics.add_argument("episode", type=Path)
    metrics.add_argument("--metric", action="append", choices=tuple(METRICS))
    replay = sub.add_parser("replay", help="render a schematic state replay as MP4")
    replay.add_argument("episode", type=Path)
    replay.add_argument("--output", type=Path, required=True)
    replay.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()
    try:
        if args.command == "run":
            run(args)
        elif args.command == "metrics":
            print(json.dumps(evaluate(read_episode(args.episode), METRICS, args.metric or METRICS),
                             indent=2))
        else:
            from .replay import render_episode
            render_episode(read_episode(args.episode), args.output, args.fps)
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"error: {error}\n")


if __name__ == "__main__":
    main()
