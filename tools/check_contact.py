"""Check the cloud zero and load/unload probe episodes."""
import argparse
from pathlib import Path
from statistics import median

from oneshand.recording import read_episode


def physics(path, group, controller):
    rows = read_episode(path)
    meta = rows[0]
    if (meta["backend"], meta["group"], meta["controller"]) != ("isaac", group, controller):
        raise ValueError(f"unexpected experiment in {path}")
    if rows[-1].get("reason") != "time_limit":
        raise ValueError(f"episode did not reach its time limit: {path}")
    ticks = [row for row in rows if row["kind"] == "physics"]
    if [row["tick"] for row in ticks] != list(range(1, len(ticks) + 1)):
        raise ValueError(f"missing physics ticks: {path}")
    return ticks


def window(rows, start, end, key):
    return median(row["truth"][key] for row in rows if start <= row["time_s"] <= end)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("zero", "rigid", "soft"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    try:
        zero = physics(args.zero, "R", "zero")
        if max(row["truth"]["normal_force_n"] for row in zero) > 0.05:
            raise ValueError("zero-effort baseline unexpectedly reports contact")
        for group, path in (("R", args.rigid), ("S0", args.soft)):
            rows = physics(path, group, "sweep")
            force = window(rows, 2.2, 2.5, "normal_force_n")
            compression = window(rows, 2.2, 2.5, "z_m")
            released = window(rows, 3.3, 3.8, "normal_force_n")
            recovered = window(rows, 3.3, 3.8, "z_m")
            print(f"{group}: loaded F={force:.3f} N z={compression:.5f} m; "
                  f"released F={released:.3f} N z={recovered:.5f} m")
            # 0.30 N m / 0.12 m gives about 2.5 N in static balance.
            if not 1.75 <= force <= 3.25 or released > 0.05:
                raise ValueError(f"{group}: contact force outside the probe tolerance")
            if group == "S0" and (not 0.0015 <= compression <= 0.0045 or abs(recovered) > 0.0003):
                raise ValueError("S0: compression or recovery outside the probe tolerance")
    except (OSError, ValueError) as error:
        parser.exit(1, f"contact check failed: {error}\n")
    print("Contact probes passed")


if __name__ == "__main__":
    main()
