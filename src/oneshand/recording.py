"""Streaming JSON Lines episode records and offline metric evaluation."""
import json
from pathlib import Path
from typing import Callable, Iterable, Mapping


class EpisodeLog:
    def __init__(self, path: Path, metadata: dict):
        self.path = path
        self.metadata = metadata

    def __enter__(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.stream = self.path.open("x", encoding="utf-8")
        try:
            self.write({"kind": "metadata", "schema": "oneshand-episode/1", **self.metadata})
        except BaseException:
            self.stream.close()
            raise
        return self

    def write(self, row: dict):
        self.stream.write(json.dumps(row, allow_nan=False) + "\n")
        self.stream.flush()

    def __exit__(self, exc_type, exc, traceback):
        try:
            if exc is not None:
                self.write({"kind": "error", "type": exc_type.__name__, "message": str(exc)})
        finally:
            self.stream.close()


def read_episode(path: Path) -> list[dict]:
    with path.open(encoding="utf-8") as stream:
        rows = [json.loads(line) for line in stream]
    if not rows or rows[0].get("schema") != "oneshand-episode/1":
        raise ValueError(f"unrecognized episode schema: {path}")
    return rows


Metric = Callable[[list[dict]], float | bool | None]


def evaluate(rows: list[dict], available: Mapping[str, Metric],
             selected: Iterable[str]) -> dict:
    if rows[-1]["kind"] != "end":
        raise ValueError("metrics require a complete episode")
    return {name: available[name](rows) for name in selected}
