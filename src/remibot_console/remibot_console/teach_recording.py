"""Taught trajectories: file format, listing, and conversion into a replay plan.

Pure Python (no ROS), shared by scripts/teach_controller.py, which records while
the operator drags the arm, and the system state manager, which replays.

File: ~/remibot_teach/<name>.json
    {"format": 1, "name": ..., "created": ISO time, "joints": [joint1..joint5],
     "rate_hz": 50, "points": [[t, q1, ..., q5], ...]}
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Sequence

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5")
TEACH_DIR = Path("~/remibot_teach").expanduser()
FORMAT = 1
STILL_RAD = 0.002          # motion below this at either end counts as standing still
MIN_DURATION_SEC = 0.5


class RecordingError(ValueError):
    pass


@dataclass(frozen=True)
class Recording:
    name: str
    path: Path
    times: tuple            # s, starting at 0
    positions: tuple        # tuple of 5-tuples, joint side, rad

    @property
    def duration(self) -> float:
        return self.times[-1] - self.times[0] if self.times else 0.0


def recording_name(now: datetime | None = None) -> str:
    return (now or datetime.now()).strftime("teach_%Y%m%d_%H%M%S")


def save_recording(samples: Sequence, directory: Path = TEACH_DIR, name: str | None = None,
                   rate_hz: float = 50.0) -> Path:
    """samples: (t, q) with q five joint angles. Times are shifted to start at 0."""
    if len(samples) < 2:
        raise RecordingError("a recording needs at least two samples")
    t0 = float(samples[0][0])
    points = []
    for t, q in samples:
        q = [float(v) for v in q]
        if len(q) != len(JOINTS) or not all(math.isfinite(v) for v in q):
            raise RecordingError(f"bad sample at t={t}: {q}")
        points.append([round(float(t) - t0, 4)] + [round(v, 5) for v in q])
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    name = name or recording_name()
    path = directory / f"{name}.json"
    path.write_text(json.dumps({"format": FORMAT, "name": name,
                                "created": datetime.now().isoformat(timespec="seconds"),
                                "joints": list(JOINTS), "rate_hz": rate_hz, "points": points}),
                    encoding="utf-8")
    return path


def load_recording(path: Path) -> Recording:
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise RecordingError(f"cannot read {path}: {exc}") from exc
    if data.get("format") != FORMAT or list(data.get("joints", [])) != list(JOINTS):
        raise RecordingError(f"{path.name}: unsupported format or joint list")
    points = data.get("points") or []
    if len(points) < 2:
        raise RecordingError(f"{path.name}: fewer than two points")
    times, positions = [], []
    for row in points:
        if len(row) != 1 + len(JOINTS):
            raise RecordingError(f"{path.name}: malformed point {row}")
        t = float(row[0])
        if times and t <= times[-1]:
            raise RecordingError(f"{path.name}: times must increase")
        times.append(t)
        positions.append(tuple(float(v) for v in row[1:]))
    return Recording(str(data.get("name", path.stem)), path, tuple(times), tuple(positions))


def list_recordings(directory: Path = TEACH_DIR) -> list:
    """Recording files, newest first."""
    directory = Path(directory)
    if not directory.is_dir():
        return []
    return sorted(directory.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)


def resolve_recording(name: str, directory: Path = TEACH_DIR) -> Path:
    """'' or 'latest' -> newest file; otherwise a name with or without .json."""
    files = list_recordings(directory)
    if not name or name.lower() == "latest":
        if not files:
            raise RecordingError(f"no recordings in {directory}")
        return files[0]
    path = Path(directory) / (name if name.endswith(".json") else f"{name}.json")
    if not path.is_file():
        raise RecordingError(f"no recording named {name!r} in {directory}")
    return path


def trim_still_ends(times, positions, still: float = STILL_RAD) -> tuple:
    """Drop the stretches at either end where the arm stands still."""
    def moved(i, ref):
        return max(abs(a - b) for a, b in zip(positions[i], positions[ref])) > still

    first = 0
    while first < len(times) - 1 and not moved(first + 1, 0):
        first += 1
    last = len(times) - 1
    while last > first and not moved(last - 1, len(times) - 1):
        last -= 1
    return times[first:last + 1], positions[first:last + 1]


def plan_replay(rec: Recording, limits: Sequence, max_speed: Sequence, dt: float = 0.1,
                slowdown: float = 1.0) -> list:
    """Replay points (t, q) every dt: still ends trimmed, slowed so no joint exceeds max_speed.

    Raises RecordingError if a point leaves the joint limits or the motion is too short.
    """
    times, positions = trim_still_ends(rec.times, rec.positions)
    if len(times) < 2 or times[-1] - times[0] < MIN_DURATION_SEC:
        raise RecordingError(f"{rec.name}: less than {MIN_DURATION_SEC} s of motion")
    for q in positions:
        for k, (v, (lo, hi)) in enumerate(zip(q, limits)):
            if not lo <= v <= hi:
                raise RecordingError(f"{rec.name}: {JOINTS[k]} = {v:.3f} outside {lo}..{hi}")
    # resample on a uniform grid by linear interpolation
    t0, t1 = times[0], times[-1]
    grid = [t0 + k * dt for k in range(int((t1 - t0) / dt) + 1)]
    if grid[-1] < t1 - 1e-9:
        grid.append(t1)
    samples, j = [], 0
    for t in grid:
        while j < len(times) - 2 and times[j + 1] < t:
            j += 1
        a, b = times[j], times[j + 1]
        s = 0.0 if b == a else min(1.0, max(0.0, (t - a) / (b - a)))
        samples.append((t - t0, tuple(p + s * (r - p) for p, r in zip(positions[j], positions[j + 1]))))
    # slow down until every segment respects the speed limits
    scale = max(1.0, float(slowdown))
    for (ta, qa), (tb, qb) in zip(samples, samples[1:]):
        span = tb - ta
        for k in range(len(JOINTS)):
            speed = abs(qb[k] - qa[k]) / span
            if speed > max_speed[k]:
                scale = max(scale, speed / max_speed[k])
    return [(t * scale, q) for t, q in samples]
