#!/usr/bin/env python3
"""Replay a recorded segment through the offline gravity model.

Reads a finished recording segment, evaluates the URDF gravity model at every
feedback sample and writes:

* ``gravity_replay.csv``  time, validity, per-joint position, reference,
  model holding torque, measured torque and residual (all joint side).
* ``gravity_holds.csv``   one row per static hold window with per-joint means.
* ``gravity_replay_meta.yaml``  inputs (segment id, segment git sha, URDF hash,
  motor_config hash, gravity, base orientation, payloads, thresholds).

Sources
-------
``md`` (default) decodes ``/md/joint_states`` from ``segment.mcap``: position
and torque come from the same CANdle frame, converted to the joint side with
motor_config.yaml.  ``/md/motion_command`` gives the dispatched reference.
``parquet`` uses ``segment.parquet`` (``/joint_states`` via the feedback
bridge); on hardware its effort columns are empty.

Offline only: this script never opens CAN and never publishes commands.
"""

from __future__ import annotations

import argparse
import csv
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))

from gravity_model import (  # noqa: E402
    DEFAULT_MOTOR_CONFIG,
    DEFAULT_URDF,
    GravityModel,
    actuator_to_joint_torque,
    file_sha256,
    load_transmissions,
    parse_payload,
)


FEEDBACK_TOPIC = "/md/joint_states"
COMMAND_TOPIC = "/md/motion_command"
STALE_TIMEOUT_SEC = 0.5  # same as arm_feedback_bridge.py
DEFAULT_HOLD_VEL = 0.02  # rad/s
DEFAULT_HOLD_MIN_SEC = 1.0
DEFAULT_REF_TOL = 1e-4  # rad
DEFAULT_SETTLE_SEC = 0.3  # skip the start of each hold window


def motor_id_from_name(name) -> int | None:
    """Accept CANdle names like ``Joint 11`` or ``11``."""
    match = re.fullmatch(r"(?:joint\s*)?(\d+)", str(name).strip(), re.IGNORECASE)
    return int(match.group(1)) if match else None


@dataclass
class Sample:
    position: float
    velocity: float
    torque: float
    received_at: float


class ReplayBuilder:
    """ROS-independent accumulation of feedback frames and commands."""

    def __init__(self, model: GravityModel, transmissions: dict):
        self.model = model
        self.joints = list(model.joint_names)
        self.by_id = {tr["id"]: joint for joint, tr in transmissions.items() if joint in self.joints}
        self.transmissions = transmissions
        self.samples: dict = {}
        self.refs: dict = {}
        self.rows: list = []
        self.duplicate_frames = 0
        self.zero_frames = 0
        self.unknown_ids: set = set()

    def _scale(self, joint) -> tuple:
        tr = self.transmissions[joint]
        return tr["direction"], tr["gear_ratio"]

    def ingest_command(self, device_ids: Sequence[int], target_positions: Sequence[float]) -> None:
        for motor_id, value in zip(device_ids, target_positions):
            joint = self.by_id.get(int(motor_id))
            if joint is None:
                continue
            direction, gear_ratio = self._scale(joint)
            # q_act = direction * q_joint / gear_ratio
            self.refs[joint] = float(value) * direction * gear_ratio

    def ingest_feedback(self, t: float, names, positions, velocities, efforts) -> None:
        seen = set()
        duplicate = False
        for index, name in enumerate(names):
            motor_id = motor_id_from_name(name)
            if motor_id is None:
                continue
            if motor_id in seen:
                duplicate = True
                continue  # first occurrence wins, as in arm_feedback_bridge
            seen.add(motor_id)
            joint = self.by_id.get(motor_id)
            if joint is None:
                self.unknown_ids.add(motor_id)
                continue
            direction, gear_ratio = self._scale(joint)
            pos = positions[index] if index < len(positions) else math.nan
            vel = velocities[index] if index < len(velocities) else math.nan
            eff = efforts[index] if index < len(efforts) else math.nan
            self.samples[joint] = Sample(
                position=float(pos) * direction * gear_ratio,
                velocity=float(vel) * direction * gear_ratio,
                torque=actuator_to_joint_torque(float(eff), direction, gear_ratio),
                received_at=t,
            )
        if duplicate:
            self.duplicate_frames += 1
        frame = [v for seq in (positions, velocities, efforts) for v in seq]
        # A frame of exact zeros was seen after the drivers stopped reporting
        # (2026-08-09 segment tail); it is not a measured hold.
        all_zero = bool(frame) and all(float(v) == 0.0 for v in frame)
        if all_zero:
            self.zero_frames += 1
        self._emit(t, extra_reason="all-zero frame (driver disabled or not reporting)" if all_zero else "")

    def ingest_joint_side(self, t: float, values: dict) -> None:
        """Parquet path: values[joint] = (pos, vel, eff, ref) already joint side."""
        for joint in self.joints:
            pos, vel, eff, ref = values.get(joint, (math.nan,) * 4)
            if not math.isnan(pos):
                self.samples[joint] = Sample(pos, vel, eff, t)
            if not math.isnan(ref):
                self.refs[joint] = ref
        self._emit(t)

    def _emit(self, t: float, extra_reason: str = "") -> None:
        row = {"time_sec": t}
        reasons = [extra_reason] if extra_reason else []
        missing = [j for j in self.joints if j not in self.samples]
        stale = [j for j in self.joints if j in self.samples
                 and t - self.samples[j].received_at > STALE_TIMEOUT_SEC]
        if missing:
            reasons.append(f"missing={missing}")
        if stale:
            reasons.append(f"stale={stale}")
        names, positions = [], []
        for joint in self.joints:
            sample = self.samples.get(joint)
            row[f"{joint}_pos"] = sample.position if sample else math.nan
            row[f"{joint}_vel"] = sample.velocity if sample else math.nan
            row[f"{joint}_ref"] = self.refs.get(joint, math.nan)
            row[f"{joint}_tau_meas"] = sample.torque if sample else math.nan
            if sample:
                names.append(joint)
                positions.append(sample.position)
        result = self.model.evaluate(names, positions) if not reasons else None
        if result is not None and not result.valid:
            reasons.append(result.reason)
        valid = not reasons
        for joint in self.joints:
            model_tau = result.torques[joint] if valid else math.nan
            row[f"{joint}_tau_model"] = model_tau
            meas = row[f"{joint}_tau_meas"]
            row[f"{joint}_tau_resid"] = meas - model_tau if valid else math.nan
        row["valid"] = int(valid)
        row["invalid_reason"] = "; ".join(reasons)
        self.rows.append(row)

    def columns(self) -> list:
        cols = ["time_sec", "valid", "invalid_reason"]
        for joint in self.joints:
            cols += [f"{joint}_{s}" for s in ("pos", "vel", "ref", "tau_model", "tau_meas", "tau_resid")]
        return cols


def find_holds(rows: list, joints: Sequence[str], vel_tol: float, min_sec: float,
               ref_tol: float, settle_sec: float) -> list:
    """Windows where every joint is valid, slow, and (if known) ref constant."""

    def still(row) -> bool:
        if not row["valid"]:
            return False
        return all(abs(row[f"{j}_vel"]) <= vel_tol for j in joints
                   if not math.isnan(row[f"{j}_vel"]))

    windows = []
    start = None
    ref0 = None
    for index, row in enumerate(rows + [None]):
        ok = row is not None and still(row)
        if ok and start is not None:
            for j in joints:
                r0, r = ref0[j], row[f"{j}_ref"]
                if not (math.isnan(r0) and math.isnan(r)) and not (abs(r - r0) <= ref_tol):
                    ok = False
                    break
        if ok and start is None:
            start = index
            ref0 = {j: row[f"{j}_ref"] for j in joints}
            continue
        if not ok and start is not None:
            end = index - 1
            t0, t1 = rows[start]["time_sec"], rows[end]["time_sec"]
            if t1 - t0 >= min_sec:
                windows.append((start, end))
            start = None
            if row is not None and still(row):
                start = index
                ref0 = {j: row[f"{j}_ref"] for j in joints}

    summaries = []
    for number, (s, e) in enumerate(windows, start=1):
        t_settle = rows[s]["time_sec"] + settle_sec
        chunk = [r for r in rows[s:e + 1] if r["time_sec"] >= t_settle]
        if not chunk:
            continue
        summary = {
            "hold": number,
            "t_start": rows[s]["time_sec"],
            "t_end": rows[e]["time_sec"],
            "samples": len(chunk),
        }
        for j in joints:
            for field in ("pos", "ref", "tau_model", "tau_meas", "tau_resid"):
                values = [r[f"{j}_{field}"] for r in chunk if not math.isnan(r[f"{j}_{field}"])]
                summary[f"{j}_{field}_mean"] = sum(values) / len(values) if values else math.nan
            meas = [r[f"{j}_tau_meas"] for r in chunk if not math.isnan(r[f"{j}_tau_meas"])]
            if len(meas) > 1:
                mean = sum(meas) / len(meas)
                summary[f"{j}_tau_meas_std"] = math.sqrt(sum((v - mean) ** 2 for v in meas) / (len(meas) - 1))
            else:
                summary[f"{j}_tau_meas_std"] = math.nan
        summaries.append(summary)
    return summaries


# --- segment readers ----------------------------------------------------------


def _segment_start_ns(metadata: dict) -> int:
    from datetime import datetime

    return int(datetime.fromisoformat(str(metadata["start_time_iso"])).timestamp() * 1e9)


def iter_mcap(mcap_path: Path, topics: Iterable[str]):
    """Yield (topic, log_time_ns, message) using mcap_ros2 or rclpy."""
    topics = list(topics)
    from mcap.reader import make_reader

    try:
        from mcap_ros2.decoder import DecoderFactory
    except ImportError:
        DecoderFactory = None

    with mcap_path.open("rb") as stream:
        if DecoderFactory is not None:
            reader = make_reader(stream, decoder_factories=[DecoderFactory()])
            for _schema, channel, message, decoded in reader.iter_decoded_messages(topics=topics):
                yield channel.topic, message.log_time, decoded
            return
        try:
            from rclpy.serialization import deserialize_message
            from rosidl_runtime_py.utilities import get_message
        except ImportError as error:
            raise RuntimeError(
                "Install mcap-ros2-support or source ROS 2 to decode the MCAP"
            ) from error
        reader = make_reader(stream)
        types = {}
        for schema, channel, message in reader.iter_messages(topics=topics):
            try:
                msg_type = types.setdefault(schema.name, get_message(schema.name))
            except (AttributeError, ModuleNotFoundError, ValueError):
                continue  # e.g. candle_ros2 not sourced: skip MotionCmd
            yield channel.topic, message.log_time, deserialize_message(message.data, msg_type)


def replay_md(segment_dir: Path, builder: ReplayBuilder, metadata: dict) -> dict:
    start_ns = _segment_start_ns(metadata)
    counts = {FEEDBACK_TOPIC: 0, COMMAND_TOPIC: 0}
    for topic, log_time, msg in iter_mcap(segment_dir / "segment.mcap", counts):
        counts[topic] += 1
        if topic == COMMAND_TOPIC:
            builder.ingest_command(list(msg.device_ids), list(msg.target_position))
        else:
            t = (log_time - start_ns) / 1e9
            builder.ingest_feedback(t, list(msg.name), list(msg.position),
                                    list(msg.velocity), list(msg.effort))
    return counts


def replay_parquet(segment_dir: Path, builder: ReplayBuilder) -> dict:
    import pandas as pd

    data = pd.read_parquet(segment_dir / "segment.parquet")
    nan = math.nan
    for record in data.to_dict("records"):
        values = {}
        for j in builder.joints:
            values[j] = tuple(float(record.get(f"{j}_{f}", nan)) for f in ("pos", "vel", "eff", "ref"))
        builder.ingest_joint_side(float(record["time_sec"]), values)
    return {"parquet_rows": len(data)}


# --- output -------------------------------------------------------------------


def _fmt(value) -> str:
    if isinstance(value, float):
        return "" if math.isnan(value) else f"{value:.6f}"
    return str(value)


def write_csv(path: Path, columns: Sequence[str], rows: Sequence[dict]) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(columns)
        for row in rows:
            writer.writerow([_fmt(row.get(c, math.nan)) for c in columns])


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Replay a segment through the gravity model")
    parser.add_argument("segment_dir", type=Path)
    parser.add_argument("--source", choices=("md", "parquet"), default="md")
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--motor-config", type=Path, default=DEFAULT_MOTOR_CONFIG)
    parser.add_argument("--gravity", type=float, default=9.81)
    parser.add_argument("--base-rpy", type=float, nargs=3, default=(0.0, 0.0, 0.0))
    parser.add_argument("--payload", type=parse_payload, action="append", default=[])
    parser.add_argument("--output", type=Path, help="output dir (default: <segment>/gravity)")
    parser.add_argument("--hold-vel", type=float, default=DEFAULT_HOLD_VEL)
    parser.add_argument("--hold-min-sec", type=float, default=DEFAULT_HOLD_MIN_SEC)
    parser.add_argument("--ref-tol", type=float, default=DEFAULT_REF_TOL)
    parser.add_argument("--settle-sec", type=float, default=DEFAULT_SETTLE_SEC)
    return parser.parse_args(argv)


def main(argv=None) -> int:
    import yaml

    args = parse_args(argv)
    segment_dir = args.segment_dir.expanduser().resolve()
    metadata = yaml.safe_load((segment_dir / "metadata.yaml").read_text(encoding="utf-8"))
    model = GravityModel.from_urdf(args.urdf, args.gravity, tuple(args.base_rpy), args.payload)
    transmissions = load_transmissions(args.motor_config)
    builder = ReplayBuilder(model, transmissions)

    counts = replay_md(segment_dir, builder, metadata) if args.source == "md" \
        else replay_parquet(segment_dir, builder)

    holds = find_holds(builder.rows, builder.joints, args.hold_vel, args.hold_min_sec,
                       args.ref_tol, args.settle_sec)
    out_dir = (args.output or segment_dir / "gravity").expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)
    write_csv(out_dir / "gravity_replay.csv", builder.columns(), builder.rows)
    hold_cols = ["hold", "t_start", "t_end", "samples"] + [
        f"{j}_{f}" for j in builder.joints
        for f in ("pos_mean", "ref_mean", "tau_model_mean", "tau_meas_mean", "tau_meas_std", "tau_resid_mean")
    ]
    write_csv(out_dir / "gravity_holds.csv", hold_cols, holds)

    valid = sum(r["valid"] for r in builder.rows)
    meta = {
        "segment_id": metadata.get("segment_id"),
        "segment_dir": str(segment_dir),
        "segment_git_sha": metadata.get("git_sha"),
        "source": args.source,
        "model": model.describe(),
        "payloads": [list(p[:2]) + [list(p[2])] for p in args.payload],
        "motor_config": str(args.motor_config),
        "motor_config_sha256": file_sha256(args.motor_config),
        "message_counts": counts,
        "samples": len(builder.rows),
        "valid_samples": valid,
        "duplicate_frames": builder.duplicate_frames,
        "all_zero_frames": builder.zero_frames,
        "unknown_motor_ids": sorted(builder.unknown_ids),
        "hold_windows": len(holds),
        "thresholds": {
            "hold_vel_rad_s": args.hold_vel,
            "hold_min_sec": args.hold_min_sec,
            "ref_tol_rad": args.ref_tol,
            "settle_sec": args.settle_sec,
            "stale_timeout_sec": STALE_TIMEOUT_SEC,
        },
    }
    with (out_dir / "gravity_replay_meta.yaml").open("w", encoding="utf-8") as handle:
        yaml.safe_dump(meta, handle, sort_keys=False, allow_unicode=False)

    print(f"segment={meta['segment_id']} source={args.source} samples={len(builder.rows)} "
          f"valid={valid} holds={len(holds)} duplicate_frames={builder.duplicate_frames} "
          f"all_zero_frames={builder.zero_frames}")
    for hold in holds:
        parts = [f"hold {hold['hold']}: t={hold['t_start']:.2f}-{hold['t_end']:.2f}s"]
        for j in builder.joints:
            parts.append(f"{j} model={_fmt(hold[f'{j}_tau_model_mean'])} "
                         f"meas={_fmt(hold[f'{j}_tau_meas_mean'])}")
        print(" | ".join(parts))
    print(f"Wrote {out_dir}")
    return 0 if valid else 2


if __name__ == "__main__":
    raise SystemExit(main())
