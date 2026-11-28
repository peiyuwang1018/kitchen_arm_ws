#!/usr/bin/env python3
"""Analyze one recorded Remibot segment and generate summary plots."""

from __future__ import annotations

import argparse
import math
import warnings
from pathlib import Path
from typing import Any

warnings.filterwarnings("ignore", message="Unable to import Axes3D.*")

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import pandas as pd
import yaml
from mcap.reader import make_reader


REFERENCE_TYPES = {
    "trajectory_msgs/msg/JointTrajectory",
    "control_msgs/action/FollowJointTrajectory_FeedbackMessage",
    "control_msgs/msg/JointTrajectoryControllerState",
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Analyze a Remibot MCAP/Parquet recording segment"
    )
    parser.add_argument(
        "segment_dir",
        type=Path,
        help="Directory containing segment.mcap, segment.parquet, and metadata.yaml",
    )
    return parser.parse_args()


def require_segment_files(segment_dir: Path) -> tuple[Path, Path, Path]:
    mcap_path = segment_dir / "segment.mcap"
    parquet_path = segment_dir / "segment.parquet"
    metadata_path = segment_dir / "metadata.yaml"
    missing = [
        path.name
        for path in (mcap_path, parquet_path, metadata_path)
        if not path.is_file()
    ]
    if missing:
        raise FileNotFoundError(
            f"{segment_dir} is missing required files: {', '.join(missing)}"
        )
    return mcap_path, parquet_path, metadata_path


def duration_to_seconds(duration: Any) -> float:
    return float(duration.sec) + float(duration.nanosec) / 1e9


def load_reference_samples(
    mcap_path: Path,
    segment_start_iso: str,
) -> tuple[pd.DataFrame, str | None]:
    """Return reference joint samples found in supported ROS2 message types."""
    try:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError:
        return pd.DataFrame(), (
            "ROS2 Python modules are unavailable; MCAP reference decoding was skipped. "
            "Source /opt/ros/<distro>/setup.bash before running reference analysis."
        )

    start_ns = int(pd.Timestamp(segment_start_iso).timestamp() * 1e9)
    rows: list[dict[str, float]] = []
    decoded_types: dict[str, Any] = {}

    with mcap_path.open("rb") as stream:
        reader = make_reader(stream)
        for schema, channel, message in reader.iter_messages():
            if schema is None or schema.name not in REFERENCE_TYPES:
                continue
            try:
                message_type = decoded_types.setdefault(
                    schema.name,
                    get_message(schema.name),
                )
                ros_message = deserialize_message(message.data, message_type)
            except (AttributeError, ModuleNotFoundError, RuntimeError, ValueError):
                continue

            base_time = max(0.0, (message.log_time - start_ns) / 1e9)
            if schema.name == "trajectory_msgs/msg/JointTrajectory":
                joint_names = list(ros_message.joint_names)
                for point in ros_message.points:
                    row = {
                        "time_sec": base_time
                        + duration_to_seconds(point.time_from_start)
                    }
                    add_positions(row, joint_names, point.positions)
                    rows.append(row)
                continue

            if schema.name == (
                "control_msgs/action/FollowJointTrajectory_FeedbackMessage"
            ):
                feedback = ros_message.feedback
                row = {"time_sec": base_time}
                add_positions(
                    row,
                    list(feedback.joint_names),
                    feedback.desired.positions,
                )
                rows.append(row)
                continue

            row = {"time_sec": base_time}
            add_positions(
                row,
                list(ros_message.joint_names),
                ros_message.desired.positions,
            )
            rows.append(row)

    if not rows:
        return pd.DataFrame(), None
    reference = pd.DataFrame(rows).sort_values("time_sec")
    reference = reference.groupby("time_sec", as_index=False).last()
    return reference, None


def add_positions(
    row: dict[str, float],
    joint_names: list[str],
    positions: Any,
) -> None:
    for name, position in zip(joint_names, positions):
        row[f"{name}_ref"] = float(position)


def recorded_joints(data: pd.DataFrame) -> list[str]:
    return [column[:-4] for column in data.columns if column.endswith("_pos")]


def interpolate_reference(
    reference: pd.DataFrame,
    joint: str,
    actual_times: pd.Series,
) -> pd.Series | None:
    column = f"{joint}_ref"
    if column not in reference:
        return None
    series = (
        reference[["time_sec", column]]
        .dropna()
        .drop_duplicates("time_sec", keep="last")
        .set_index("time_sec")[column]
        .sort_index()
    )
    if series.empty:
        return None
    actual_index = pd.Index(actual_times.astype(float), dtype=float)
    combined_index = series.index.union(actual_index).sort_values()
    interpolated = (
        series.reindex(combined_index)
        .interpolate(method="index")
        .ffill()
        .bfill()
        .reindex(actual_index)
    )
    return pd.Series(interpolated.to_numpy(), index=actual_times.index)


def print_metadata(metadata: dict[str, Any]) -> None:
    print("Segment metadata")
    print(f"  segment_id: {metadata.get('segment_id', 'unknown')}")
    print(f"  trigger: {metadata.get('trigger', 'unknown')}")
    print(f"  duration_sec: {float(metadata.get('duration_sec', 0.0)):.3f}")
    print(
        "  motors_ready_at_start: "
        f"{bool(metadata.get('motors_ready_at_start', False))}"
    )
    transitions = metadata.get("motors_ready_transitions", [])
    print(f"  motors_ready_transitions: {len(transitions)}")
    print(f"  git_sha: {metadata.get('git_sha', 'unknown')}")


def print_tracking_stats(
    data: pd.DataFrame,
    reference_by_joint: dict[str, pd.Series],
) -> None:
    print("\nPer-joint tracking error")
    end_time = float(data["time_sec"].max())
    steady_mask = data["time_sec"] >= end_time - 0.5
    for joint in recorded_joints(data):
        actual = data[f"{joint}_pos"]
        reference = reference_by_joint.get(joint)
        if reference is None:
            print(f"  {joint}: reference unavailable")
            continue
        valid = actual.notna() & reference.notna()
        error = actual[valid] - reference[valid]
        if error.empty:
            print(f"  {joint}: no overlapping samples")
            continue
        steady_error = (actual[steady_mask] - reference[steady_mask]).dropna()
        rms = math.sqrt(float((error**2).mean()))
        maximum = float(error.abs().max())
        final_error = float(steady_error.mean()) if not steady_error.empty else math.nan
        print(
            f"  {joint}: RMS={rms:.6f} rad, max={maximum:.6f} rad, "
            f"mean_error_last_0.5s={final_error:.6f} rad"
        )


def print_motion_stats(data: pd.DataFrame) -> None:
    print("\nPer-joint motion summary (no reference trajectory found)")
    for joint in recorded_joints(data):
        position = data[f"{joint}_pos"].dropna()
        velocity = data[f"{joint}_vel"].dropna()
        effort = data[f"{joint}_eff"].dropna()
        position_range = (
            float(position.max() - position.min()) if not position.empty else math.nan
        )
        mean_velocity = float(velocity.mean()) if not velocity.empty else math.nan
        mean_effort = float(effort.mean()) if not effort.empty else math.nan
        print(
            f"  {joint}: range={position_range:.6f} rad, "
            f"mean_velocity={mean_velocity:.6f} rad/s, "
            f"mean_effort={mean_effort:.6f}"
        )


def plot_positions(
    data: pd.DataFrame,
    reference_by_joint: dict[str, pd.Series],
    output_path: Path,
) -> None:
    joints = recorded_joints(data)
    figure, axes = plt.subplots(len(joints), 1, figsize=(11, 2.6 * len(joints)), sharex=True)
    for axis, joint in zip(axes, joints):
        if data.empty:
            axis.text(0.5, 0.5, "No joint samples", ha="center", va="center")
        else:
            axis.plot(
                data["time_sec"],
                data[f"{joint}_pos"],
                label="actual",
                linewidth=1.5,
            )
            reference = reference_by_joint.get(joint)
            if reference is not None:
                axis.plot(
                    data["time_sec"],
                    reference,
                    "--",
                    label="reference",
                    linewidth=1.2,
                )
        axis.set_ylabel(f"{joint}\nrad")
        axis.grid(True, alpha=0.3)
        axis.legend(loc="best")
    axes[-1].set_xlabel("Time (s)")
    figure.suptitle("Joint reference vs actual")
    figure.tight_layout()
    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def plot_effort(data: pd.DataFrame, output_path: Path) -> None:
    joints = recorded_joints(data)
    figure, axes = plt.subplots(len(joints), 1, figsize=(11, 2.6 * len(joints)), sharex=True)
    for axis, joint in zip(axes, joints):
        if data.empty:
            axis.text(0.5, 0.5, "No joint samples", ha="center", va="center")
        else:
            axis.plot(
                data["time_sec"],
                data[f"{joint}_eff"],
                linewidth=1.5,
            )
        axis.set_ylabel(f"{joint}\neffort")
        axis.grid(True, alpha=0.3)
    axes[-1].set_xlabel("Time (s)")
    figure.suptitle("Joint effort")
    figure.tight_layout()
    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def main() -> int:
    args = parse_args()
    segment_dir = args.segment_dir.expanduser().resolve()
    mcap_path, parquet_path, metadata_path = require_segment_files(segment_dir)

    metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8")) or {}
    data = pd.read_parquet(parquet_path)
    print_metadata(metadata)
    print(f"  joint_state_samples: {len(data)}")

    reference_by_joint = {
        joint: data[f"{joint}_ref"]
        for joint in recorded_joints(data)
        if f"{joint}_ref" in data and data[f"{joint}_ref"].notna().any()
    }
    if reference_by_joint:
        print("Reference: last /arm/joint_targets received in this segment")
    else:
        reference, warning = load_reference_samples(
            mcap_path,
            str(metadata.get("start_time_iso", "1970-01-01T00:00:00+00:00")),
        )
        if warning:
            print(f"\nWarning: {warning}")
        if not data.empty and not reference.empty:
            for joint in recorded_joints(data):
                interpolated = interpolate_reference(reference, joint, data["time_sec"])
                if interpolated is not None:
                    reference_by_joint[joint] = interpolated

    if reference_by_joint:
        print_tracking_stats(data, reference_by_joint)
    else:
        print_motion_stats(data)

    position_plot = segment_dir / "q_ref_vs_actual.png"
    effort_plot = segment_dir / "effort.png"
    plot_positions(data, reference_by_joint, position_plot)
    plot_effort(data, effort_plot)
    print(f"\nGenerated: {position_plot}")
    print(f"Generated: {effort_plot}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
