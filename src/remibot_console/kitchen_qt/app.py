"""Application factory for the Qt operator console."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path


SOFTWARE_RENDERING_ENV = {
    "LIBGL_ALWAYS_SOFTWARE": "1",
    "QT_OPENGL": "software",
    "QT_QUICK_BACKEND": "software",
    "QTWEBENGINE_CHROMIUM_FLAGS": (
        "--disable-gpu --disable-gpu-compositing --disable-features=Vulkan"
    ),
}
for _name, _value in SOFTWARE_RENDERING_ENV.items():
    os.environ.setdefault(_name, _value)

from PySide6.QtWidgets import QApplication

from .backend import MockBackend, MockStateDriver, Ros2Backend, Ros2StateDriver
from .config import DEFAULT_DATA_DIR, find_mjcf
from .models import RobotState
from .storage import JsonStore
from .ui import MainWindow


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Kitchen arm Qt operator console")
    parser.add_argument(
        "--backend",
        choices=["mock", "ros2", "ros2_state"],
        default="mock",
    )
    parser.add_argument("--data-dir", type=Path, default=DEFAULT_DATA_DIR)
    parser.add_argument("--mjcf", type=Path, default=None, help="Optional MuJoCo MJCF model path")
    parser.add_argument(
        "--legacy-workbench",
        action="store_true",
        help="With --backend ros2_state or mock: keep the old Workbench controls that command "
        "the arm directly (sliders, waypoints, homing, PID), bypassing the state manager",
    )
    parser.add_argument(
        "--no-editor",
        action="store_true",
        help="Start without the Trajectory Editor tab (same as REMIBOT_EDITOR=0)",
    )
    return parser


def operator_mode(backend: str, legacy_workbench: bool) -> bool:
    """Hardware (ros2_state) and the mock console that teaches it get the operator
    layout; the sim profiles (ros2) keep the Workbench sliders for planning."""
    return backend in ("ros2_state", "mock") and not legacy_workbench


def editor_enabled(no_editor_flag: bool) -> bool:
    if no_editor_flag:
        return False
    return os.environ.get("REMIBOT_EDITOR", "1").strip().lower() not in ("0", "false", "off", "no")


def main(argv: list[str] | None = None) -> int:
    args, _ros_args = build_parser().parse_known_args(argv)
    app = QApplication.instance() or QApplication(sys.argv[:1])
    state = RobotState()
    store = JsonStore(args.data_dir)
    store.load_all(state)
    mjcf_path = find_mjcf(args.mjcf, args.data_dir)
    if mjcf_path:
        state.log(f"MuJoCo MJCF configured: {mjcf_path}")
    else:
        state.log("MuJoCo MJCF not configured; visualization uses available fallback streams")
    backend = MockBackend(state) if args.backend == "mock" else Ros2Backend(state)
    if args.backend == "mock":
        state_backend = MockStateDriver()
    elif args.backend == "ros2_state":
        state_backend = Ros2StateDriver()
    else:
        state_backend = backend
    window = MainWindow(
        state,
        backend,
        store,
        args.data_dir,
        mjcf_path,
        state_backend=state_backend,
        editor=editor_enabled(args.no_editor),
        operator_mode=operator_mode(args.backend, args.legacy_workbench),
    )
    window.show()
    return app.exec()
