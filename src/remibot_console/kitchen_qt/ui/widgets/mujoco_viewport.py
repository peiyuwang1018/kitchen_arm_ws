"""MuJoCo-backed Qt viewport for the operator console."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from PySide6.QtCore import QEvent, Qt, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import QLabel, QSizePolicy, QStackedLayout, QVBoxLayout, QWidget

from ...config import JOINTS, ROS_JOINT_NAMES, find_urdf
from ...models import JointState
from .frame_view import FrameView
from .sim_controllers import GravityCompController, PinocchioGravityCompController, ZeroController


class MujocoViewport(QWidget):
    """Render an MJCF model directly in Qt, with image-stream fallback."""

    def __init__(self, mjcf_path: str | None, width: int = 960, height: int = 960) -> None:
        super().__init__()
        self.setMinimumHeight(300)
        size_policy = QSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        size_policy.setHeightForWidth(True)
        self.setSizePolicy(size_policy)
        self.mjcf_path = str(Path(mjcf_path).expanduser()) if mjcf_path else None
        self.render_width = width
        self.render_height = height
        self.mujoco: Any | None = None
        self.model: Any | None = None
        self.data: Any | None = None
        self.renderer: Any | None = None
        self.camera: Any | None = None
        self.status = ""
        self.display_mode = "follow"
        self._sim_mode = "follow"
        self.last_mouse_pos = None
        self.drag_button = None
        self.joints = {joint: 0.0 for joint in JOINTS}
        self.joint_qpos_addr: dict[str, int] = {}
        self._controllers = {
            "follow": None,
            "sim": ZeroController(),
            "gravity_comp": GravityCompController(kd_damping=0.8),
            "gravity_comp_sil": PinocchioGravityCompController(urdf_path=self._find_urdf(), kd_damping=0.8),
        }

        self.image_label = QLabel()
        self.image_label.setObjectName("VisualizationFrame")
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setMinimumSize(280, 260)
        self.image_label.setScaledContents(False)
        self.image_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.image_label.installEventFilter(self)
        self.image_label.setMouseTracking(True)

        self.status_label = QLabel()
        self.status_label.setObjectName("Pill")
        self.status_label.setAlignment(Qt.AlignCenter)
        self.status_label.setWordWrap(True)

        self.fallback_frame = FrameView()
        self.fallback_frame.set_placeholder(
            "MuJoCo viewport inactive\n"
            "Configure --mjcf, REMIBOT_MJCF, or data/config.yaml\n"
            "Fallback image stream can still be displayed here."
        )

        self.stack = QStackedLayout()
        render_page = QWidget()
        render_layout = QVBoxLayout(render_page)
        render_layout.setContentsMargins(0, 0, 0, 0)
        render_layout.addWidget(self.image_label, 1)
        render_layout.addWidget(self.status_label, 0)
        self.stack.addWidget(render_page)
        self.stack.addWidget(self.fallback_frame)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(self.stack)

        self._load_model()
        self.timer = QTimer(self)
        self.timer.setInterval(33)
        self.timer.timeout.connect(self._render)
        if self.is_active:
            self.stack.setCurrentIndex(0)
            self.timer.start()
        else:
            self.stack.setCurrentIndex(0)
            self.status_label.setText(self.status)

    @property
    def is_active(self) -> bool:
        return self.renderer is not None and self.model is not None and self.data is not None

    def hasHeightForWidth(self) -> bool:  # noqa: N802 - Qt API
        return True

    def heightForWidth(self, width: int) -> int:  # noqa: N802 - Qt API
        return max(420, width + self.status_label.sizeHint().height() + 6)

    def set_joint_states(self, joints: dict[str, JointState]) -> None:
        for joint in JOINTS:
            if joint in joints:
                self.joints[joint] = float(joints[joint].position)

    def set_fallback_frame(self, image: QImage) -> None:
        if self.display_mode == "2d" or not self.is_active:
            self.fallback_frame.set_frame(image)

    def set_display_mode(self, mode: str) -> None:
        mode = self._normalize_display_mode(mode)
        prev_mode = self._sim_mode
        self._sim_mode = mode

        if prev_mode in ("sim", "gravity_comp", "gravity_comp_sil") and prev_mode != mode:
            controller = self._controllers.get(prev_mode)
            if controller is not None and self.model is not None and self.data is not None:
                controller.reset(self.model, self.data)

        if mode == "2d":
            self.stack.setCurrentIndex(1)
            self.timer.stop()
            self.display_mode = "2d"
            return

        self.display_mode = mode
        self.stack.setCurrentIndex(0)
        self.status_label.setText(self.status)

        if mode in ("sim", "gravity_comp", "gravity_comp_sil") and prev_mode != mode:
            self._reset_sim_to_current()

        if self.is_active and not self.timer.isActive():
            self.timer.start()

    def set_gravity_comp_damping(self, kd: float) -> None:
        """Adjust damping for both gravity compensation controllers."""
        kd = float(max(0.1, min(3.0, kd)))
        for key in ("gravity_comp", "gravity_comp_sil"):
            controller = self._controllers.get(key)
            if controller is not None and hasattr(controller, "kd_damping"):
                controller.kd_damping = kd

    def _load_model(self) -> None:
        if not self.mjcf_path:
            self.status = "MuJoCo MJCF is not configured."
            return
        if not Path(self.mjcf_path).exists():
            self.status = f"MuJoCo MJCF not found: {self.mjcf_path}"
            return
        try:
            import mujoco
        except ImportError:
            self.status = "Python package 'mujoco' is not installed; using fallback visualization."
            return
        try:
            self.mujoco = mujoco
            self.model = mujoco.MjModel.from_xml_path(self.mjcf_path)
            self.data = mujoco.MjData(self.model)
            self.renderer = mujoco.Renderer(self.model, height=self.render_height, width=self.render_width)
            self.camera = mujoco.MjvCamera()
            self.camera.azimuth = 135.0
            self.camera.elevation = -25.0
            self.camera.distance = 2.0
            self.camera.lookat[:] = [0.0, 0.0, 0.10]
            self._map_joints()
            mapped = ", ".join(sorted(self.joint_qpos_addr)) or "no matching joints"
            self.status = f"MuJoCo active: {Path(self.mjcf_path).name}; mapped {mapped}"
        except Exception as exc:  # noqa: BLE001 - keep the console usable if MJCF fails
            self.model = None
            self.data = None
            self.renderer = None
            self.status = f"MuJoCo model load failed: {exc}"

    def _map_joints(self) -> None:
        if self.mujoco is None or self.model is None:
            return
        for ui_joint, ros_joint in ROS_JOINT_NAMES.items():
            joint_id = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_JOINT, ros_joint)
            if joint_id >= 0:
                self.joint_qpos_addr[ui_joint] = int(self.model.jnt_qposadr[joint_id])

    def _render(self) -> None:
        if not self.is_active or self.mujoco is None:
            return
        if self._sim_mode == "follow":
            for joint, addr in self.joint_qpos_addr.items():
                if 0 <= addr < len(self.data.qpos):
                    self.data.qpos[addr] = self.joints[joint]
            try:
                self.mujoco.mj_forward(self.model, self.data)
            except Exception as exc:  # noqa: BLE001
                self.status_label.setText(f"MuJoCo render failed: {exc}")
                return
        else:
            controller = self._controllers.get(self._sim_mode)
            try:
                timestep = max(1e-6, float(self.model.opt.timestep))
                n_substeps = max(1, int(round(0.033 / timestep)))
                for _ in range(n_substeps):
                    self.mujoco.mj_forward(self.model, self.data)
                    if controller is not None:
                        controller.compute(self.model, self.data)
                    self.mujoco.mj_step(self.model, self.data)
            except Exception as exc:  # noqa: BLE001
                self.status_label.setText(f"MuJoCo sim step failed: {exc}")
                return

        try:
            self.renderer.update_scene(self.data, camera=self.camera)
            pixels = self.renderer.render()
        except Exception as exc:  # noqa: BLE001
            self.status_label.setText(f"MuJoCo render failed: {exc}")
            return

        height, width = int(pixels.shape[0]), int(pixels.shape[1])
        bytes_per_line = int(pixels.strides[0])
        image = QImage(pixels.data, width, height, bytes_per_line, QImage.Format_RGB888).copy()
        pixmap = QPixmap.fromImage(image).scaled(
            self.image_label.size(),
            Qt.KeepAspectRatioByExpanding,
            Qt.SmoothTransformation,
        )
        self.image_label.setPixmap(pixmap)
        self.status_label.setText(self._camera_status())

    def _reset_sim_to_current(self) -> None:
        """Snap MjData to current joint display angles before starting physics."""
        if not self.is_active or self.mujoco is None:
            return
        for joint, addr in self.joint_qpos_addr.items():
            if 0 <= addr < len(self.data.qpos):
                self.data.qpos[addr] = self.joints[joint]
        self.data.qvel[:] = 0.0
        self.data.ctrl[:] = 0.0
        self.mujoco.mj_forward(self.model, self.data)

    def _normalize_display_mode(self, mode: str) -> str:
        mode_map = {
            "3d": "follow",
            "3D MuJoCo": "follow",
            "3D Follow": "follow",
            "3D Sim": "sim",
            "3D Gravity Comp": "gravity_comp",
            "3D Gravity Comp (SIL)": "gravity_comp_sil",
            "2D Fallback": "2d",
        }
        return mode_map.get(mode, mode)

    def _find_urdf(self) -> str:
        """Locate the robot URDF used by the Pinocchio SIL controller."""
        resolved = find_urdf()
        if resolved:
            return resolved

        if self.mjcf_path:
            candidate = Path(self.mjcf_path).with_suffix(".urdf")
            if candidate.exists():
                return str(candidate)
            candidate = Path(self.mjcf_path).parent.parent / "urdf" / "kitchen_arm.urdf"
            if candidate.exists():
                return str(candidate)

        return ""

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt API
        super().resizeEvent(event)
        width = self.image_label.width()
        if width > 0 and self.image_label.height() != width:
            self.image_label.setFixedHeight(width)

    def eventFilter(self, source, event) -> bool:  # noqa: N802 - Qt API
        if source is not self.image_label or self.camera is None:
            return super().eventFilter(source, event)
        if event.type() == QEvent.MouseButtonPress and event.button() in (Qt.LeftButton, Qt.MiddleButton):
            self.last_mouse_pos = event.position()
            self.drag_button = event.button()
            return True
        if event.type() == QEvent.MouseMove and self.last_mouse_pos is not None:
            current = event.position()
            delta = current - self.last_mouse_pos
            if self.drag_button == Qt.MiddleButton:
                self._pan_camera(float(delta.x()), float(delta.y()))
            else:
                self.camera.azimuth += float(delta.x()) * 0.35
                self.camera.elevation = max(-89.0, min(20.0, self.camera.elevation + float(delta.y()) * 0.25))
            self.last_mouse_pos = current
            return True
        if event.type() == QEvent.MouseButtonRelease:
            self.last_mouse_pos = None
            self.drag_button = None
            return True
        if event.type() == QEvent.Wheel:
            scale = 0.9 if event.angleDelta().y() > 0 else 1.1
            self.camera.distance = max(0.45, min(5.0, self.camera.distance * scale))
            return True
        return super().eventFilter(source, event)

    def _pan_camera(self, dx: float, dy: float) -> None:
        if self.camera is None:
            return
        scale = max(0.001, self.camera.distance * 0.0015)
        azimuth = math.radians(self.camera.azimuth)
        right_x = math.cos(azimuth)
        right_y = math.sin(azimuth)
        self.camera.lookat[0] -= dx * scale * right_x
        self.camera.lookat[1] -= dx * scale * right_y
        self.camera.lookat[2] += dy * scale

    def _camera_status(self) -> str:
        if self.camera is None:
            return self.status
        return (
            f"{self.status}; mode={self._sim_mode}; cam az={self.camera.azimuth:.0f} "
            f"el={self.camera.elevation:.0f} d={self.camera.distance:.2f} "
            f"lookat=({self.camera.lookat[0]:+.2f}, {self.camera.lookat[1]:+.2f}, {self.camera.lookat[2]:+.2f})"
        )
