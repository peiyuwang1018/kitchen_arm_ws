"""Pre-rendered SVG state graphs without a Chromium/WebEngine process."""

from __future__ import annotations

from PySide6.QtCore import QByteArray
from PySide6.QtSvgWidgets import QSvgWidget
from PySide6.QtWidgets import QFrame, QLabel, QVBoxLayout, QWidget

from ..backend.base import StateBackend, SystemStateSnapshot


LAYER2_POSITIONS = {
    "BOOT": (70, 45),
    "WAITING_MANUAL_INIT": (225, 45),
    "CALIBRATING": (420, 45),
    "CHECK_LIFT_STATE": (585, 45),
    "LIFT_UNKNOWN": (770, 35),
    "STOWED": (770, 115),
    "MOVING_TO_SAFE_LIFTING": (965, 115),
    "HOMING_LIFT": (1160, 35),
    "LIFTING_UP": (1160, 115),
    "LIFTING_DOWN": (1160, 195),
    "MOVING_TO_HOME": (965, 215),
    "READY": (770, 215),
    "EMERGENCY_STOP": (420, 215),
}
LAYER2_LABELS = {
    "WAITING_MANUAL_INIT": "MANUAL INIT",
    "CALIBRATING": "CALIB",
    "CHECK_LIFT_STATE": "CHECK LIFT",
    "LIFT_UNKNOWN": "LIFT ?",
    "HOMING_LIFT": "HOME LIFT",
    "MOVING_TO_SAFE_LIFTING": "MOV→SAFE",
    "LIFTING_UP": "LIFT ↑",
    "LIFTING_DOWN": "LIFT ↓",
    "MOVING_TO_HOME": "MOV→HOME",
    "EMERGENCY_STOP": "ESTOP",
}
LAYER2_EDGES = (
    ("BOOT", "WAITING_MANUAL_INIT"),
    ("WAITING_MANUAL_INIT", "CALIBRATING"),
    ("CALIBRATING", "CHECK_LIFT_STATE"),
    ("CHECK_LIFT_STATE", "LIFT_UNKNOWN"),
    ("CHECK_LIFT_STATE", "STOWED"),
    ("LIFT_UNKNOWN", "STOWED"),
    ("LIFT_UNKNOWN", "READY"),
    ("LIFT_UNKNOWN", "MOVING_TO_SAFE_LIFTING"),
    ("STOWED", "MOVING_TO_SAFE_LIFTING"),
    ("READY", "MOVING_TO_SAFE_LIFTING"),
    ("MOVING_TO_SAFE_LIFTING", "HOMING_LIFT"),
    ("MOVING_TO_SAFE_LIFTING", "LIFTING_UP"),
    ("MOVING_TO_SAFE_LIFTING", "LIFTING_DOWN"),
    ("HOMING_LIFT", "MOVING_TO_HOME"),
    ("LIFTING_UP", "MOVING_TO_HOME"),
    ("LIFTING_DOWN", "MOVING_TO_HOME"),
    ("MOVING_TO_HOME", "STOWED"),
    ("MOVING_TO_HOME", "READY"),
    ("EMERGENCY_STOP", "BOOT"),
) + tuple(
    (state, "EMERGENCY_STOP")
    for state in LAYER2_POSITIONS
    if state != "EMERGENCY_STOP"
)

LAYER3_POSITIONS = {
    "IDLE": (80, 75),
    "PREP_POSE": (260, 75),
    "OVER_POT": (450, 75),
    "STIRRING": (640, 75),
    "APPROACHING_TOOL_1": (470, 180),
    "APPROACHING_TOOL_2": (690, 180),
    "APPROACHING_TOOL_3": (910, 180),
    "DOCKING": (1110, 130),
    "UNDOCKING": (1110, 215),
    "HOLDING_TOOL": (260, 215),
}
LAYER3_LABELS = {
    "PREP_POSE": "PREP",
    "OVER_POT": "OVER POT",
    "APPROACHING_TOOL_1": "APPROACH 1",
    "APPROACHING_TOOL_2": "APPROACH 2",
    "APPROACHING_TOOL_3": "APPROACH 3",
    "HOLDING_TOOL": "HOLDING TOOL",
}
LAYER3_EDGES = (
    ("IDLE", "PREP_POSE"),
    ("PREP_POSE", "IDLE"),
    ("PREP_POSE", "OVER_POT"),
    ("OVER_POT", "PREP_POSE"),
    ("OVER_POT", "IDLE"),
    ("OVER_POT", "STIRRING"),
    ("STIRRING", "OVER_POT"),
    ("PREP_POSE", "APPROACHING_TOOL_1"),
    ("PREP_POSE", "APPROACHING_TOOL_2"),
    ("PREP_POSE", "APPROACHING_TOOL_3"),
    ("APPROACHING_TOOL_1", "DOCKING"),
    ("APPROACHING_TOOL_2", "DOCKING"),
    ("APPROACHING_TOOL_3", "DOCKING"),
    ("APPROACHING_TOOL_1", "UNDOCKING"),
    ("APPROACHING_TOOL_2", "UNDOCKING"),
    ("APPROACHING_TOOL_3", "UNDOCKING"),
    ("DOCKING", "APPROACHING_TOOL_1"),
    ("DOCKING", "APPROACHING_TOOL_2"),
    ("DOCKING", "APPROACHING_TOOL_3"),
    ("UNDOCKING", "APPROACHING_TOOL_1"),
    ("UNDOCKING", "APPROACHING_TOOL_2"),
    ("UNDOCKING", "APPROACHING_TOOL_3"),
    ("APPROACHING_TOOL_1", "PREP_POSE"),
    ("APPROACHING_TOOL_2", "PREP_POSE"),
    ("APPROACHING_TOOL_3", "PREP_POSE"),
    ("PREP_POSE", "HOLDING_TOOL"),
)


def _render_svg(
    title: str,
    positions: dict[str, tuple[int, int]],
    edges: tuple[tuple[str, str], ...],
    active_state: str,
    labels: dict[str, str],
) -> bytes:
    lines = []
    for source, target in edges:
        sx, sy = positions[source]
        tx, ty = positions[target]
        opacity = "0.18" if target == "EMERGENCY_STOP" else "0.55"
        lines.append(
            f'<line x1="{sx}" y1="{sy}" x2="{tx}" y2="{ty}" '
            f'stroke="#526176" stroke-width="1.3" opacity="{opacity}" '
            'marker-end="url(#arrow)" />'
        )
    nodes = []
    for state, (x, y) in positions.items():
        label = labels.get(state, state)
        width = max(100, min(165, 28 + len(label) * 7))
        active = state == active_state
        fill = "#2865a6" if active else "#202a3a"
        stroke = "#77b7f2" if active else "#4a5a70"
        color = "#ffffff" if active else "#8c99ad"
        weight = "700" if active else "500"
        nodes.append(
            f'<g transform="translate({x - width // 2},{y - 17})">'
            f'<rect width="{width}" height="34" rx="7" fill="{fill}" '
            f'stroke="{stroke}" stroke-width="{2.4 if active else 1.2}" />'
            f'<text x="{width // 2}" y="22" text-anchor="middle" '
            f'fill="{color}" font-size="11" font-weight="{weight}" '
            'font-family="Segoe UI, Noto Sans, sans-serif">'
            f'{label}</text></g>'
        )
    document = (
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1260 255" '
        'preserveAspectRatio="xMidYMid meet">'
        '<rect width="1260" height="255" rx="8" fill="#151b25" '
        'stroke="#2e3a4d" />'
        f'<text x="14" y="23" fill="#b7c5dc" font-size="14" font-weight="600" '
        f'font-family="Segoe UI, Noto Sans, sans-serif">{title}</text>'
        '<defs><marker id="arrow" markerWidth="8" markerHeight="8" refX="7" '
        'refY="3" orient="auto"><path d="M0,0 L0,6 L8,3 z" '
        'fill="#526176" /></marker></defs>'
        + "".join(lines)
        + "".join(nodes)
        + "</svg>"
    )
    return document.encode("utf-8")


# These 13 + 10 SVG documents are rendered once at import. Runtime state
# changes only swap the corresponding cached document into QSvgWidget.
LAYER2_SVGS = {
    state: _render_svg(
        "Layer 2 — System State",
        LAYER2_POSITIONS,
        LAYER2_EDGES,
        state,
        LAYER2_LABELS,
    )
    for state in LAYER2_POSITIONS
}
LAYER3_SVGS = {
    state: _render_svg(
        "Layer 3 — READY Substate",
        LAYER3_POSITIONS,
        LAYER3_EDGES,
        state,
        LAYER3_LABELS,
    )
    for state in LAYER3_POSITIONS
}


class StateGraphPanel(QFrame):
    def __init__(self, state_backend: StateBackend) -> None:
        super().__init__()
        self.setObjectName("Panel")
        self.snapshot = state_backend.state_snapshot()
        self.layer2_active: str | None = None
        self.layer3_active: str | None = None
        layout = QVBoxLayout(self)
        title = QLabel("State Graph")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        self.layer2_view = QSvgWidget()
        self.layer2_view.setMinimumHeight(245)
        layout.addWidget(self.layer2_view, 1)

        self.layer3_container = QWidget()
        layer3_layout = QVBoxLayout(self.layer3_container)
        layer3_layout.setContentsMargins(0, 0, 0, 0)
        self.layer3_view = QSvgWidget()
        self.layer3_view.setMinimumHeight(245)
        layer3_layout.addWidget(self.layer3_view)
        layout.addWidget(self.layer3_container, 1)
        state_backend.subscribe_state(self.update_state)

    def update_state(self, snapshot: SystemStateSnapshot) -> None:
        self.snapshot = snapshot
        if snapshot.layer2_state != self.layer2_active:
            self.layer2_active = snapshot.layer2_state
            self.layer2_view.load(QByteArray(LAYER2_SVGS[self.layer2_active]))

        layer3 = snapshot.layer3_state
        if layer3 == "PREP_POSE" and snapshot.current_tool != 0:
            layer3 = "HOLDING_TOOL"
        self.layer3_container.setVisible(snapshot.layer2_state == "READY")
        if layer3 in LAYER3_SVGS and layer3 != self.layer3_active:
            self.layer3_active = layer3
            self.layer3_view.load(QByteArray(LAYER3_SVGS[layer3]))
