"""Inline SVG state graph whose highlight is updated in place."""

from __future__ import annotations

import json

from PySide6.QtGui import QColor
from PySide6.QtWebEngineWidgets import QWebEngineView
from PySide6.QtWidgets import QFrame, QLabel, QVBoxLayout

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


def _svg_graph(
    graph_id: str,
    title: str,
    positions: dict[str, tuple[int, int]],
    edges: tuple[tuple[str, str], ...],
) -> str:
    lines = []
    for source, target in edges:
        sx, sy = positions[source]
        tx, ty = positions[target]
        lines.append(
            f'<line x1="{sx}" y1="{sy}" x2="{tx}" y2="{ty}" '
            f'class="edge" marker-end="url(#{graph_id}-arrow)" />'
        )
    nodes = []
    for state, (x, y) in positions.items():
        width = max(105, min(190, 18 + len(state) * 7))
        nodes.append(
            f'<g id="{graph_id}-{state}" class="node" '
            f'transform="translate({x - width // 2},{y - 17})">'
            f'<rect width="{width}" height="34" rx="7" />'
            f'<text x="{width // 2}" y="22">{state}</text></g>'
        )
    return (
        f'<section id="{graph_id}-section"><h3>{title}</h3>'
        f'<svg id="{graph_id}" viewBox="0 0 1260 255" '
        'preserveAspectRatio="xMidYMid meet">'
        f'<defs><marker id="{graph_id}-arrow" markerWidth="8" markerHeight="8" refX="7" '
        'refY="3" orient="auto"><path d="M0,0 L0,6 L8,3 z" /></marker></defs>'
        + "".join(lines)
        + "".join(nodes)
        + "</svg></section>"
    )


HTML = f"""<!doctype html>
<html><head><meta charset="utf-8"><style>
html, body {{ margin:0; background:#121821; color:#c8d3e5;
  font-family:'Segoe UI','Noto Sans',sans-serif; }}
section {{ margin:5px 8px 12px; border:1px solid #2e3a4d; border-radius:8px;
  background:#151b25; }}
h3 {{ margin:7px 12px 0; font-size:14px; color:#b7c5dc; }}
svg {{ width:100%; height:245px; }}
.edge {{ stroke:#526176; stroke-width:1.4; opacity:.72; }}
marker path {{ fill:#526176; }}
.node rect {{ fill:#202a3a; stroke:#4a5a70; stroke-width:1.2; }}
.node text {{ fill:#8c99ad; text-anchor:middle; font-size:11px; }}
.node.active rect {{ fill:#2865a6; stroke:#77b7f2; stroke-width:2.4; }}
.node.active text {{ fill:white; font-weight:700; }}
</style></head><body>
{_svg_graph('layer2', 'Layer 2 — System State', LAYER2_POSITIONS, LAYER2_EDGES)}
{_svg_graph('layer3', 'Layer 3 — READY Substate', LAYER3_POSITIONS, LAYER3_EDGES)}
<script>
function highlight(graph, state) {{
  document.querySelectorAll('#' + graph + ' .node').forEach(
    node => node.classList.remove('active'));
  const selected = document.getElementById(graph + '-' + state);
  if (selected) selected.classList.add('active');
}}
function setRemibotState(layer2, layer3) {{
  highlight('layer2', layer2);
  highlight('layer3', layer3 || '');
  document.getElementById('layer3-section').style.display =
    layer2 === 'READY' ? 'block' : 'none';
}}
</script></body></html>"""


class StateGraphPanel(QFrame):
    def __init__(self, state_backend: StateBackend) -> None:
        super().__init__()
        self.setObjectName("Panel")
        self.snapshot = state_backend.state_snapshot()
        self.loaded = False
        layout = QVBoxLayout(self)
        title = QLabel("State Graph")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)
        self.view = QWebEngineView()
        self.view.setMinimumHeight(500)
        self.view.page().setBackgroundColor(QColor("#121821"))
        self.view.loadFinished.connect(self._loaded)
        self.view.setHtml(HTML)
        layout.addWidget(self.view, 1)
        state_backend.subscribe_state(self.update_state)

    def _loaded(self, success: bool) -> None:
        self.loaded = success
        if success:
            self._apply_highlight()

    def update_state(self, snapshot: SystemStateSnapshot) -> None:
        self.snapshot = snapshot
        if self.loaded:
            self._apply_highlight()

    def _apply_highlight(self) -> None:
        layer3 = self.snapshot.layer3_state
        if layer3 == "PREP_POSE" and self.snapshot.current_tool != 0:
            layer3 = "HOLDING_TOOL"
        script = (
            "setRemibotState("
            f"{json.dumps(self.snapshot.layer2_state)}, {json.dumps(layer3)});"
        )
        self.view.page().runJavaScript(script)
