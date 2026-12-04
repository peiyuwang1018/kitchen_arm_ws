"""Inline SVG state graph whose highlight is updated in place."""

from __future__ import annotations

import json

from PySide6.QtGui import QColor
from PySide6.QtWebEngineWidgets import QWebEngineView
from PySide6.QtWidgets import QFrame, QLabel, QVBoxLayout

from ..backend.base import StateBackend, SystemStateSnapshot


LAYER2_POSITIONS = {
    "BOOT": (90, 60),
    "WAITING_MANUAL_INIT": (310, 60),
    "CALIBRATING": (540, 60),
    "STOWED": (760, 60),
    "READY": (1000, 60),
    "MOVING_TO_HOME": (880, 185),
    "EMERGENCY_STOP": (420, 195),
    "TEACH_ENTERING": (620, 235),
    "TEACHING": (800, 235),
    "TEACH_EXITING": (1060, 235),
}
LAYER2_EDGES = (
    ("BOOT", "WAITING_MANUAL_INIT"),
    ("WAITING_MANUAL_INIT", "CALIBRATING"),
    ("CALIBRATING", "STOWED"),
    ("STOWED", "READY"),
    ("READY", "MOVING_TO_HOME"),
    ("MOVING_TO_HOME", "STOWED"),
    ("EMERGENCY_STOP", "BOOT"),
    ("EMERGENCY_STOP", "MOVING_TO_HOME"),
    ("STOWED", "TEACH_ENTERING"),
    ("TEACH_ENTERING", "TEACHING"),
    ("TEACHING", "TEACH_EXITING"),
    ("TEACH_EXITING", "STOWED"),
    ("EMERGENCY_STOP", "TEACH_EXITING"),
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
    "REPLAYING": (90, 175),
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
    ("PREP_POSE", "REPLAYING"),
    ("REPLAYING", "PREP_POSE"),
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
html, body {{ margin:0; background:#ffffff; color:#1f2328;
  font-family:'Segoe UI','Noto Sans',sans-serif; }}
section {{ margin:5px 8px 12px; border:1px solid #e1e4e8; border-radius:4px;
  background:#fafbfc; }}
h3 {{ margin:7px 12px 0; font-size:13px; color:#374151; }}
svg {{ width:100%; height:auto; display:block; }}
.edge {{ stroke:#b4bcc6; stroke-width:1.3; }}
marker path {{ fill:#b4bcc6; }}
.node rect {{ fill:#ffffff; stroke:#c9ced6; stroke-width:1.1; }}
.node text {{ fill:#4b5563; text-anchor:middle; font-size:11px; }}
.node.active rect {{ fill:#e8f0fb; stroke:#2f6fb3; stroke-width:2; }}
.node.active text {{ fill:#1d4f91; font-weight:700; }}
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
        self.view.setMinimumHeight(140)
        self.view.page().setBackgroundColor(QColor("#ffffff"))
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
