"""Joint-angle plot of a taught trajectory: time axis in s, angles in degrees.

Dependency-free (QPainter). One line per joint in a fixed colour order, a legend,
recessive grid and axes, and the teach controller's phase changes (catch, hold, ...)
as thin vertical markers. Built to grow into the per-joint lanes of the editor.
"""

from __future__ import annotations

import math

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QWidget

# Categorical slots 1-5 of the validated reference palette (dataviz skill), fixed order.
SERIES_COLORS = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac")
SURFACE = "#ffffff"
GRID = "#eceef1"
AXIS = "#c9ced6"
TEXT = "#6b7280"
MARKER = "#9aa1ab"
MAX_POINTS = 800


def nice_step(span: float, target: int) -> float:
    """A 1/2/5 x 10^n step that cuts span into about target intervals."""
    if span <= 0:
        return 1.0
    raw = span / max(1, target)
    power = 10 ** math.floor(math.log10(raw))
    for factor in (1, 2, 5, 10):
        if raw <= factor * power:
            return factor * power
    return 10 * power


def decimate(times, rows, limit: int = MAX_POINTS) -> tuple:
    """Every k-th sample so that at most limit remain (the last one always kept)."""
    n = len(times)
    if n <= limit:
        return list(times), list(rows)
    k = math.ceil(n / limit)
    idx = list(range(0, n, k))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    return [times[i] for i in idx], [rows[i] for i in idx]


class TrajectoryPlot(QWidget):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(200)
        self.times: list = []
        self.series: list = []          # per joint: list of degrees
        self.labels: list = []
        self.events: list = []          # (t, label)
        self.message = "Select a recording"
        self.cursor: float | None = None    # s on the recording's time axis, e.g. during a replay
        self.cursor_label = ""

    def clear(self, message: str = "Select a recording") -> None:
        self.times, self.series, self.events, self.message = [], [], [], message
        self.cursor = None
        self.update()

    def set_cursor(self, t: float | None, label: str = "") -> None:
        """A sweeping time line: the part already played is shaded."""
        self.cursor, self.cursor_label = t, label
        self.update()

    def set_trajectory(self, times, positions_rad, labels, events=()) -> None:
        times, rows = decimate(list(times), list(positions_rad))
        self.times = times
        self.labels = list(labels)
        self.series = [[math.degrees(row[k]) for row in rows] for k in range(len(self.labels))]
        self.events = [(float(t), str(label)) for t, label in events]
        self.message = ""
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt API
        super().paintEvent(event)
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(SURFACE))
        font = QFont(self.font())
        font.setPointSizeF(max(8.0, font.pointSizeF() - 1))
        p.setFont(font)
        metrics = p.fontMetrics()
        legend_h = metrics.height() + 8
        plot = QRectF(52, 10 + legend_h, self.width() - 64, self.height() - 40 - legend_h)
        if plot.width() < 40 or plot.height() < 40:
            return
        if not self.times or not self.series:
            p.setPen(QColor(TEXT))
            p.drawText(plot, Qt.AlignCenter, self.message)
            return

        t0, t1 = self.times[0], self.times[-1]
        if t1 - t0 < 1e-6:
            t1 = t0 + 1.0
        values = [v for line in self.series for v in line]
        lo, hi = min(values), max(values)
        pad = max(2.0, 0.06 * (hi - lo))
        lo, hi = lo - pad, hi + pad

        def x(t: float) -> float:
            return plot.left() + plot.width() * (t - t0) / (t1 - t0)

        def y(v: float) -> float:
            return plot.bottom() - plot.height() * (v - lo) / (hi - lo)

        # grid and tick labels (recessive)
        p.setPen(QPen(QColor(GRID), 1))
        step = nice_step(hi - lo, 5)
        v = math.ceil(lo / step) * step
        while v <= hi:
            p.setPen(QPen(QColor(GRID), 1))
            p.drawLine(QPointF(plot.left(), y(v)), QPointF(plot.right(), y(v)))
            p.setPen(QColor(TEXT))
            p.drawText(QRectF(0, y(v) - 8, plot.left() - 6, 16), Qt.AlignRight | Qt.AlignVCenter,
                       f"{v:.0f}°")
            v += step
        tstep = nice_step(t1 - t0, 8)
        t = math.ceil(t0 / tstep) * tstep
        while t <= t1 + 1e-9:
            p.setPen(QColor(TEXT))
            p.drawText(QRectF(x(t) - 30, plot.bottom() + 4, 60, 16), Qt.AlignHCenter | Qt.AlignTop,
                       f"{t:g} s")
            t += tstep
        p.setPen(QPen(QColor(AXIS), 1))
        p.drawLine(QPointF(plot.left(), plot.bottom()), QPointF(plot.right(), plot.bottom()))

        # phase-change markers
        for te, label in self.events:
            if not t0 <= te <= t1:
                continue
            pen = QPen(QColor(MARKER), 1, Qt.DashLine)
            p.setPen(pen)
            p.drawLine(QPointF(x(te), plot.top()), QPointF(x(te), plot.bottom()))
            p.setPen(QColor(TEXT))
            p.drawText(QPointF(x(te) + 3, plot.top() + metrics.ascent()), label)

        # replay cursor: played part shaded, a line at the current time
        if self.cursor is not None:
            c = min(max(self.cursor, t0), t1)
            p.fillRect(QRectF(plot.left(), plot.top(), x(c) - plot.left(), plot.height()), QColor(47, 111, 179, 22))

        # one 2 px line per joint
        for k, line in enumerate(self.series):
            path = QPainterPath(QPointF(x(self.times[0]), y(line[0])))
            for tt, vv in zip(self.times[1:], line[1:]):
                path.lineTo(x(tt), y(vv))
            p.setPen(QPen(QColor(SERIES_COLORS[k % len(SERIES_COLORS)]), 2))
            p.drawPath(path)

        if self.cursor is not None:
            c = min(max(self.cursor, t0), t1)
            p.setPen(QPen(QColor("#2f6fb3"), 2))
            p.drawLine(QPointF(x(c), plot.top()), QPointF(x(c), plot.bottom()))
            if self.cursor_label:
                p.setPen(QColor("#2f6fb3"))
                w = metrics.horizontalAdvance(self.cursor_label) + 8
                lx = x(c) + 4 if x(c) + 4 + w < plot.right() else x(c) - 4 - w
                p.drawText(QPointF(lx, plot.bottom() - 6), self.cursor_label)

        # legend above the plot: swatch + name in text colour
        lx = plot.left()
        for k, name in enumerate(self.labels):
            p.fillRect(QRectF(lx, 12, 14, 3), QColor(SERIES_COLORS[k % len(SERIES_COLORS)]))
            p.setPen(QColor(TEXT))
            p.drawText(QPointF(lx + 18, 10 + metrics.ascent() - 2), name)
            lx += 26 + metrics.horizontalAdvance(name)
