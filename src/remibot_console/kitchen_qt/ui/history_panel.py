"""Recording controls, segment history, offline analysis and ROS2 replay."""

from __future__ import annotations

import os
import signal
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from threading import Thread

import yaml
from PySide6.QtCore import Qt, QTimer, QUrl, Signal
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QAbstractItemView,
    QDialog,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from ..feedback import write_segment_notes

# The recorder writes metadata.yaml when a segment closes; refresh after this.
SEGMENT_REFRESH_DELAY_MS = 1500


class HistoryPanel(QWidget):
    """Browse completed recording segments without watching the filesystem."""

    analysis_finished = Signal(int, str, str, str)
    replay_output = Signal(str)
    replay_finished = Signal(int)

    def __init__(
        self,
        recordings_dir: Path | None = None,
        analyzer_script: Path | None = None,
        parent: QWidget | None = None,
        backend=None,
        gravity_script: Path | None = None,
    ) -> None:
        super().__init__(parent)
        self.backend = backend
        workspace = Path("~/kitchen_arm_ws").expanduser()
        self.recordings_dir = (
            recordings_dir.expanduser()
            if recordings_dir is not None
            else workspace / "data" / "recordings"
        )
        self.analyzer_script = (
            analyzer_script.expanduser()
            if analyzer_script is not None
            else workspace / "scripts" / "analyze_run.py"
        )
        self.gravity_script = (
            gravity_script.expanduser()
            if gravity_script is not None
            else self.analyzer_script.with_name("gravity_replay.py")
        )
        self.selected_segment: Path | None = None
        self.replay_process: subprocess.Popen[str] | None = None

        self.analysis_finished.connect(self._analysis_finished)
        self.replay_output.connect(self._append_replay_output)
        self.replay_finished.connect(self._replay_finished)
        self._build()
        if backend is not None:
            backend.segment_service_result.connect(self._segment_service_result)
        self.refresh_segments()

    def _build(self) -> None:
        layout = QVBoxLayout(self)
        recording_row = QHBoxLayout()
        recording_title = QLabel("Recording")
        recording_title.setObjectName("SectionTitle")
        recording_row.addWidget(recording_title)
        self.start_segment_button = QPushButton("Start segment")
        self.start_segment_button.setToolTip(
            "Calls /remibot/recording/start_segment. Start before the first command; "
            "end after the final hold has settled."
        )
        self.start_segment_button.clicked.connect(lambda: self.request_segment("start"))
        self.end_segment_button = QPushButton("End segment")
        self.end_segment_button.setToolTip("Calls /remibot/recording/end_segment.")
        self.end_segment_button.clicked.connect(lambda: self.request_segment("end"))
        self.recording_status = QLabel("Recorder: idle (manual segment not requested)")
        self.recording_status.setObjectName("Muted")
        self.recording_status.setWordWrap(True)
        recording_row.addWidget(self.start_segment_button)
        recording_row.addWidget(self.end_segment_button)
        recording_row.addWidget(self.recording_status, 1)
        layout.addLayout(recording_row)
        if self.backend is None:
            self.start_segment_button.setEnabled(False)
            self.end_segment_button.setEnabled(False)
            self.recording_status.setText("Recorder controls need a backend")

        header = QHBoxLayout()
        header.addWidget(QLabel(f"Recordings: {self.recordings_dir}"))
        header.addStretch(1)
        refresh = QPushButton("Refresh")
        refresh.clicked.connect(self.refresh_segments)
        header.addWidget(refresh)
        layout.addLayout(header)

        splitter = QSplitter(Qt.Horizontal)
        self.segment_table = QTableWidget(0, 4)
        self.segment_table.setHorizontalHeaderLabels(
            ["Start time", "Duration", "Trigger", "Motors ready"]
        )
        self.segment_table.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.Stretch
        )
        for column in range(1, 4):
            self.segment_table.horizontalHeader().setSectionResizeMode(
                column, QHeaderView.ResizeToContents
            )
        self.segment_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.segment_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.segment_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.segment_table.itemSelectionChanged.connect(self._selection_changed)
        splitter.addWidget(self.segment_table)

        details = QWidget()
        details_layout = QVBoxLayout(details)
        details_layout.addWidget(QLabel("metadata.yaml"))
        self.metadata_text = QTextEdit()
        self.metadata_text.setReadOnly(True)
        details_layout.addWidget(self.metadata_text, 1)

        notes_row = QHBoxLayout()
        notes_row.addWidget(QLabel("Notes"))
        self.notes_edit = QLineEdit()
        self.notes_edit.setPlaceholderText("pose name, payload, approach direction, operator ...")
        self.notes_edit.setEnabled(False)
        notes_row.addWidget(self.notes_edit, 1)
        self.save_notes_button = QPushButton("Save notes")
        self.save_notes_button.setEnabled(False)
        self.save_notes_button.clicked.connect(self.save_notes)
        notes_row.addWidget(self.save_notes_button)
        details_layout.addLayout(notes_row)

        button_row = QHBoxLayout()
        self.analyze_button = QPushButton("Analyze")
        self.analyze_button.setEnabled(False)
        self.analyze_button.clicked.connect(self.analyze_selected)
        self.gravity_button = QPushButton("Gravity replay")
        self.gravity_button.setToolTip(
            "Runs scripts/gravity_replay.py on the segment (offline; no CAN, no commands) "
            "and writes <segment>/gravity/."
        )
        self.gravity_button.setEnabled(False)
        self.gravity_button.clicked.connect(self.gravity_replay_selected)
        self.replay_button = QPushButton("Replay to ROS")
        self.replay_button.setEnabled(False)
        self.replay_button.clicked.connect(self.replay_selected)
        self.stop_replay_button = QPushButton("Stop replay")
        self.stop_replay_button.setEnabled(False)
        self.stop_replay_button.clicked.connect(self.stop_replay)
        button_row.addWidget(self.analyze_button)
        button_row.addWidget(self.gravity_button)
        button_row.addWidget(self.replay_button)
        button_row.addWidget(self.stop_replay_button)
        button_row.addStretch(1)
        details_layout.addLayout(button_row)

        details_layout.addWidget(QLabel("Replay log"))
        self.replay_log = QTextEdit()
        self.replay_log.setReadOnly(True)
        self.replay_log.setMaximumHeight(150)
        details_layout.addWidget(self.replay_log)
        splitter.addWidget(details)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        layout.addWidget(splitter, 1)

    def refresh_segments(self) -> None:
        previously_selected = self.selected_segment
        self.segment_table.clearSelection()
        self.segment_table.setCurrentCell(-1, -1)
        self.selected_segment = None
        self.metadata_text.clear()
        self._set_selection_controls(False)
        segments = self._load_segments()
        restored_row: int | None = None
        self.segment_table.setRowCount(len(segments))
        for row, (segment_dir, metadata) in enumerate(segments):
            if segment_dir == previously_selected:
                restored_row = row
            start_time = str(metadata.get("start_time_iso", segment_dir.name))
            duration = float(metadata.get("duration_sec", 0.0))
            trigger = str(metadata.get("trigger", "unknown"))
            motors_ready = bool(metadata.get("motors_ready_at_start", False))
            values = [
                start_time,
                f"{duration:.3f} s",
                trigger,
                "yes" if motors_ready else "no",
            ]
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                if column == 0:
                    item.setData(Qt.UserRole, str(segment_dir))
                self.segment_table.setItem(row, column, item)
        if restored_row is not None:
            self.segment_table.selectRow(restored_row)

    def _load_segments(self) -> list[tuple[Path, dict]]:
        if not self.recordings_dir.is_dir():
            return []
        segments: list[tuple[Path, dict]] = []
        for segment_dir in self.recordings_dir.iterdir():
            metadata_path = segment_dir / "metadata.yaml"
            mcap_path = segment_dir / "segment.mcap"
            if (
                not segment_dir.is_dir()
                or not metadata_path.is_file()
                or not mcap_path.is_file()
            ):
                continue
            try:
                metadata = yaml.safe_load(
                    metadata_path.read_text(encoding="utf-8")
                ) or {}
            except (OSError, yaml.YAMLError):
                continue
            segments.append((segment_dir, metadata))
        return sorted(segments, key=self._segment_sort_key, reverse=True)

    @staticmethod
    def _segment_sort_key(segment: tuple[Path, dict]) -> float:
        segment_dir, metadata = segment
        try:
            return datetime.fromisoformat(
                str(metadata.get("start_time_iso", ""))
            ).timestamp()
        except ValueError:
            return segment_dir.stat().st_mtime

    def _selection_changed(self) -> None:
        row = self.segment_table.currentRow()
        item = self.segment_table.item(row, 0) if row >= 0 else None
        if item is None:
            self.selected_segment = None
            self.metadata_text.clear()
            self._set_selection_controls(False)
            return
        self.selected_segment = Path(str(item.data(Qt.UserRole)))
        try:
            metadata = (self.selected_segment / "metadata.yaml").read_text(
                encoding="utf-8"
            )
        except OSError as exc:
            metadata = f"Unable to read metadata.yaml: {exc}"
        self.metadata_text.setPlainText(metadata)
        self._set_selection_controls(True)
        try:
            notes = (yaml.safe_load(metadata) or {}).get("notes", "")
        except (yaml.YAMLError, AttributeError):
            notes = ""
        self.notes_edit.setText(str(notes or ""))

    def _set_selection_controls(self, selected: bool) -> None:
        self.analyze_button.setEnabled(selected)
        self.gravity_button.setEnabled(selected)
        self.replay_button.setEnabled(selected and self.replay_process is None)
        self.notes_edit.setEnabled(selected)
        self.save_notes_button.setEnabled(selected)
        if not selected:
            self.notes_edit.clear()

    # --- recording controls -------------------------------------------------

    def request_segment(self, action: str) -> None:
        if self.backend is None:
            return
        self.recording_status.setText(f"Recorder: requesting {action} ...")
        self.backend.request_segment(action)

    def _segment_service_result(self, action: str, accepted: bool, message: str) -> None:
        prefix = "Recorder" if accepted else "Recorder rejected"
        self.recording_status.setText(f"{prefix} ({action}): {message}")
        if accepted and action == "end":
            QTimer.singleShot(SEGMENT_REFRESH_DELAY_MS, self.refresh_segments)

    def save_notes(self) -> None:
        if self.selected_segment is None:
            return
        segment_dir = self.selected_segment
        try:
            write_segment_notes(segment_dir, self.notes_edit.text().strip())
        except (OSError, ValueError, yaml.YAMLError) as exc:
            QMessageBox.warning(self, "Save notes", f"Could not update metadata.yaml: {exc}")
            return
        self.metadata_text.setPlainText(
            (segment_dir / "metadata.yaml").read_text(encoding="utf-8")
        )

    def analysis_command(self, segment_dir: Path) -> list[str]:
        return [sys.executable, str(self.analyzer_script), str(segment_dir)]

    def gravity_command(self, segment_dir: Path) -> list[str]:
        return [sys.executable, str(self.gravity_script), str(segment_dir)]

    def analyze_selected(self) -> None:
        self._start_offline_job("analyze", self.analyzer_script, self.analyze_button)

    def gravity_replay_selected(self) -> None:
        self._start_offline_job("gravity", self.gravity_script, self.gravity_button)

    def _start_offline_job(self, kind: str, script: Path, button: QPushButton) -> None:
        if self.selected_segment is None:
            return
        if not script.is_file():
            QMessageBox.warning(self, kind.title(), f"Script not found: {script}")
            return
        segment_dir = self.selected_segment
        button.setEnabled(False)
        Thread(
            target=self._run_analysis,
            args=(segment_dir, kind),
            daemon=True,
        ).start()

    def _run_analysis(self, segment_dir: Path, kind: str = "analyze") -> None:
        command = (
            self.gravity_command(segment_dir)
            if kind == "gravity"
            else self.analysis_command(segment_dir)
        )
        try:
            completed = subprocess.run(
                command,
                capture_output=True,
                text=True,
                check=False,
            )
            output = completed.stdout
            if completed.stderr:
                output += ("\n" if output else "") + completed.stderr
            self.analysis_finished.emit(
                completed.returncode,
                output,
                str(segment_dir),
                kind,
            )
        except OSError as exc:
            self.analysis_finished.emit(-1, str(exc), str(segment_dir), kind)

    def _analysis_finished(
        self,
        return_code: int,
        output: str,
        segment_dir_text: str,
        kind: str = "analyze",
    ) -> None:
        selected = self.selected_segment is not None
        self.analyze_button.setEnabled(selected)
        self.gravity_button.setEnabled(selected)
        label = "Gravity replay" if kind == "gravity" else "Analysis"
        # gravity_replay exits 2 when the segment has no valid feedback sample.
        title = f"{label} complete" if return_code == 0 else f"{label} failed ({return_code})"
        self._show_output_dialog(title, output or "(no output)")
        if return_code != 0 or kind == "gravity":
            return
        segment_dir = Path(segment_dir_text)
        for image_name in ("q_ref_vs_actual.png", "effort.png"):
            image_path = segment_dir / image_name
            if image_path.is_file():
                QDesktopServices.openUrl(QUrl.fromLocalFile(str(image_path)))

    def _show_output_dialog(self, title: str, output: str) -> None:
        dialog = QDialog(self)
        dialog.setWindowTitle(title)
        dialog.resize(760, 520)
        layout = QVBoxLayout(dialog)
        text = QTextEdit()
        text.setReadOnly(True)
        text.setPlainText(output)
        close = QPushButton("Close")
        close.clicked.connect(dialog.accept)
        layout.addWidget(text, 1)
        layout.addWidget(close, 0, Qt.AlignRight)
        dialog.exec()

    @staticmethod
    def replay_command(segment_dir: Path) -> list[str]:
        return [
            "ros2",
            "bag",
            "play",
            str(segment_dir / "segment.mcap"),
            "--disable-keyboard-controls",
        ]

    def replay_selected(self) -> None:
        if self.selected_segment is None or self.replay_process is not None:
            return
        command = self.replay_command(self.selected_segment)
        self.replay_log.clear()
        self.replay_log.append("$ " + " ".join(command))
        try:
            process = subprocess.Popen(
                command,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
        except OSError as exc:
            self.replay_log.append(f"Failed to start replay: {exc}")
            return
        self.replay_process = process
        self.replay_button.setEnabled(False)
        self.stop_replay_button.setEnabled(True)
        Thread(target=self._watch_replay, args=(process,), daemon=True).start()

    def _watch_replay(self, process: subprocess.Popen[str]) -> None:
        if process.stdout is not None:
            for line in process.stdout:
                self.replay_output.emit(line.rstrip())
        self.replay_finished.emit(process.wait())

    def _append_replay_output(self, line: str) -> None:
        self.replay_log.append(line)

    def _replay_finished(self, return_code: int) -> None:
        self.replay_log.append(f"Replay exited with code {return_code}")
        self.replay_process = None
        self.stop_replay_button.setEnabled(False)
        self.replay_button.setEnabled(self.selected_segment is not None)

    def stop_replay(self) -> None:
        process = self.replay_process
        if process is None or process.poll() is not None:
            return
        self.replay_log.append("Stopping replay...")
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except (OSError, ProcessLookupError):
            process.terminate()

    def shutdown(self) -> None:
        process = self.replay_process
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=1.0)
        except (OSError, ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except (OSError, ProcessLookupError):
                pass
