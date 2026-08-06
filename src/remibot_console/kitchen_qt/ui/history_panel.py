"""Recording history browser with offline analysis and ROS2 replay controls."""

from __future__ import annotations

import os
import signal
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from threading import Thread

import yaml
from PySide6.QtCore import Qt, QUrl, Signal
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QAbstractItemView,
    QDialog,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPushButton,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)


class HistoryPanel(QWidget):
    """Browse completed recording segments without watching the filesystem."""

    analysis_finished = Signal(int, str, str)
    replay_output = Signal(str)
    replay_finished = Signal(int)

    def __init__(
        self,
        recordings_dir: Path | None = None,
        analyzer_script: Path | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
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
        self.selected_segment: Path | None = None
        self.replay_process: subprocess.Popen[str] | None = None

        self.analysis_finished.connect(self._analysis_finished)
        self.replay_output.connect(self._append_replay_output)
        self.replay_finished.connect(self._replay_finished)
        self._build()
        self.refresh_segments()

    def _build(self) -> None:
        layout = QVBoxLayout(self)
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

        button_row = QHBoxLayout()
        self.analyze_button = QPushButton("Analyze")
        self.analyze_button.setEnabled(False)
        self.analyze_button.clicked.connect(self.analyze_selected)
        self.replay_button = QPushButton("Replay to ROS")
        self.replay_button.setEnabled(False)
        self.replay_button.clicked.connect(self.replay_selected)
        self.stop_replay_button = QPushButton("Stop replay")
        self.stop_replay_button.setEnabled(False)
        self.stop_replay_button.clicked.connect(self.stop_replay)
        button_row.addWidget(self.analyze_button)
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
        self.analyze_button.setEnabled(False)
        self.replay_button.setEnabled(False)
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
            self.analyze_button.setEnabled(False)
            self.replay_button.setEnabled(False)
            return
        self.selected_segment = Path(str(item.data(Qt.UserRole)))
        try:
            metadata = (self.selected_segment / "metadata.yaml").read_text(
                encoding="utf-8"
            )
        except OSError as exc:
            metadata = f"Unable to read metadata.yaml: {exc}"
        self.metadata_text.setPlainText(metadata)
        self.analyze_button.setEnabled(True)
        self.replay_button.setEnabled(self.replay_process is None)

    def analysis_command(self, segment_dir: Path) -> list[str]:
        return [sys.executable, str(self.analyzer_script), str(segment_dir)]

    def analyze_selected(self) -> None:
        if self.selected_segment is None:
            return
        if not self.analyzer_script.is_file():
            QMessageBox.warning(
                self,
                "Analyze",
                f"Analysis script not found: {self.analyzer_script}",
            )
            return
        segment_dir = self.selected_segment
        self.analyze_button.setEnabled(False)
        Thread(
            target=self._run_analysis,
            args=(segment_dir,),
            daemon=True,
        ).start()

    def _run_analysis(self, segment_dir: Path) -> None:
        try:
            completed = subprocess.run(
                self.analysis_command(segment_dir),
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
            )
        except OSError as exc:
            self.analysis_finished.emit(-1, str(exc), str(segment_dir))

    def _analysis_finished(
        self,
        return_code: int,
        output: str,
        segment_dir_text: str,
    ) -> None:
        self.analyze_button.setEnabled(self.selected_segment is not None)
        title = "Analysis complete" if return_code == 0 else "Analysis failed"
        self._show_output_dialog(title, output or "(no output)")
        if return_code != 0:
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
