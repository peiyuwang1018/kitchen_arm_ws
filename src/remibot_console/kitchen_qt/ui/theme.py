"""Qt stylesheets for the operator console. The light one is the default; the dark one is kept for reference."""

STYLE_SHEET = """
QWidget {
    background: #0f141c;
    color: #e6ebf4;
    font-family: "Segoe UI", "Microsoft YaHei", "Noto Sans", sans-serif;
    font-size: 14px;
}
QLabel {
    background: transparent;
}
QMainWindow, QDialog {
    background: #0f141c;
}
QFrame#TopBar, QFrame#Panel {
    background: #151b25;
    border: 1px solid #2e3a4d;
    border-radius: 8px;
}
QLabel#SectionTitle {
    background: transparent;
    color: #b7c5dc;
    font-size: 15px;
    font-weight: 600;
}
QLabel#Muted {
    background: transparent;
    color: #8c99ad;
}
QLabel#Pill {
    background: #202a3a;
    border: 1px solid #35445c;
    border-radius: 6px;
    padding: 5px 9px;
}
QLabel#SimPill {
    background: #2e2450;
    border: 1px solid #7c63d6;
    border-radius: 6px;
    color: #d8ccff;
    font-weight: 600;
    padding: 5px 9px;
}
QLabel#VisualizationFrame {
    background: #202a3a;
    border: 1px solid #35445c;
    border-radius: 7px;
    color: #aebbd0;
    padding: 16px;
}
QPushButton {
    background: #2865a6;
    border: 1px solid #3578bf;
    border-radius: 7px;
    color: #edf5ff;
    padding: 7px 12px;
    min-height: 24px;
}
QPushButton:hover {
    background: #347abe;
}
QPushButton:pressed {
    background: #3f8cd7;
}
QPushButton:disabled {
    background: #2b3340;
    border-color: #3b4657;
    color: #727f92;
}
QPushButton#Danger {
    background: #b83b42;
    border-color: #d6555c;
}
QPushButton#Danger:hover {
    background: #d04a52;
}
QComboBox, QLineEdit, QDoubleSpinBox, QSpinBox {
    background: #1d2635;
    border: 1px solid #35445c;
    border-radius: 6px;
    padding: 5px 8px;
    selection-background-color: #347abe;
}
QComboBox::drop-down {
    border: 0;
    width: 24px;
}
QTabWidget::pane {
    border: 1px solid #2e3a4d;
    border-radius: 8px;
    top: -1px;
}
QTabBar::tab {
    background: #1a2230;
    border: 1px solid #2e3a4d;
    border-bottom: none;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    padding: 8px 14px;
    margin-right: 2px;
    color: #aebbd0;
}
QTabBar::tab:selected {
    background: #2865a6;
    color: #ffffff;
}
QTableWidget, QTextEdit, QListWidget {
    background: #121821;
    alternate-background-color: #171f2b;
    border: 1px solid #2e3a4d;
    border-radius: 7px;
    gridline-color: #2e3a4d;
}
QHeaderView::section {
    background: #202a3a;
    color: #c8d3e5;
    border: 0;
    border-right: 1px solid #2e3a4d;
    padding: 7px;
}
QSlider::groove:horizontal {
    height: 6px;
    background: #263247;
    border-radius: 3px;
}
QSlider::handle:horizontal {
    width: 16px;
    margin: -5px 0;
    border-radius: 8px;
    background: #66c9a4;
}
"""

# Light theme, the default: plain white panels in the spirit of RViz / the
# MoveIt Setup Assistant. Neutral buttons; one restrained accent (#2f6fb3) for
# the selected tab, focus and slider; red only for the emergency stop.
ACCENT = "#2f6fb3"

LIGHT_STYLE_SHEET = """
QWidget {
    background: #f5f6f8;
    color: #1f2328;
    font-family: "Segoe UI", "Microsoft YaHei", "Noto Sans", sans-serif;
    font-size: 13px;
}
QLabel {
    background: transparent;
}
QMainWindow, QDialog {
    background: #f5f6f8;
}
QFrame#TopBar, QFrame#Panel {
    background: #ffffff;
    border: 1px solid #dcdfe4;
    border-radius: 4px;
}
QLabel#SectionTitle {
    background: transparent;
    color: #374151;
    font-size: 13px;
    font-weight: 600;
}
QLabel#Muted {
    background: transparent;
    color: #6b7280;
}
QLabel#Pill {
    background: #f3f4f6;
    border: 1px solid #e1e4e8;
    border-radius: 4px;
    padding: 4px 8px;
}
QLabel#SimPill {
    background: #ede9fe;
    border: 1px solid #a78bfa;
    border-radius: 4px;
    color: #5b21b6;
    font-weight: 600;
    padding: 4px 8px;
}
QLabel#VisualizationFrame {
    background: #f3f4f6;
    border: 1px solid #e1e4e8;
    border-radius: 4px;
    color: #4b5563;
    padding: 16px;
}
QPushButton {
    background: #f6f7f9;
    border: 1px solid #c9ced6;
    border-radius: 4px;
    color: #1f2328;
    padding: 5px 10px;
    min-height: 22px;
}
QPushButton:hover {
    background: #eceff3;
    border-color: #aeb5bf;
}
QPushButton:pressed {
    background: #e2e6eb;
}
QPushButton:focus {
    border-color: #2f6fb3;
}
QPushButton:disabled {
    background: #f6f7f9;
    border-color: #e3e6ea;
    color: #a8b0bb;
}
QPushButton#Danger {
    background: #c62828;
    border-color: #a61f1f;
    color: #ffffff;
    font-weight: 600;
}
QPushButton#Danger:hover {
    background: #b02222;
}
QPushButton#Danger:disabled {
    background: #f1d5d5;
    border-color: #e8c0c0;
    color: #ffffff;
}
QPushButton#Primary {
    background: #2f6fb3;
    border-color: #285f9a;
    color: #ffffff;
    font-weight: 600;
}
QPushButton#Primary:hover {
    background: #285f9a;
}
QPushButton#Caution {
    background: #ffffff;
    border: 1px solid #c62828;
    color: #b42318;
    font-weight: 600;
}
QPushButton#Caution:hover {
    background: #fdecea;
}
QPushButton#Caution:disabled {
    background: #ffffff;
    border-color: #efd4d4;
    color: #d8aaaa;
}
QPushButton#Attention {
    background: #fff4e0;
    border: 1px solid #d97706;
    color: #8a4b05;
    font-weight: 600;
}
QPushButton#Attention:hover {
    background: #ffe9c2;
}
QPushButton#Attention:disabled {
    background: #f6f7f9;
    border-color: #e3e6ea;
    color: #a8b0bb;
    font-weight: 400;
}
QComboBox, QLineEdit, QDoubleSpinBox, QSpinBox {
    background: #ffffff;
    border: 1px solid #c9ced6;
    border-radius: 4px;
    padding: 4px 6px;
    selection-background-color: #2f6fb3;
    selection-color: #ffffff;
}
QComboBox:focus, QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus {
    border-color: #2f6fb3;
}
QComboBox::drop-down {
    border: 0;
    width: 22px;
}
QComboBox QAbstractItemView {
    background: #ffffff;
    border: 1px solid #c9ced6;
    selection-background-color: #e8f0fb;
    selection-color: #1f2328;
}
QTabWidget::pane {
    background: #f5f6f8;
    border: 1px solid #dcdfe4;
    border-radius: 4px;
    top: -1px;
}
QTabBar::tab {
    background: transparent;
    border: 0;
    border-bottom: 2px solid transparent;
    padding: 7px 14px;
    margin-right: 2px;
    color: #4b5563;
}
QTabBar::tab:hover {
    color: #1f2328;
}
QTabBar::tab:selected {
    color: #1f2328;
    font-weight: 600;
    border-bottom: 2px solid #2f6fb3;
}
QTableWidget, QTextEdit, QListWidget {
    background: #ffffff;
    alternate-background-color: #f7f8fa;
    border: 1px solid #dcdfe4;
    border-radius: 4px;
    gridline-color: #e5e7eb;
    selection-background-color: #e8f0fb;
    selection-color: #1f2328;
}
QHeaderView::section {
    background: #f3f4f6;
    color: #374151;
    border: 0;
    border-right: 1px solid #e5e7eb;
    border-bottom: 1px solid #e5e7eb;
    padding: 5px;
    font-weight: 600;
}
QRadioButton, QCheckBox {
    background: transparent;
}
QSlider::groove:horizontal {
    height: 4px;
    background: #dfe3e8;
    border-radius: 2px;
}
QSlider::handle:horizontal {
    width: 14px;
    margin: -6px 0;
    border-radius: 7px;
    background: #ffffff;
    border: 2px solid #2f6fb3;
}
QScrollBar:vertical, QScrollBar:horizontal {
    background: transparent;
    border: 0;
    width: 10px;
    height: 10px;
}
QScrollBar::handle:vertical, QScrollBar::handle:horizontal {
    background: #cfd4db;
    border-radius: 4px;
    min-height: 24px;
    min-width: 24px;
}
QScrollBar::add-line, QScrollBar::sub-line, QScrollBar::add-page, QScrollBar::sub-page {
    background: transparent;
    border: 0;
    width: 0;
    height: 0;
}
QToolTip {
    background: #ffffff;
    color: #1f2328;
    border: 1px solid #c9ced6;
    padding: 4px;
}
"""
