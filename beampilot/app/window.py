"""Main PyQt6 window with the controls sidebar and the Three.js webview."""

from __future__ import annotations

from pathlib import Path

from PyQt6.QtCore import QUrl
from PyQt6.QtWebEngineWidgets import QWebEngineView
from PyQt6.QtWidgets import (
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QVBoxLayout,
    QWidget,
)

ASSETS_DIR = Path(__file__).parent / "assets"
SIDEBAR_WIDTH = 280

SIDEBAR_STYLE = """
QWidget#sidebar {
    background-color: #14141a;
    color: #d0d0d8;
}
QLabel { color: #d0d0d8; }
QLabel#title { font-size: 20px; font-weight: 600; }
QLabel#phase { color: #6cf; font-size: 11px; letter-spacing: 1px; }
QLabel#hint  { color: #888; font-size: 11px; }
"""


class BeamPilotWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("BeamPilot")
        self.setMinimumSize(1400, 800)

        central = QWidget()
        layout = QHBoxLayout(central)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        layout.addWidget(self._build_sidebar())

        self.webview = QWebEngineView()
        index_path = ASSETS_DIR / "index.html"
        self.webview.load(QUrl.fromLocalFile(str(index_path)))
        layout.addWidget(self.webview, stretch=1)

        self.setCentralWidget(central)

    def _build_sidebar(self) -> QWidget:
        sidebar = QWidget()
        sidebar.setObjectName("sidebar")
        sidebar.setFixedWidth(SIDEBAR_WIDTH)
        sidebar.setStyleSheet(SIDEBAR_STYLE)

        v = QVBoxLayout(sidebar)
        v.setContentsMargins(20, 20, 20, 20)
        v.setSpacing(10)

        title = QLabel("BeamPilot")
        title.setObjectName("title")
        v.addWidget(title)

        phase = QLabel("PHASE 0 — FOUNDATIONS")
        phase.setObjectName("phase")
        v.addWidget(phase)

        v.addSpacing(20)

        hint = QLabel(
            "Heartbeat over WebSocket only.\n"
            "Sensors, route, autonomy land in\n"
            "Phase 1 and beyond."
        )
        hint.setObjectName("hint")
        hint.setWordWrap(True)
        v.addWidget(hint)

        v.addStretch()
        return sidebar
