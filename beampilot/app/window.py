"""Main PyQt6 window: controls sidebar + Three.js webview."""

from __future__ import annotations

from pathlib import Path

from PyQt6.QtCore import QTimer, QUrl, pyqtSignal, Qt
from PyQt6.QtWebEngineWidgets import QWebEngineView
from PyQt6.QtWidgets import (
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QWidget,
    QSlider,
)

from beampilot.core.state import BeamPilotState

ASSETS_DIR = Path(__file__).parent / "assets"
SIDEBAR_WIDTH = 280

SIDEBAR_STYLE = """
QWidget#sidebar { background-color: #14141a; color: #d0d0d8; }
QLabel { color: #d0d0d8; }
QLabel#title  { font-size: 20px; font-weight: 600; }
QLabel#phase  { color: #6cf; font-size: 11px; letter-spacing: 1px; }
QLabel#statusLabel  { font-size: 11px; color: #666; letter-spacing: 1px; }
QLabel#status { font-size: 16px; font-weight: 600; }
QLabel.stat-key { color: #666; font-size: 11px; }
QLabel.stat-val { color: #ccd; font-size: 12px; font-family: "Consolas", "JetBrains Mono", monospace; }
QPushButton#primary {
    background-color: #2b6cb0; color: white; border: none;
    padding: 10px; font-size: 13px; font-weight: 600;
    border-radius: 4px;
}
QPushButton#primary:hover  { background-color: #3884d4; }
QPushButton#secondary {
    background-color: #2a2a32; color: #ccd; border: 1px solid #3a3a45;
    padding: 10px; font-size: 13px; font-weight: 500; border-radius: 4px;
}
QPushButton#secondary:hover { background-color: #353540; }
QLabel#errorMsg { color: #f66; font-size: 11px; }

QSlider::groove:horizontal {
    border: 1px solid #3a3a45;
    height: 4px;
    background: #2a2a32;
    margin: 2px 0;
    border-radius: 2px;
}
QSlider::handle:horizontal {
    background: #6cf;
    border: 1px solid #6cf;
    width: 14px;
    height: 14px;
    margin: -6px 0;
    border-radius: 7px;
}
"""

STATUS_COLOURS = {
    "IDLE":        "#888",
    "CONNECTING":  "#fc6",
    "STREAMING":   "#6cf",
    "ERROR":       "#f66",
}


class BeamPilotWindow(QMainWindow):
    connectRequested = pyqtSignal()
    disconnectRequested = pyqtSignal()

    def __init__(self, state: BeamPilotState) -> None:
        super().__init__()
        self.state = state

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

        # Poll state at 5 Hz for the sidebar (cheap snapshot copy).
        self._poll_timer = QTimer(self)
        self._poll_timer.timeout.connect(self._refresh_stats)
        self._poll_timer.start(200)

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

        phase = QLabel("PHASE 1 — LIDAR")
        phase.setObjectName("phase")
        v.addWidget(phase)

        v.addSpacing(16)

        self.action_button = QPushButton("CONNECT TO BEAMNG")
        self.action_button.setObjectName("primary")
        self.action_button.clicked.connect(self._on_button_clicked)
        v.addWidget(self.action_button)

        self.error_label = QLabel("")
        self.error_label.setObjectName("errorMsg")
        self.error_label.setWordWrap(True)
        v.addWidget(self.error_label)

        v.addSpacing(16)
        status_header = QLabel("STATUS")
        status_header.setObjectName("statusLabel")
        v.addWidget(status_header)

        self.status_label = QLabel("IDLE")
        self.status_label.setObjectName("status")
        self.status_label.setStyleSheet(f"color: {STATUS_COLOURS['IDLE']};")
        v.addWidget(self.status_label)

        v.addSpacing(16)
        v.addWidget(self._stat_row_header("LIVE"))
        self.points_val = self._add_stat_row(v, "points")
        self.lidar_val  = self._add_stat_row(v, "lidar")
        self.speed_val  = self._add_stat_row(v, "speed")

        v.addSpacing(24)
        v.addWidget(self._stat_row_header("SETTINGS"))
        self.lidar_opacity_slider = self._add_slider_row(v, "Lidar Opacity", int(self.state.lidar_opacity * 100))
        self.lidar_opacity_slider.valueChanged.connect(lambda v: self.state.update(lidar_opacity=v/100.0))
        
        self.road_opacity_slider = self._add_slider_row(v, "Road Opacity", int(self.state.road_opacity * 100))
        self.road_opacity_slider.valueChanged.connect(lambda v: self.state.update(road_opacity=v/100.0))

        v.addStretch()
        return sidebar

    def _stat_row_header(self, text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName("statusLabel")
        return label

    def _add_stat_row(self, layout: QVBoxLayout, key: str) -> QLabel:
        row = QWidget()
        row_layout = QHBoxLayout(row)
        row_layout.setContentsMargins(0, 0, 0, 0)
        key_label = QLabel(f"{key}:")
        key_label.setProperty("class", "stat-key")
        key_label.setStyleSheet("color:#666;font-size:11px;")
        val_label = QLabel("—")
        val_label.setStyleSheet('color:#ccd;font-size:12px;font-family:"Consolas","JetBrains Mono",monospace;')
        row_layout.addWidget(key_label)
        row_layout.addStretch()
        row_layout.addWidget(val_label)
        layout.addWidget(row)
        return val_label

    def _add_slider_row(self, layout: QVBoxLayout, label_text: str, initial_value: int) -> QSlider:
        container = QWidget()
        vbox = QVBoxLayout(container)
        vbox.setContentsMargins(0, 0, 0, 0)
        vbox.setSpacing(4)
        
        lbl = QLabel(label_text)
        lbl.setProperty("class", "stat-key")
        lbl.setStyleSheet("color:#666;font-size:11px;")
        vbox.addWidget(lbl)
        
        slider = QSlider(Qt.Orientation.Horizontal)
        slider.setRange(0, 100)
        slider.setValue(initial_value)
        vbox.addWidget(slider)
        
        layout.addWidget(container)
        return slider

    def _on_button_clicked(self) -> None:
        snap = self.state.snapshot()
        status = snap.get("system_status", "IDLE")
        __import__("logging").getLogger(__name__).debug(f"_on_button_clicked: status={status}")
        if status in ("IDLE", "ERROR", "DISCONNECTED"):
            self.connectRequested.emit()
        else:
            self.disconnectRequested.emit()

    def _refresh_stats(self) -> None:
        snap = self.state.snapshot()
        status = snap.get("system_status", "IDLE")

        # Status display
        self.status_label.setText(status)
        colour = STATUS_COLOURS.get(status, "#888")
        self.status_label.setStyleSheet(f"color: {colour};")

        # Button text
        if status == "STREAMING":
            self.action_button.setText("DISCONNECT")
            self.action_button.setObjectName("secondary")
        elif status == "CONNECTING":
            self.action_button.setText("CONNECTING…")
        elif status == "ERROR":
            self.action_button.setText("RETRY")
            self.action_button.setObjectName("primary")
        else:
            self.action_button.setText("CONNECT TO BEAMNG")
            self.action_button.setObjectName("primary")
        # Re-apply stylesheet so the new objectName takes effect.
        self.action_button.setStyleSheet(SIDEBAR_STYLE)

        # Error
        self.error_label.setText(snap.get("last_error", ""))

        # Live stats
        lidar_count = snap.get("lidar_count", 0)
        self.points_val.setText(f"{lidar_count:,}" if lidar_count else "—")

        ego_speed = snap.get("ego_speed_ms", 0.0)
        self.speed_val.setText(f"{ego_speed * 3.6:.0f} km/h" if ego_speed else "—")

        # lidar Hz computed from snapshot lidar_ts deltas; cheap-and-dirty in the GUI:
        ts = snap.get("lidar_ts", 0.0)
        if status == "STREAMING" and ts:
            now = __import__("time").time()
            staleness = now - ts
            if staleness < 1.0:
                self.lidar_val.setText("~10 Hz")
            else:
                self.lidar_val.setText(f"stale {staleness:.1f}s")
        else:
            self.lidar_val.setText("—")
