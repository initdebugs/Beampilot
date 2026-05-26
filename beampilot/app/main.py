"""BeamPilot companion application entry point.

Phase 1 orchestration:
- PyQt6 GUI on the main thread.
- WebSocket server on its own asyncio loop in a daemon thread.
- SensorLoop spawned per-connection.
- BeamPilotConnection + Lidar managed on a Qt worker thread (so the GUI
  stays responsive while bng.open() runs).
"""

from __future__ import annotations

import asyncio
import logging
import signal
import sys
import threading

from PyQt6.QtCore import QObject, QThread, pyqtSignal
from PyQt6.QtWidgets import QApplication

from beampilot.app.window import BeamPilotWindow
from beampilot.core.connection import BeamPilotConnection
from beampilot.core.sensor_loop import SensorLoop
from beampilot.core.state import BeamPilotState
from beampilot.core.websocket_srv import WebSocketServer

logger = logging.getLogger(__name__)


# ---------- Connection worker ----------

class ConnectionWorker(QObject):
    """Performs the blocking BeamNGpy connect / attach steps off the Qt main thread."""

    finished = pyqtSignal(object, object, object, dict)  # (conn, vehicle, lidar, roads) or (None, None, None, None) on failure
    failed = pyqtSignal(str)

    def run(self) -> None:
        try:
            conn = BeamPilotConnection()
            conn.connect()
            vehicle = conn.get_player_vehicle()
            lidar = conn.attach_lidar(vehicle)
            roads = conn.get_roads()
            self.finished.emit(conn, vehicle, lidar, roads)
        except Exception as e:
            logger.exception("ConnectionWorker failed")
            self.failed.emit(str(e))


# ---------- Orchestrator ----------

class Orchestrator(QObject):
    """Owns the connection / loop / state lifecycle. Long-lived; one instance per app."""

    def __init__(self, state: BeamPilotState, window: BeamPilotWindow) -> None:
        super().__init__()
        self.state = state
        self.window = window
        self.connection: BeamPilotConnection | None = None
        self.sensor_loop: SensorLoop | None = None
        self._worker_thread: QThread | None = None
        self._worker: ConnectionWorker | None = None
        self._cancelled: bool = False

        window.connectRequested.connect(self.handle_connect)
        window.disconnectRequested.connect(self.handle_disconnect)

    def handle_connect(self) -> None:
        logger.debug("handle_connect called")
        # If a previous connection is stale (sensor_loop crashed and exited but
        # we still hold the connection ref), tear it down before reconnecting.
        if self.connection is not None and (
            self.sensor_loop is None or not self.sensor_loop.is_alive()
        ):
            try:
                self.connection.close()
            except Exception:
                logger.exception("Failed to close stale connection during reconnect")
            self.connection = None
            self.sensor_loop = None

        if self.connection is not None:
            return
        self.state.update(system_status="CONNECTING", last_error="")
        self._cancelled = False

        # Wait for any prior worker thread to fully exit before reusing the slot.
        if self._worker_thread is not None:
            self._worker_thread.wait(2000)

        self._worker_thread = QThread()
        self._worker = ConnectionWorker()
        self._worker.moveToThread(self._worker_thread)
        self._worker_thread.started.connect(self._worker.run)
        self._worker.finished.connect(self._on_connection_ready)
        self._worker.failed.connect(self._on_connection_failed)
        self._worker.finished.connect(self._worker_thread.quit)
        self._worker.failed.connect(self._worker_thread.quit)
        self._worker_thread.start()

    def _on_connection_ready(self, conn, vehicle, lidar, roads) -> None:
        logger.debug("_on_connection_ready called with %d roads", len(roads))
        # If the user cancelled while the worker was still running, drop the
        # newly-opened connection instead of starting the sensor loop.
        if self._cancelled:
            try:
                conn.close()
            except Exception:
                logger.exception("Failed to close cancelled connection")
            return
        self.connection = conn
        self.sensor_loop = SensorLoop(vehicle, lidar, self.state, bng_conn=conn)
        self.sensor_loop.update_road_network(roads)
        self.sensor_loop.start()

    def _on_connection_failed(self, error_msg: str) -> None:
        if self._cancelled:
            return  # User already navigated away; don't overwrite their state.
        self.state.update(system_status="ERROR", last_error=error_msg)

    def handle_disconnect(self) -> None:
        self._cancelled = True
        if self.sensor_loop is not None:
            self.sensor_loop.stop()
            self.sensor_loop = None
        if self.connection is not None:
            self.connection.close()
            self.connection = None
        self.state.update(system_status="IDLE", last_error="")

    def shutdown(self) -> None:
        if self.sensor_loop is not None:
            self.sensor_loop.stop()
        if self.connection is not None:
            self.connection.close()

    def handle_ws_control(self, msg: dict) -> None:
        """Inbound WS control message — forward to the same lifecycle."""
        t = msg.get("type")
        if t == "connect":
            self.handle_connect()
        elif t == "disconnect":
            self.handle_disconnect()


# ---------- App entry ----------

def _run_websocket_server(server: WebSocketServer) -> None:
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    try:
        loop.run_until_complete(server.serve())
    except Exception:
        logger.exception("WebSocket server crashed")
    finally:
        loop.close()


def main() -> int:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    state = BeamPilotState()
    state.load_settings()

    qt_app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: qt_app.quit())

    window = BeamPilotWindow(state)
    orchestrator = Orchestrator(state, window)

    server = WebSocketServer(state, on_control=orchestrator.handle_ws_control)
    ws_thread = threading.Thread(
        target=_run_websocket_server, args=(server,), name="websocket", daemon=True,
    )
    ws_thread.start()

    window.show()

    try:
        exit_code = qt_app.exec()
    finally:
        state.save_settings()
        orchestrator.shutdown()
        server.stop()
        ws_thread.join(timeout=2.0)

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
