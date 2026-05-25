"""BeamPilot companion application entry point.

Phase 0 wiring:
- PyQt6 GUI on the main thread (Qt requires this)
- WebSocket server on its own asyncio loop in a daemon thread
- Heartbeat state updated by the WebSocket sender at 1 Hz

The Qt loop owns the process lifetime. When the user closes the window,
qt_app.exec() returns, the WebSocket server is signalled to stop, and the
daemon thread is reaped.
"""

from __future__ import annotations

import asyncio
import logging
import signal
import sys
import threading

from PyQt6.QtWidgets import QApplication

from beampilot.app.window import BeamPilotWindow
from beampilot.core.state import BeamPilotState
from beampilot.core.websocket_srv import WebSocketServer

logger = logging.getLogger(__name__)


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
    server = WebSocketServer(state)

    ws_thread = threading.Thread(
        target=_run_websocket_server,
        args=(server,),
        name="websocket",
        daemon=True,
    )
    ws_thread.start()

    qt_app = QApplication(sys.argv)

    # Let Ctrl+C in the launching terminal close the window cleanly.
    signal.signal(signal.SIGINT, lambda *_: qt_app.quit())

    window = BeamPilotWindow()
    window.show()

    try:
        exit_code = qt_app.exec()
    finally:
        server.stop()
        ws_thread.join(timeout=2.0)

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
