"""WebSocket bridge between the Python backend and the Three.js GUI.

Phase 0: 1 Hz heartbeat broadcasting BeamPilotState snapshots. Later phases
push state at 20 Hz including ego pose, sensor frames, route geometry, etc.
"""

from __future__ import annotations

import asyncio
import json
import logging
from typing import Optional

import websockets

from beampilot.core.state import BeamPilotState

logger = logging.getLogger(__name__)

DEFAULT_HOST = "localhost"
DEFAULT_PORT = 8765
HEARTBEAT_INTERVAL_S = 1.0


class WebSocketServer:
    def __init__(
        self,
        state: BeamPilotState,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        interval_s: float = HEARTBEAT_INTERVAL_S,
    ) -> None:
        self.state = state
        self.host = host
        self.port = port
        self.interval_s = interval_s
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._stop: Optional[asyncio.Event] = None

    async def _handler(self, ws, path: Optional[str] = None) -> None:
        client = ws.remote_address
        logger.info("GUI connected from %s", client)
        sender = asyncio.create_task(self._send_loop(ws))
        receiver = asyncio.create_task(self._recv_loop(ws))
        try:
            done, pending = await asyncio.wait(
                {sender, receiver}, return_when=asyncio.FIRST_COMPLETED
            )
            for t in pending:
                t.cancel()
        except asyncio.CancelledError:
            sender.cancel()
            receiver.cancel()
            raise
        finally:
            logger.info("GUI disconnected: %s", client)

    async def _send_loop(self, ws) -> None:
        try:
            while True:
                self.state.update(tick=self.state.snapshot()["tick"] + 1)
                payload = {"type": "state", **self.state.snapshot()}
                await ws.send(json.dumps(payload))
                await asyncio.sleep(self.interval_s)
        except websockets.ConnectionClosed:
            return

    async def _recv_loop(self, ws) -> None:
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    logger.warning("Bad JSON from GUI: %r", raw)
                    continue
                # Phase 0: log only. Phase 7 will route engage/disengage etc.
                logger.info("Control message: %s", msg)
        except websockets.ConnectionClosed:
            return

    async def serve(self) -> None:
        self._loop = asyncio.get_running_loop()
        self._stop = asyncio.Event()
        async with websockets.serve(self._handler, self.host, self.port):
            logger.info("WebSocket server listening on ws://%s:%d", self.host, self.port)
            await self._stop.wait()
        logger.info("WebSocket server stopped.")

    def stop(self) -> None:
        """Thread-safe stop signal. Safe to call from the Qt thread."""
        if self._loop is None or self._stop is None:
            return
        self._loop.call_soon_threadsafe(self._stop.set)
