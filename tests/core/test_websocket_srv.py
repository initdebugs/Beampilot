import asyncio
import json
import threading
import time

import pytest
import websockets

from beampilot.core.state import BeamPilotState
from beampilot.core.websocket_srv import WebSocketServer


@pytest.fixture
def srv_thread():
    """Start a WebSocketServer in a background thread and tear it down."""
    state = BeamPilotState()
    received_controls: list[dict] = []
    server = WebSocketServer(
        state,
        host="localhost",
        port=8767,  # avoid clashing with the real Phase 0/1 app on 8765
        interval_s=0.05,
        on_control=lambda msg: received_controls.append(msg),
    )

    def run():
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        loop.run_until_complete(server.serve())
        loop.close()

    th = threading.Thread(target=run, daemon=True)
    th.start()
    # Wait briefly for the server to bind.
    time.sleep(0.3)
    yield server, state, received_controls
    server.stop()
    th.join(timeout=2.0)


@pytest.mark.asyncio
async def test_broadcast_emits_state_at_high_rate(srv_thread):
    srv, state, _ = srv_thread
    async with websockets.connect("ws://localhost:8767") as ws:
        msgs = []
        deadline = time.time() + 0.5
        while time.time() < deadline:
            raw = await asyncio.wait_for(ws.recv(), timeout=0.5)
            msgs.append(json.loads(raw))
    # Expect more than 1 Hz worth of messages — 0.5s window @ ~20 Hz interval ≈ 5+ msgs.
    assert len(msgs) >= 5, f"got {len(msgs)} messages"
    assert all(m["type"] == "state" for m in msgs)


@pytest.mark.asyncio
async def test_broadcast_omits_lidar_fields_when_not_streaming(srv_thread):
    srv, state, _ = srv_thread
    state.update(system_status="IDLE", lidar_cloud_b64="should-not-appear", lidar_count=999)
    async with websockets.connect("ws://localhost:8767") as ws:
        raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
        msg = json.loads(raw)
    assert "lidar_cloud_b64" not in msg
    assert "lidar_count" not in msg
    assert "lidar_ts" not in msg


@pytest.mark.asyncio
async def test_broadcast_includes_lidar_fields_when_streaming(srv_thread):
    srv, state, _ = srv_thread
    state.update(
        system_status="STREAMING",
        lidar_cloud_b64="abc",
        lidar_count=42,
        lidar_ts=1.5,
    )
    async with websockets.connect("ws://localhost:8767") as ws:
        # First message after our update should contain the lidar fields.
        for _ in range(3):
            raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
            msg = json.loads(raw)
            if msg.get("lidar_count") == 42:
                break
        else:
            pytest.fail("never saw lidar_count=42 in any of the first 3 messages")
    assert msg["lidar_cloud_b64"] == "abc"
    assert msg["lidar_count"] == 42
    assert msg["lidar_ts"] == 1.5


@pytest.mark.asyncio
async def test_inbound_control_message_routed_to_callback(srv_thread):
    srv, _, received = srv_thread
    async with websockets.connect("ws://localhost:8767") as ws:
        await ws.send(json.dumps({"type": "connect"}))
        await ws.send(json.dumps({"type": "disconnect"}))
        # Give the server a moment to process.
        await asyncio.sleep(0.2)
    types = [m["type"] for m in received]
    assert "connect" in types
    assert "disconnect" in types
