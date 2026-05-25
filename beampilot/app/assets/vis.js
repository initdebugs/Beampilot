// BeamPilot visualiser — Phase 0
// Connects to the Python backend over WebSocket and renders the heartbeat in
// the HUD. Phase 1 replaces the scene placeholder with a Three.js LiDAR view.

(() => {
    const WS_URL = 'ws://localhost:8765';
    const RECONNECT_DELAY_MS = 2000;
    const LOG_MAX = 40;

    const statusEl = document.getElementById('status');
    const tickEl   = document.getElementById('tick');
    const uptimeEl = document.getElementById('uptime');
    const logEl    = document.getElementById('log');

    let ws = null;
    let reconnectTimer = null;
    let lastMessageAt = null;

    function log(msg) {
        const ts = new Date().toISOString().substring(11, 19);
        const div = document.createElement('div');
        div.textContent = `${ts}  ${msg}`;
        logEl.prepend(div);
        while (logEl.childElementCount > LOG_MAX) {
            logEl.removeChild(logEl.lastChild);
        }
    }

    function setStatus(connected) {
        statusEl.textContent = connected ? 'connected' : 'disconnected';
        statusEl.className = `val ${connected ? 'connected' : 'disconnected'}`;
    }

    function formatUptime(startedAt) {
        const seconds = Math.max(0, Math.floor(Date.now() / 1000 - startedAt));
        const m = Math.floor(seconds / 60);
        const s = seconds % 60;
        return `${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
    }

    function connect() {
        log(`connecting → ${WS_URL}`);
        ws = new WebSocket(WS_URL);

        ws.onopen = () => {
            setStatus(true);
            log('open');
        };

        ws.onmessage = (event) => {
            lastMessageAt = Date.now();
            try {
                const msg = JSON.parse(event.data);
                if (msg.type === 'state') {
                    tickEl.textContent = msg.tick ?? '—';
                    if (msg.started_at) {
                        uptimeEl.textContent = formatUptime(msg.started_at);
                    }
                }
            } catch (e) {
                log(`parse error: ${e.message}`);
            }
        };

        ws.onerror = () => {
            log('error');
        };

        ws.onclose = () => {
            setStatus(false);
            log(`closed, retry in ${RECONNECT_DELAY_MS}ms`);
            clearTimeout(reconnectTimer);
            reconnectTimer = setTimeout(connect, RECONNECT_DELAY_MS);
        };
    }

    connect();
})();
