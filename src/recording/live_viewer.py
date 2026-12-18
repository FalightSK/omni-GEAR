"""Minimal real-time episode viewer (--live): MJPEG video + SSE events + HTML.

Subscribes to Session's EventEmitter and real-time frame callbacks so live
physics substeps stream as smooth MJPEG video without blocking control loops
(decision D-012). Zero external web-framework deps.
"""

from __future__ import annotations

import io
import json
import threading
import time
from collections import deque
from collections.abc import Mapping
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import parse_qs, unquote, urlparse

from PIL import Image

_HTML_PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8" />
<title>PAI Live Viewer</title>
<style>
  body { font-family: system-ui, sans-serif; margin: 0; background: #0f1117; color: #e6edf3; }
  header {
    display: flex; gap: 16px; align-items: center; padding: 10px 16px;
    background: #161b22; border-bottom: 1px solid #30363d; flex-wrap: wrap;
  }
  main {
    display: grid; grid-template-columns: minmax(340px, 1fr) 400px; gap: 12px;
    padding: 12px; height: calc(100vh - 54px); box-sizing: border-box;
  }
  .panel {
    background: #161b22; border: 1px solid #30363d; border-radius: 8px;
    padding: 12px; display: flex; flex-direction: column; overflow: hidden;
  }
  .stage { flex: 1; display: flex; flex-direction: column; gap: 8px; min-height: 0; }
  #stream {
    width: 100%; flex: 1; min-height: 240px; object-fit: contain;
    background: #000; border-radius: 4px;
  }
  #thumbs {
    display: grid; grid-template-columns: repeat(auto-fit, minmax(120px, 1fr));
    gap: 8px; max-height: 160px;
  }
  .thumb {
    background: #0d1117; border: 1px solid #30363d; border-radius: 4px;
    padding: 4px; cursor: pointer; display: flex; flex-direction: column; gap: 4px;
  }
  .thumb.active { border-color: #58a6ff; }
  .thumb img { width: 100%; height: 112px; object-fit: contain; background: #000; border-radius: 2px; }
  .thumb span { font-size: 11px; color: #8b949e; text-align: center; }
  .hud { display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; margin-top: 8px; font-size: 13px; }
  .stat { background: #0d1117; padding: 8px; border-radius: 4px; border: 1px solid #21262d; }
  #events {
    flex: 1; overflow-y: auto; font-family: ui-monospace, monospace;
    font-size: 12px; line-height: 1.4;
  }
  .ev { padding: 6px 8px; border-bottom: 1px solid #21262d; }
  .ev-type { font-weight: 600; color: #58a6ff; }
  select {
    background: #0d1117; color: #e6edf3; border: 1px solid #30363d;
    border-radius: 4px; padding: 4px 8px;
  }
</style>
</head>
<body>
<header>
  <strong>Physical AI Harness — Live Video</strong>
  <label>Primary Camera: <select id="cam"></select></label>
  <span id="status">connecting...</span>
</header>
<main>
  <section class="panel">
    <div class="stage">
      <img id="stream" alt="live camera stream" />
      <div id="thumbs"></div>
    </div>
    <div class="hud">
      <div class="stat">Step: <strong id="hud-step">0</strong></div>
      <div class="stat">Video FPS: <strong id="hud-fps">0.0</strong></div>
      <div class="stat">Actions: <strong id="hud-acts">0</strong></div>
      <div class="stat">Last sim_ms: <strong id="hud-sim">-</strong></div>
    </div>
  </section>
  <section class="panel">
    <h3 style="margin:0 0 8px 0;font-size:14px;">Decision Timeline</h3>
    <div id="events"></div>
  </section>
</main>
<script>
const camSel = document.getElementById('cam');
const streamImg = document.getElementById('stream');
const thumbsEl = document.getElementById('thumbs');
const eventsEl = document.getElementById('events');
const statusEl = document.getElementById('status');
let knownCams = [];
let activeCam = '';

function selectCam(name) {
  if (!name) return;
  activeCam = name;
  if (camSel.value !== name) camSel.value = name;
  fetch('/select?cam=' + encodeURIComponent(name)).catch(() => {});
  streamImg.src = '/video/' + encodeURIComponent(name) + '?t=' + Date.now();
  for (const el of thumbsEl.children) {
    el.classList.toggle('active', el.dataset.cam === name);
  }
}
camSel.addEventListener('change', () => selectCam(camSel.value));

function refreshThumbs() {
  const ts = Date.now();
  for (const card of thumbsEl.children) {
    const img = card.querySelector('img');
    const cam = card.dataset.cam;
    if (img && cam && img.complete) {
      img.src = '/snapshot/' + encodeURIComponent(cam) + '?t=' + ts;
    }
  }
}

async function refreshHealth() {
  try {
    const r = await fetch('/health');
    const h = await r.json();
    if (h.fps !== undefined) document.getElementById('hud-fps').textContent = h.fps.toFixed(1);
    if (h.step !== undefined) document.getElementById('hud-step').textContent = h.step;
    if (h.cameras && h.cameras.length && JSON.stringify(h.cameras) !== JSON.stringify(knownCams)) {
      knownCams = h.cameras.slice();
      const prev = activeCam || camSel.value;
      camSel.innerHTML = '';
      thumbsEl.innerHTML = '';
      const ts = Date.now();
      for (const c of knownCams) {
        const opt = document.createElement('option');
        opt.value = c; opt.textContent = c;
        camSel.appendChild(opt);
        if (!c.endsWith('_depth')) {
          const card = document.createElement('div');
          card.className = 'thumb';
          card.dataset.cam = c;
          const img = document.createElement('img');
          img.src = '/snapshot/' + encodeURIComponent(c) + '?t=' + ts;
          const lbl = document.createElement('span');
          lbl.textContent = c;
          card.appendChild(img);
          card.appendChild(lbl);
          card.addEventListener('click', () => selectCam(c));
          thumbsEl.appendChild(card);
        }
      }
      const next = knownCams.includes(prev) ? prev : knownCams[0];
      selectCam(next);
    }
  } catch (_) {}
}
refreshHealth();
setInterval(refreshHealth, 500);
setInterval(refreshThumbs, 500);

const es = new EventSource('/events');
es.onopen = () => { statusEl.textContent = 'live stream'; };
es.onerror = () => { statusEl.textContent = 'reconnecting...'; };
es.onmessage = (msg) => {
  const ev = JSON.parse(msg.data);
  const p = ev.payload || {};
  if (p.step !== undefined) document.getElementById('hud-step').textContent = p.step;
  if (p.budgets && p.budgets.model_actions) {
    const m = p.budgets.model_actions;
    document.getElementById('hud-acts').textContent = m.used + '/' + m.limit;
  }
  if (p.sim_ms !== undefined) document.getElementById('hud-sim').textContent = p.sim_ms;
  if (p.cameras && Object.keys(p.cameras).length) refreshHealth();
  const row = document.createElement('div');
  row.className = 'ev';
  row.innerHTML = '<span class="ev-type">#' + ev.seq + ' ' + ev.type + '</span> ' +
    JSON.stringify(p).slice(0, 220);
  eventsEl.appendChild(row);
  if (eventsEl.children.length > 150) eventsEl.removeChild(eventsEl.firstChild);
  eventsEl.scrollTop = eventsEl.scrollHeight;
};
</script>
</body>
</html>
"""


def _png_to_jpeg(png_bytes: bytes, quality: int = 92) -> bytes:
    img = Image.open(io.BytesIO(png_bytes)).convert("RGB")
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


def _rgb_to_jpeg(rgb: Any, quality: int = 92) -> bytes:
    img = Image.fromarray(rgb).convert("RGB")
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


class _ViewerHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class LiveViewerServer:
    """In-process localhost HTTP server for real-time MJPEG + SSE episode viewing."""

    def __init__(self, host: str = "127.0.0.1", port: int = 8780, max_events: int = 200):
        self.host = host
        self.requested_port = port
        self.max_events = max_events
        self._lock = threading.Lock()
        self._event_cond = threading.Condition(self._lock)
        self._frame_cond = threading.Condition(self._lock)
        self._events: list[dict[str, Any]] = []
        self._frames_jpg: dict[str, bytes] = {}
        self._camera_order: list[str] = []
        self._frame_seq = 0
        self._frame_times: deque[float] = deque(maxlen=60)
        self._primary_cam: str | None = None
        self._active_stream_id = 0
        self._step = 0
        self._stopped = False
        self._server: _ViewerHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self.port: int = port
        self.url: str = f"http://{host}:{port}"

    def on_event(self, event: dict[str, Any]) -> None:
        with self._event_cond:
            self._events.append(event)
            if len(self._events) > self.max_events:
                del self._events[: len(self._events) - self.max_events]
            self._event_cond.notify_all()

    def _push_jpegs(self, step: int, jpegs: dict[str, bytes]) -> None:
        now = time.monotonic()
        with self._frame_cond:
            self._step = step
            for name, jpg in jpegs.items():
                self._frames_jpg[name] = jpg
                if name not in self._camera_order:
                    self._camera_order.append(name)
            self._frame_seq += 1
            self._frame_times.append(now)
            self._frame_cond.notify_all()

    def on_frames(self, step: int, pngs: dict[str, bytes]) -> None:
        jpegs = {name: _png_to_jpeg(data) for name, data in pngs.items()}
        self._push_jpegs(step, jpegs)

    def on_rgb_frames(self, step: int, frames: Mapping[str, Any]) -> None:
        """Stream raw RGB uint8 frames directly to MJPEG clients (real-time path)."""
        jpegs = {name: _rgb_to_jpeg(arr) for name, arr in frames.items() if arr is not None}
        if jpegs:
            self._push_jpegs(step, jpegs)

    def _fps_locked(self) -> float:
        now = time.monotonic()
        recent = [t for t in self._frame_times if now - t <= 2.0]
        if len(recent) < 2:
            return 0.0
        dt = recent[-1] - recent[0]
        if dt <= 1e-6:
            return 0.0
        return round((len(recent) - 1) / dt, 1)

    def primary_camera(self) -> str | None:
        with self._lock:
            return self._primary_cam or (self._camera_order[0] if self._camera_order else None)

    def start(self) -> str:
        viewer = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"
            disable_nagle_algorithm = True

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def do_GET(self) -> None:
                parsed = urlparse(self.path)
                path = parsed.path
                once = "once=1" in (parsed.query or "")

                if path == "/":
                    body = _HTML_PAGE.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == "/health":
                    with viewer._lock:
                        payload = {
                            "ok": True,
                            "cameras": list(viewer._camera_order),
                            "events": len(viewer._events),
                            "step": viewer._step,
                            "frame_seq": viewer._frame_seq,
                            "fps": viewer._fps_locked(),
                        }
                    body = json.dumps(payload).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == "/events":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Connection", "close")
                    self.end_headers()
                    cursor = 0
                    try:
                        while True:
                            with viewer._event_cond:
                                pending = [e for e in viewer._events if int(e.get("seq", 0)) > cursor]
                                if not pending and not once and not viewer._stopped:
                                    viewer._event_cond.wait(timeout=1.0)
                                    pending = [e for e in viewer._events if int(e.get("seq", 0)) > cursor]
                                stopped = viewer._stopped
                            for ev in pending:
                                cursor = max(cursor, int(ev.get("seq", cursor)))
                                line = f"data: {json.dumps(ev, default=str)}\n\n".encode()
                                self.wfile.write(line)
                            self.wfile.flush()
                            if once or stopped:
                                break
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    return

                if path == "/select":
                    cam = unquote(parse_qs(parsed.query).get("cam", [""])[0]).strip()
                    if cam:
                        with viewer._frame_cond:
                            viewer._primary_cam = cam
                            viewer._frame_cond.notify_all()
                    self.send_response(204)
                    self.send_header("Content-Length", "0")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    return

                if path.startswith("/snapshot/"):
                    cam = unquote(path[len("/snapshot/") :])
                    with viewer._lock:
                        jpg = viewer._frames_jpg.get(cam)
                    if jpg is None:
                        self.send_error(404, "no frame yet")
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(jpg)
                    return

                if path.startswith("/video/"):
                    cam = unquote(path[len("/video/") :])
                    is_thumb = "thumb=1" in (parsed.query or "")
                    my_id = 0
                    if not is_thumb and not once:
                        with viewer._frame_cond:
                            viewer._primary_cam = cam
                            viewer._active_stream_id += 1
                            my_id = viewer._active_stream_id
                            viewer._frame_cond.notify_all()
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store, no-cache")
                    self.send_header("Connection", "close")
                    self.end_headers()
                    last_seq = -1
                    last_emit = 0.0
                    try:
                        while True:
                            with viewer._frame_cond:
                                jpg = viewer._frames_jpg.get(cam)
                                cur_seq = viewer._frame_seq
                                superseded = (
                                    not is_thumb
                                    and not once
                                    and (
                                        viewer._primary_cam != cam
                                        or viewer._active_stream_id != my_id
                                    )
                                )
                                if (
                                    (jpg is None or cur_seq == last_seq)
                                    and not once
                                    and not superseded
                                    and not viewer._stopped
                                ):
                                    viewer._frame_cond.wait(timeout=0.5)
                                    jpg = viewer._frames_jpg.get(cam)
                                    cur_seq = viewer._frame_seq
                                    superseded = (
                                        not is_thumb
                                        and not once
                                        and (
                                            viewer._primary_cam != cam
                                            or viewer._active_stream_id != my_id
                                        )
                                    )
                                stopped = viewer._stopped or superseded
                            if stopped and not once:
                                break
                            now = time.monotonic()
                            refresh = not once and now - last_emit >= 0.5
                            if jpg is not None and (cur_seq != last_seq or refresh):
                                last_seq = cur_seq
                                last_emit = now
                                part = (
                                    b"--frame\r\n"
                                    b"Content-Type: image/jpeg\r\n"
                                    + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                                    + jpg
                                    + b"\r\n"
                                )
                                self.wfile.write(part)
                                self.wfile.flush()
                                if once:
                                    break
                            elif once:
                                break
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    return

                self.send_error(404, "not found")

        self._server = _ViewerHTTPServer((self.host, self.requested_port), Handler)
        self.port = int(self._server.server_address[1])
        self.url = f"http://{self.host}:{self.port}"
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        return self.url

    def stop(self) -> None:
        with self._event_cond:
            self._stopped = True
            self._event_cond.notify_all()
            self._frame_cond.notify_all()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
