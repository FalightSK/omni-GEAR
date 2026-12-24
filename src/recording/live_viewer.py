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
import uuid
from collections import deque
from collections.abc import Mapping
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, unquote, urlparse

from PIL import Image

from recording.progress import recent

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
  #stream, #review {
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
  .ev { overflow-wrap: anywhere; }
  #activity { color: #79e5c2; overflow-wrap: anywhere; min-height: 2.6em; }
  #run { color: #a7b6c9; }
  #timeline { display:flex; align-items:center; gap:10px; }
  #timeline input { flex:1; min-width:0; }
  button { cursor:pointer; }
  @media(max-width:850px) {
    main { grid-template-columns:1fr; height:auto; }
    .stage { height:55vh; flex:none; }
    #events { flex:none; height:32vh; }
  }
  select, button {
    background: #0d1117; color: #e6edf3; border: 1px solid #30363d;
    border-radius: 4px; padding: 4px 8px;
  }
</style>
</head>
<body>
<header>
  <strong>omni-GEAR / Physical AI Harness</strong>
  <label>Primary Camera: <select id="cam"></select></label>
  <span id="run"></span><span id="status">connecting...</span>
</header>
<main>
  <section class="panel">
    <div class="stage">
      <img id="stream" alt="live camera stream" />
      <img id="review" alt="cached camera frame" hidden />
      <div id="timeline">
        <button id="replay" disabled>Replay</button><button id="resume">Live</button>
        <input aria-label="Review recent frames" id="seek"
          type="range" min="0" max="0" value="0" disabled />
        <span id="playback">Waiting for frames</span>
      </div>
      <div id="thumbs"></div>
    </div>
    <div class="hud">
      <div class="stat">Step: <strong id="hud-step">0</strong></div>
      <div class="stat">Video FPS: <strong id="hud-fps">0.0</strong></div>
      <div class="stat">Actions: <strong id="hud-acts">0</strong></div>
      <div class="stat">Sim time (ms): <strong id="hud-sim">-</strong></div>
    </div>
  </section>
  <section class="panel">
    <h3 style="margin:0 0 8px 0;font-size:14px;">Decision Timeline</h3>
    <p id="activity">Loading scene...</p>
    <div class="hud" style="grid-template-columns:1fr 1fr;margin:0 0 12px">
      <div class="stat">Turn <strong id="turn">0</strong></div>
      <div class="stat">Tokens <strong id="tokens">0</strong></div>
    </div>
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

const byId = id => document.getElementById(id);
const seek = byId('seek'), review = byId('review');
const canvas = document.createElement('canvas');
let buffer = [], runId = '', cursor = 0, lastEvent = 0, waiting = 0, ended = false;
let lastFrame = '', timer = null;
function pause() {
  clearInterval(timer);
  timer = null;
  byId('replay').textContent = 'Replay';
}
function showFrame(index) {
  review.src = buffer[index];
  review.hidden = false;
  streamImg.hidden = true;
  byId('playback').textContent = 'Review';
}
byId('replay').onclick = () => {
  if (timer) { pause(); return; }
  if (!buffer.length) return;
  if (review.hidden || seek.value === seek.max) seek.value = 0;
  showFrame(Number(seek.value));
  byId('replay').textContent = 'Pause';
  timer = setInterval(() => {
    if (seek.value === seek.max) { pause(); return; }
    seek.value = Number(seek.value)+1;
    showFrame(Number(seek.value));
  }, 100);
};
function resume() {
  pause();
  review.hidden = true;
  streamImg.hidden = false;
  seek.value = seek.max;
  byId('playback').textContent = 'Live';
}
byId('resume').onclick = resume;
seek.oninput = () => {
  if (!buffer.length) return;
  pause();
  showFrame(Number(seek.value));
};
setInterval(() => {
  if (waiting) byId('activity').textContent =
    'Waiting for model - ' + ((Date.now()-waiting)/1000).toFixed(1) + ' s';
  if (!streamImg.naturalWidth || !streamImg.naturalHeight || ended) return;
  const ratio = Math.min(1, 640/streamImg.naturalWidth, 640/streamImg.naturalHeight);
  canvas.width = streamImg.naturalWidth * ratio;
  canvas.height = streamImg.naturalHeight * ratio;
  canvas.getContext('2d').drawImage(streamImg,0,0,canvas.width,canvas.height);
  const frame = canvas.toDataURL('image/jpeg',0.84);
  if (frame === lastFrame) return;
  lastFrame = frame;
  buffer.push(frame);
  if (buffer.length > 180) {
    buffer.shift();
    if (!review.hidden) seek.value = Math.max(0, Number(seek.value)-1);
  }
  seek.disabled = byId('replay').disabled = false;
  seek.max = buffer.length-1;
  if (review.hidden) resume();
}, 100);
function addRow(title, text) {
  const pinned = eventsEl.scrollHeight-eventsEl.scrollTop-eventsEl.clientHeight < 32;
  const row = document.createElement('div');
  row.className = 'ev';
  const label = document.createElement('span');
  label.className = 'ev-type';
  label.textContent = title + ' ';
  row.append(label, document.createTextNode(text));
  eventsEl.appendChild(row);
  if (eventsEl.children.length > 150) eventsEl.firstChild.remove();
  if (pinned) eventsEl.scrollTop = eventsEl.scrollHeight;
}
function selectCam(name) {
  if (!name || ended) return;
  if (name !== activeCam) {
    buffer = []; lastFrame = ''; seek.disabled = byId('replay').disabled = true; seek.max = 0; resume();
  }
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
  if (ended) return;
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
    const r = await fetch('/health?after=' + cursor + '&run=' + runId, {cache:'no-store'});
    const h = await r.json();
    if (runId && runId !== h.run_id) { location.reload(); return; }
    runId = h.run_id;
    byId('run').textContent = h.run_name;
    for (const event of h.progress || []) {
      if (event.seq <= cursor) continue;
      cursor = event.seq;
      byId('turn').textContent = event.turn;
      byId('tokens').textContent = event.tokens.toLocaleString();
      waiting = event.type === 'request_budget' && !ended ? Date.now() : 0;
      if (!ended) byId('activity').textContent = event.detail;
      addRow(event.elapsed.toFixed(1) + ' s / ' + event.type, event.detail);
    }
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
  } catch (_) {
    if (waiting) byId('activity').textContent = 'Connection interrupted';
    waiting = 0;
  } finally {
    setTimeout(refreshHealth, ended ? 1000 : 300);
  }
}
refreshHealth();
setInterval(refreshThumbs, 500);

const es = new EventSource('/events');
es.onopen = () => {
  statusEl.textContent = 'Live';
  if (activeCam && !ended) selectCam(activeCam);
};
es.onerror = () => { statusEl.textContent = ended ? 'Finished' : 'Reconnecting...'; };
es.onmessage = (msg) => {
  const ev = JSON.parse(msg.data);
  if (ev.seq <= lastEvent) return;
  lastEvent = ev.seq;
  const p = ev.payload || {};
  if (p.step !== undefined) byId('hud-step').textContent = p.step;
  if (p.budgets && p.budgets.model_actions) {
    const m = p.budgets.model_actions;
    byId('hud-acts').textContent = m.used + '/' + m.limit;
  }
  if (p.sim_ms !== undefined) byId('hud-sim').textContent = p.sim_ms;
  if (ev.type === 'result') {
    ended = true; waiting = 0; es.close();
    byId('resume').disabled = camSel.disabled = true;
    statusEl.textContent = 'Finished';
    byId('activity').textContent = (p.success ? 'Success' : 'Incomplete') + ' / ' + p.stop_reason;
    if (buffer.length && review.hidden) seek.oninput();
  }
  let summary = JSON.stringify(p).slice(0,220);
  if (ev.type === 'act_accepted' && p.action) {
    summary = Object.entries(p.action).map(([arm, cmd]) => {
      const fields = [];
      if (cmd.delta_pos) fields.push('XYZ ' + cmd.delta_pos.map(x => (x*1000).toFixed(1)).join(', ') + ' mm');
      if (cmd.delta_quat) fields.push('rotation ' + cmd.delta_quat.map(x => x.toFixed(2)).join(', '));
      if (cmd.gripper !== undefined) fields.push('grip ' + cmd.gripper);
      return arm + ' ' + (fields.join(' / ') || 'hold');
    }).join(' | ');
  } else if (ev.type === 'result') {
    summary = byId('activity').textContent;
  } else if (p.step !== undefined) {
    summary = 'Step ' + p.step + ' / ' + (p.reason || p.outcome || ev.type);
  }
  addRow('#' + ev.seq + ' ' + ev.type, summary);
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

    def __init__(self, host: str = "127.0.0.1", port: int = 8780, max_events: int = 200,
                 *, run_dir: Path | None = None):
        self.run_id = uuid.uuid4().hex
        self.run_name = run_dir.name if run_dir else "Live session"
        self.progress = run_dir / "progress.jsonl" if run_dir else None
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
                            "run_id": viewer.run_id,
                            "run_name": viewer.run_name,
                            "cameras": list(viewer._camera_order),
                            "events": len(viewer._events),
                            "step": viewer._step,
                            "frame_seq": viewer._frame_seq,
                            "fps": viewer._fps_locked(),
                        }
                    query = parse_qs(parsed.query)
                    try:
                        after = int(query.get("after", ["0"])[0])
                    except ValueError:
                        after = 0
                    if query.get("run", [viewer.run_id])[0] != viewer.run_id:
                        after = 0
                    payload["progress"] = recent(viewer.progress, after)
                    body = json.dumps(payload).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Cache-Control", "no-store")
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
