"""Host-portable HTTP sim bridge (Windows <-> WSL2 / remote simulator).

`SimBridgeServer` wraps any `EpisodeBackend` behind a localhost HTTP/JSON API
so the simulator can run in its own interpreter (e.g. WSL2 `libero`) while the
Session, MCP server, driver, and `--live` viewer run in the tool env (`pai`).
`RemoteBackend` implements `EpisodeBackend` over stdlib `urllib.request` (zero
extra client dependencies).
"""

from __future__ import annotations

import base64
import io
import json
import queue
import threading
import time
import urllib.error
import urllib.request
from collections.abc import Callable, Mapping
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import numpy as np
from PIL import Image

from environments.backend import (
    ArmFeedback,
    ArmProfile,
    ArmTarget,
    CameraSpec,
    ConfigError,
    ControlProfile,
    EpisodeBackend,
    ExecutionResult,
    GripperSpec,
    Observation,
    ObservationProfile,
)
from recording.frames import frames_to_png


def _serialize_control_profile(profile: ControlProfile) -> dict[str, Any]:
    return {
        "arms": [
            {
                "arm_id": a.arm_id,
                "max_delta_pos_m": list(a.max_delta_pos_m),
                "max_delta_rot_rad": a.max_delta_rot_rad,
                "gripper": {"mode": a.gripper.mode, "tolerance": a.gripper.tolerance},
                "orientation_lock": a.orientation_lock,
                "orientation_kp": a.orientation_kp,
                "orientation_anchor": a.orientation_anchor,
                "orientation_anchor_max_deg": a.orientation_anchor_max_deg,
            }
            for a in profile.arms
        ]
    }


def _deserialize_control_profile(data: Mapping[str, Any]) -> ControlProfile:
    arms = []
    for a in data.get("arms", []):
        g = a["gripper"]
        arms.append(
            ArmProfile(
                arm_id=str(a["arm_id"]),
                max_delta_pos_m=tuple(float(v) for v in a["max_delta_pos_m"]),  # type: ignore[arg-type]
                max_delta_rot_rad=float(a["max_delta_rot_rad"]),
                gripper=GripperSpec(mode=str(g["mode"]), tolerance=float(g["tolerance"])),
                orientation_lock=bool(a.get("orientation_lock", False)),
                orientation_kp=(
                    float(a["orientation_kp"]) if a.get("orientation_kp") is not None else None
                ),
                orientation_anchor=bool(a.get("orientation_anchor", False)),
                orientation_anchor_max_deg=float(a.get("orientation_anchor_max_deg", 5.0)),
            )
        )
    return ControlProfile(arms=tuple(arms))


def _serialize_obs_profile(profile: ObservationProfile) -> dict[str, Any]:
    return {
        "cameras": [{"name": c.name, "width": c.width, "height": c.height} for c in profile.cameras],
        "frame": profile.frame,
        "depth": profile.depth,
        "depth_image": profile.depth_image,
        "depth_image_cameras": list(profile.depth_image_cameras),
    }


def _deserialize_obs_profile(data: Mapping[str, Any]) -> ObservationProfile:
    cams = tuple(
        CameraSpec(name=str(c["name"]), width=int(c["width"]), height=int(c["height"]))
        for c in data.get("cameras", [])
    )
    return ObservationProfile(
        cameras=cams,
        frame=str(data.get("frame", "world")),
        depth=bool(data.get("depth", False)),
        depth_image=bool(data.get("depth_image", False)),
        depth_image_cameras=tuple(str(c) for c in data.get("depth_image_cameras", ())),
    )


class _BridgeHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class SimBridgeServer:
    """Exposes an `EpisodeBackend` + metadata over localhost HTTP."""

    def __init__(
        self,
        backend: EpisodeBackend,
        *,
        briefing: Mapping[str, Any] | None = None,
        budgets: Mapping[str, float] | None = None,
        host: str = "127.0.0.1",
        port: int = 8795,
        persistent: bool = False,
        owner: ThreadPoolExecutor | None = None,
    ):
        self.backend = backend
        self.briefing = dict(briefing) if briefing else None
        self.budgets = dict(budgets) if budgets else {}
        self.host = host
        self.requested_port = port
        self.persistent = persistent
        self.owner = owner
        self._lock = threading.Lock()
        self._live_lock = threading.Lock()
        self._live_queues: set[queue.Queue[bytes]] = set()
        self._live_stopped = False
        self._server: _BridgeHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self.port = port
        self.url = f"http://{host}:{port}"

    def _on_live_rgb(self, step: int, frames: Mapping[str, Any]) -> None:
        with self._live_lock:
            subs = list(self._live_queues)
        if not subs:
            return
        jpegs: dict[str, str] = {}
        for name, arr in frames.items():
            if arr is None:
                continue
            buf = io.BytesIO()
            Image.fromarray(arr).convert("RGB").save(buf, format="JPEG", quality=90)
            jpegs[name] = base64.b64encode(buf.getvalue()).decode("ascii")
        if not jpegs:
            return
        line = json.dumps({"step": int(step), "frames_jpg": jpegs}).encode("utf-8") + b"\n"
        for q in subs:
            try:
                q.put_nowait(line)
            except queue.Full:
                try:
                    q.get_nowait()
                except queue.Empty:
                    pass
                try:
                    q.put_nowait(line)
                except queue.Full:
                    pass

    def start(self) -> str:
        import secrets

        bridge = self
        prefix = "/" + secrets.token_urlsafe(32) if self.persistent else ""

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"
            disable_nagle_algorithm = True

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def _send_json(self, status: int, payload: Any) -> None:
                body = json.dumps(payload, default=str).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _read_json(self) -> dict[str, Any]:
                length = int(self.headers.get("Content-Length") or 0)
                if length <= 0:
                    return {}
                raw = self.rfile.read(length)
                return json.loads(raw.decode("utf-8"))

            def do_GET(self) -> None:
                if not self.path.startswith(prefix + "/"):
                    return self.send_error(404)
                self.path = self.path[len(prefix):]
                if self.path == "/live_frames":
                    q: queue.Queue[bytes] = queue.Queue(maxsize=4)
                    with bridge._live_lock:
                        bridge._live_queues.add(q)
                        if len(bridge._live_queues) == 1:
                            bridge.backend.set_live_frame_callback(bridge._on_live_rgb)
                    self.send_response(200)
                    self.send_header("Content-Type", "application/x-ndjson")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Connection", "close")
                    self.end_headers()
                    try:
                        self.wfile.write(b'{"ready":true}\n')
                        self.wfile.flush()
                        while not bridge._live_stopped:
                            try:
                                line = q.get(timeout=0.5)
                            except queue.Empty:
                                continue
                            self.wfile.write(line)
                            self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    finally:
                        with bridge._live_lock:
                            bridge._live_queues.discard(q)
                            if not bridge._live_queues:
                                bridge.backend.set_live_frame_callback(None)
                    return

                if bridge.owner:
                    return bridge.owner.submit(self._get).result()
                return self._get()

            def _get(self):
                try:
                    with bridge._lock:
                        if self.path == "/health":
                            self._send_json(200, {"ok": True})
                        elif self.path == "/handshake":
                            self._send_json(
                                200,
                                {
                                    "identity": dict(bridge.backend.identity),
                                    "control_profile": _serialize_control_profile(
                                        bridge.backend.control_profile
                                    ),
                                    "observation_profile": _serialize_obs_profile(
                                        bridge.backend.observation_profile
                                    ),
                                    "briefing": bridge.briefing,
                                    "budgets": bridge.budgets,
                                    "camera_parameters": bridge.backend.camera_parameters(),
                                    "reachability": bridge.backend.supports_reachability,
                                },
                            )
                        elif self.path == "/status":
                            self._send_json(200, dict(bridge.backend.status()))
                        elif self.path == "/ended":
                            self._send_json(200, {"ended": bool(bridge.backend.ended())})
                        elif self.path == "/result":
                            self._send_json(200, dict(bridge.backend.result()))
                        elif self.path == "/native_step_remaining":
                            rem = getattr(bridge.backend, "native_step_remaining", lambda: None)()
                            self._send_json(200, {"remaining": rem})
                        else:
                            self._send_json(404, {"error": f"unknown path {self.path}"})
                except Exception as exc:  # noqa: BLE001
                    self._send_json(500, {"error": str(exc)})

            def do_POST(self) -> None:
                if not self.path.startswith(prefix + "/"):
                    return self.send_error(404)
                self.path = self.path[len(prefix):]
                try:
                    body = self._read_json()
                    if bridge.owner:
                        return bridge.owner.submit(self._post, body).result()
                    return self._post(body)
                except Exception as exc:
                    self._send_json(500, {"error": str(exc)})

            def _post(self, body):
                try:
                    with bridge._lock:
                        if self.path == "/observe":
                            obs = bridge.backend.observe()
                            pngs = frames_to_png(obs.frames)
                            frames_b64 = {
                                k: base64.b64encode(v).decode("ascii") for k, v in pngs.items()
                            }
                            self._send_json(
                                200,
                                {
                                    "step": obs.step,
                                    "proprio": obs.proprio,
                                    "frames_b64": frames_b64,
                                },
                            )
                        elif self.path == "/execute":
                            targets = {
                                arm_id: ArmTarget(
                                    arm_id=arm_id,
                                    pos=tuple(float(v) for v in t["pos"]),  # type: ignore[arg-type]
                                    quat_wxyz=tuple(float(v) for v in t["quat_wxyz"]),  # type: ignore[arg-type]
                                    gripper=(
                                        float(t["gripper"])
                                        if t.get("gripper") is not None
                                        else None
                                    ),
                                )
                                for arm_id, t in (body.get("targets") or {}).items()
                            }
                            bounded = getattr(bridge.backend, "execute_bounded", None)
                            if bounded is not None and "remaining_steps" in body:
                                res = bounded(targets, int(body["remaining_steps"]),
                                              time.monotonic() + float(body["remaining_seconds"]))
                            else:
                                res = bridge.backend.execute(targets)
                            self._send_json(
                                200,
                                {
                                    "completed": res.completed,
                                    "native_steps": res.native_steps,
                                    "arms": {
                                        aid: {
                                            "arm_id": fb.arm_id,
                                            "completed": fb.completed,
                                            "ee_pos": list(fb.ee_pos),
                                            "ee_quat_wxyz": list(fb.ee_quat_wxyz),
                                            "gripper_ratio": fb.gripper_ratio,
                                        }
                                        for aid, fb in res.arms.items()
                                    },
                                },
                            )
                        elif self.path == "/after_policy_action":
                            self._send_json(
                                200, {"stop": bridge.backend.after_policy_action()}
                            )
                        elif self.path == "/check_reachability":
                            self._send_json(200, bridge.backend.check_reachability(
                                body["arm"], body["target_xyz"]))
                        elif self.path == "/depth_query":
                            try:
                                out = bridge.backend.depth_query(
                                    str(body["camera"]), dict(body["region"])
                                )
                                self._send_json(200, out)
                            except ConfigError as exc:
                                self._send_json(400, {"config_error": str(exc)})
                            except NotImplementedError as exc:
                                self._send_json(501, {"not_implemented": str(exc)})
                        elif self.path == "/close":
                            if not bridge.persistent:
                                bridge.backend.close()
                            self._send_json(200, {"ok": True})
                        else:
                            self._send_json(404, {"error": f"unknown path {self.path}"})
                except Exception as exc:  # noqa: BLE001
                    self._send_json(500, {"error": str(exc)})

        self._server = _BridgeHTTPServer((self.host, self.requested_port), Handler)
        self.port = int(self._server.server_address[1])
        self.url = f"http://{self.host}:{self.port}{prefix}"
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        return self.url

    def serve_forever(self) -> None:
        if self._server is None:
            self.start()
        assert self._thread is not None
        self._thread.join()

    def stop(self) -> None:
        bridge_cb = getattr(self.backend, "set_live_frame_callback", None)
        if bridge_cb is not None:
            bridge_cb(None)
        with self._live_lock:
            self._live_stopped = True
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None


class RemoteBackend(EpisodeBackend):
    """`EpisodeBackend` client proxy talking to a `SimBridgeServer` over HTTP."""

    def __init__(self, base_url: str, timeout: float = 120.0):
        self.base_url = base_url.rstrip("/")
        self.timeout = float(timeout)
        hs = self._get_json("/handshake")
        self.identity = hs["identity"]
        self.control_profile = _deserialize_control_profile(hs["control_profile"])
        self.observation_profile = _deserialize_obs_profile(hs["observation_profile"])
        self.briefing: dict[str, Any] | None = hs.get("briefing")
        self.budgets: dict[str, float] = {
            k: float(v) for k, v in (hs.get("budgets") or {}).items()
        }
        self._camera_params: dict[str, Any] | None = hs.get("camera_parameters")
        self.supports_reachability = bool(hs.get("reachability"))
        self._live_cb: Callable[[int, Mapping[str, Any]], None] | None = None
        self._live_stop = threading.Event()
        self._live_thread: threading.Thread | None = None

    def _stop_live_stream(self) -> None:
        self._live_stop.set()
        if self._live_thread is not None:
            self._live_thread.join(timeout=1.5)
            self._live_thread = None

    def set_live_frame_callback(
        self, cb: Callable[[int, Mapping[str, Any]], None] | None
    ) -> None:
        self._stop_live_stream()
        self._live_cb = cb
        if cb is None:
            return
        self._live_stop.clear()
        ready = threading.Event()
        url = f"{self.base_url}/live_frames"

        def _reader() -> None:
            try:
                with urllib.request.urlopen(url, timeout=5.0) as resp:
                    resp.fp.raw._sock.settimeout(0.5) if hasattr(resp, "fp") and hasattr(resp.fp, "raw") and hasattr(resp.fp.raw, "_sock") and resp.fp.raw._sock else None  # noqa: E501
                    while not self._live_stop.is_set():
                        try:
                            raw_line = resp.readline()
                        except TimeoutError:
                            continue
                        except OSError:
                            break
                        if not raw_line:
                            break
                        try:
                            msg = json.loads(raw_line.decode("utf-8"))
                        except ValueError:
                            continue
                        if msg.get("ready"):
                            ready.set()
                            continue
                        jpegs = msg.get("frames_jpg") or {}
                        if not jpegs:
                            continue
                        decoded: dict[str, np.ndarray] = {}
                        for name, b64 in jpegs.items():
                            arr = np.asarray(
                                Image.open(io.BytesIO(base64.b64decode(b64))).convert("RGB"),
                                dtype=np.uint8,
                            )
                            decoded[name] = arr
                        if decoded:
                            cb(int(msg.get("step", 0)), decoded)
            except Exception:  # noqa: BLE001
                ready.set()

        self._live_thread = threading.Thread(target=_reader, daemon=True)
        self._live_thread.start()
        ready.wait(timeout=1.0)

    def _request(self, method: str, path: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        data = json.dumps(body).encode("utf-8") if body is not None else None
        headers = {"Content-Type": "application/json"} if data is not None else {}
        req = urllib.request.Request(
            f"{self.base_url}{path}", data=data, headers=headers, method=method
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            raw = exc.read().decode("utf-8", errors="replace")
            try:
                err = json.loads(raw)
            except ValueError:
                err = {"error": raw}
            if exc.code == 400 and "config_error" in err:
                raise ConfigError(err["config_error"]) from exc
            if exc.code == 501 and "not_implemented" in err:
                raise NotImplementedError(err["not_implemented"]) from exc
            raise RuntimeError(f"remote bridge error ({exc.code} {path}): {err}") from exc

    def _get_json(self, path: str) -> dict[str, Any]:
        return self._request("GET", path)

    def _post_json(self, path: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        return self._request("POST", path, body or {})

    def observe(self) -> Observation:
        data = self._post_json("/observe")
        frames: dict[str, np.ndarray] = {}
        for name, b64 in (data.get("frames_b64") or {}).items():
            raw = base64.b64decode(b64)
            frames[name] = np.asarray(Image.open(io.BytesIO(raw)).convert("RGB"), dtype=np.uint8)
        return Observation(step=int(data["step"]), frames=frames, proprio=data["proprio"])

    def execute(self, targets: Mapping[str, ArmTarget]) -> ExecutionResult:
        return self.execute_bounded(targets, None, None)

    def execute_bounded(self, targets, remaining, deadline):
        payload = {
            "targets": {
                arm_id: {
                    "pos": list(t.pos),
                    "quat_wxyz": list(t.quat_wxyz),
                    "gripper": t.gripper,
                }
                for arm_id, t in targets.items()
            }
        }
        if remaining is not None:
            payload.update(remaining_steps=remaining, remaining_seconds=max(0., deadline-time.monotonic()))
        res = self._post_json("/execute", payload)
        arms = {
            aid: ArmFeedback(
                arm_id=str(fb["arm_id"]),
                completed=bool(fb["completed"]),
                ee_pos=tuple(float(v) for v in fb["ee_pos"]),  # type: ignore[arg-type]
                ee_quat_wxyz=tuple(float(v) for v in fb["ee_quat_wxyz"]),  # type: ignore[arg-type]
                gripper_ratio=(
                    float(fb["gripper_ratio"]) if fb.get("gripper_ratio") is not None else None
                ),
            )
            for aid, fb in (res.get("arms") or {}).items()
        }
        return ExecutionResult(
            completed=bool(res["completed"]),
            arms=arms,
            native_steps=int(res["native_steps"]),
        )

    def status(self) -> Mapping[str, Any]:
        return self._get_json("/status")

    def ended(self) -> bool:
        return bool(self._get_json("/ended").get("ended", False))

    def result(self) -> Mapping[str, Any]:
        return self._get_json("/result")

    def after_policy_action(self) -> str | None:
        return self._post_json("/after_policy_action").get("stop")

    def check_reachability(self, arm, target_xyz):
        return self._post_json("/check_reachability", {"arm": arm, "target_xyz": target_xyz})

    def depth_query(self, camera: str, region: dict[str, int]) -> dict[str, Any]:
        return self._post_json("/depth_query", {"camera": camera, "region": region})

    def camera_parameters(self) -> dict[str, Any] | None:
        return self._camera_params

    def native_step_remaining(self) -> int | None:
        rem = self._get_json("/native_step_remaining").get("remaining")
        return int(rem) if rem is not None else None

    def close(self) -> None:
        self._stop_live_stream()
        try:
            self._post_json("/close")
        except Exception:
            pass
