"""Artifact persistence: output directory contract (v1).

Output directory layout (stable, machine-readable — consumed by the watchdog,
monitor analyst, and viewers; see docs/testing.md):

    <out_dir>/
      result.json          # written once when the episode ends (atomic)
      decisions.jsonl      # one JSON event per line, appended
      handshake.json       # the capability handshake snapshot
      observations/        # step_XXXXXX_<camera>[.<sha256>].png
"""

from __future__ import annotations

import shutil
from pathlib import Path
from typing import Any

import numpy as np

from environments.backend import Observation
from recording.events import JsonlRecorder, sha256_hex, write_json_atomic

RESULT_SCHEMA_VERSION = "pai-result-v1"


class OutputDirExistsError(Exception):
    pass


class RecordingSink:
    """Persists episode artifacts; the Session calls it when present.

    The sink subscribes to the session's EventEmitter so every event lands in
    decisions.jsonl through the same code path that a live feed would use.
    """

    def __init__(self, out_dir: Path, video_camera: str | None = None):
        out_dir = Path(out_dir)
        if out_dir.exists():
            raise OutputDirExistsError(f"output directory already exists: {out_dir}")
        out_dir.mkdir(parents=True)
        self.out_dir = out_dir
        self.observations_dir = out_dir / "observations"
        self.observations_dir.mkdir()
        self.recorder = JsonlRecorder(out_dir / "decisions.jsonl")
        self.result_written = False
        self.video_camera = video_camera  # None = first camera seen
        self._video_frames: list[tuple[str, bytes]] = []

    # -- event path ---------------------------------------------------------
    def on_event(self, event: dict[str, Any]) -> None:
        self.recorder(event)

    # -- observation persistence ---------------------------------------------
    def save_observation(self, obs: Observation, pngs: dict[str, bytes]) -> dict[str, dict[str, Any]]:
        saved: dict[str, dict[str, Any]] = {}
        for name, data in pngs.items():
            # observe() can render the same native step again. Keep the first
            # path stable and give a changed render its own immutable name.
            digest = sha256_hex(data)
            stem = f"step_{obs.step:06d}_{name}"
            fpath = self.observations_dir / f"{stem}.png"
            if fpath.exists() and fpath.read_bytes() != data:
                fpath = self.observations_dir / f"{stem}.{digest}.png"
            fpath.write_bytes(data)
            saved[name] = {
                "file": f"observations/{fpath.name}",
                "sha256": digest,
                "size": len(data),
            }
        video_name = self.video_camera or (next(iter(pngs), None))
        if video_name is not None and video_name in pngs:
            self._video_frames.append((video_name, pngs[video_name]))
        return saved

    def _write_episode_mp4(self) -> None:
        """Assemble episode.mp4 from the per-act observation frames (Phase 1).

        Best-effort: if imageio/imageio-ffmpeg is unavailable, recording is
        skipped and the result is unaffected.
        """
        if not self._video_frames:
            return
        try:
            import io

            import imageio.v2 as imageio
            from PIL import Image

            arrays = [
                np.asarray(Image.open(io.BytesIO(data)), dtype=np.uint8)
                for _, data in self._video_frames
            ]
            imageio.mimsave(self.out_dir / "episode.mp4", arrays, fps=5)
        except Exception:
            return

    # -- result ----------------------------------------------------------------
    def write_result(self, payload: dict[str, Any]) -> None:
        payload.setdefault("schema_version", RESULT_SCHEMA_VERSION)
        self._write_episode_mp4()
        write_json_atomic(self.out_dir / "result.json", payload)
        self.result_written = True

    def write_handshake(self, payload: dict[str, Any]) -> None:
        write_json_atomic(self.out_dir / "handshake.json", payload)

    def close(self) -> None:
        self.recorder.close()

    # -- helpers -----------------------------------------------------------------
    def artifact_names(self) -> list[str]:
        # result.json is part of the v1 output contract the moment an episode
        # ends, so it is always listed.
        return ["result.json", "decisions.jsonl", "handshake.json", "observations/"]


def remove_dir_if_empty(path: Path) -> None:
    """Best-effort cleanup helper for aborted CLI runs."""
    try:
        if path.is_dir() and not any(path.iterdir()):
            shutil.rmtree(path)
    except OSError:
        pass
