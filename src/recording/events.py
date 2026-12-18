"""Decision event recording (decisions.jsonl) — one shared code path.

Recording and any future live event feed (Phase 1) subscribe to the same
EventEmitter, so live and post-hoc views cannot disagree (decision D-012).
Events are written by the server side, not by whichever client is driving.
"""

from __future__ import annotations

import json
import os
import tempfile
from collections.abc import Callable
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def sha256_hex(data: bytes) -> str:
    import hashlib

    return hashlib.sha256(data).hexdigest()


def write_json_atomic(path: Path, payload: Any) -> None:
    """Atomic JSON write: temp file in the same dir, then os.replace."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(dir=str(path.parent), suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2, ensure_ascii=False, default=str)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_name, path)
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


class EventEmitter:
    """Tiny synchronous pub/sub with sequence numbers and timestamps."""

    def __init__(self) -> None:
        self._subscribers: list[Callable[[dict[str, Any]], None]] = []
        self._seq = 0

    def subscribe(self, callback: Callable[[dict[str, Any]], None]) -> None:
        self._subscribers.append(callback)

    def publish(self, event_type: str, payload: dict[str, Any]) -> dict[str, Any]:
        self._seq += 1
        event = {
            "seq": self._seq,
            "ts": utc_now_iso(),
            "type": event_type,
            "payload": payload,
        }
        for cb in list(self._subscribers):
            cb(event)
        return event


class JsonlRecorder:
    """Appends events as JSON lines; flushes every line (crash-safe enough for Phase 0)."""

    def __init__(self, path: Path):
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = path.open("a", encoding="utf-8")

    def __call__(self, event: dict[str, Any]) -> None:
        self._fh.write(json.dumps(event, ensure_ascii=False, default=str) + "\n")
        self._fh.flush()

    def count(self) -> int:
        """Number of valid lines currently in the file (for summarize/tests)."""
        self._fh.flush()
        n = 0
        with self.path.open("r", encoding="utf-8") as f:
            for line in f:
                if line.strip():
                    json.loads(line)
                    n += 1
        return n

    def close(self) -> None:
        self._fh.close()
