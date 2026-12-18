"""Deterministic episode watchdog: enforces wall-clock and idle hang timeouts."""

from __future__ import annotations

import threading
import time
from typing import Any


class EpisodeWatchdog:
    """Monitors wall-clock deadline and optional per-turn idle timeout."""

    def __init__(
        self,
        session: Any,
        wall_seconds: float,
        *,
        idle_timeout_s: float | None = None,
        poll_interval_s: float = 0.25,
    ):
        self._session = session
        self._wall_seconds = float(wall_seconds)
        self._idle_timeout_s = float(idle_timeout_s) if idle_timeout_s is not None else None
        self._poll_interval_s = max(0.01, float(poll_interval_s))
        self._stop_event = threading.Event()
        now = time.monotonic()
        self._deadline = now + self._wall_seconds
        self._last_touch = now
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def touch(self) -> None:
        with self._lock:
            self._last_touch = time.monotonic()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None and threading.current_thread() is not self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _run(self) -> None:
        while not self._stop_event.wait(self._poll_interval_s):
            if not getattr(self._session, "active", False):
                return
            now = time.monotonic()
            with self._lock:
                last_touch = self._last_touch
            if now >= self._deadline:
                self._session.abort(
                    detail=f"wall-clock limit exceeded ({self._wall_seconds}s)"
                )
                return
            if self._idle_timeout_s is not None and (now - last_touch) >= self._idle_timeout_s:
                self._session.abort(
                    detail=f"idle timeout exceeded ({self._idle_timeout_s}s)"
                )
                return
