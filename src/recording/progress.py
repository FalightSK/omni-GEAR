"""Small, append-only driver events shared with the MCP viewer process."""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path


class Progress:
    def __init__(self, path: Path | None, *, console: bool):
        self.path = path
        self.console = console
        self.tokens = self.sequence = self.turn = 0
        self.start = time.monotonic()

    def record(self, entry):
        kind = entry.get("type")
        detail = entry.get("reason")
        if kind == "request_budget":
            detail = "Waiting for model"
        elif kind == "assistant":
            self.tokens += entry["usage"]["total_tokens"]
            tools = ", ".join(c["name"] for c in entry["tool_calls"])
            detail = f"{tools or 'No tool'} / {entry['vlm_ms']} ms"
        elif kind == "act_result":
            detail = f"{entry['phase']} / {entry['outcome']} {detail or ''}"
        elif kind == "mode_result":
            detail = f"{entry['mode']} / {entry['result']} / expected {entry['expected']}"
        elif kind == "adaptive_event":
            detail = f"{entry['skill']} / {entry['stage']}"
        elif kind == "unverified_report":
            detail = f"Model response (unverified) · {entry.get('claim') or 'No reason provided'}"
        elif kind == "observe_result":
            detail = f"Observation at step {entry['meta']['step']}"
        elif kind not in {"driver_stop", "finish", "chat_error", "tool_error", "complete", "starting"}:
            return
        self.turn = entry.get("turn", self.turn)
        self.sequence += 1
        event = dict(seq=self.sequence, elapsed=round(time.monotonic()-self.start, 2),
                     turn=self.turn, tokens=self.tokens, type=kind,
                     detail=" ".join(str(detail or kind).split())[:220])
        if self.path:
            try:
                with self.path.open("a", encoding="utf-8") as log:
                    log.write(json.dumps(event) + "\n")
            except OSError as exc:
                print(f"Progress log unavailable: {exc}", file=sys.stderr)
                self.path = None
        if self.console:
            message = (f"[{event['elapsed']:7.2f}s | turn {self.turn} | {self.tokens:,} tokens] "
                       f"{event['detail']}")
            try:
                print(message, file=sys.stderr, flush=True)
            except (OSError, UnicodeError):
                self.console = False


def recent(path: Path | None, after: int):
    """Read a bounded tail. Retry unfinished lines on the next poll."""
    if not path:
        return []
    try:
        with path.open("rb") as log:
            log.seek(max(0, log.seek(0, 2) - 65536))
            lines = log.readlines()
    except OSError:
        return []
    events = []
    for line in lines:
        if line.endswith(b"\n"):
            try:
                item = json.loads(line)
            except ValueError:
                continue
            if isinstance(item, dict) and type(item.get("seq")) is int and item["seq"] > after:
                events.append(item)
    return events
