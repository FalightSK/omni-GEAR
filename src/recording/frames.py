"""Generic frame rendering: RGB uint8 frames -> PNG bytes.

Injected into the Session as the `renderer`, so the session stays
rendering-agnostic while persisting exactly what the MCP tools return
(one shared code path for recording and live events — decision D-012).
"""

from __future__ import annotations

import io
from typing import Any

import numpy as np
from PIL import Image, ImageDraw


def frames_to_png(frames: dict[str, Any]) -> dict[str, bytes]:
    out: dict[str, bytes] = {}
    for name, arr in frames.items():
        img = Image.fromarray(arr.astype("uint8"), mode="RGB")
        buf = io.BytesIO()
        img.save(buf, format="PNG", compress_level=1)
        out[name] = buf.getvalue()
    return out


def depth_to_rgb(
    depth_m: np.ndarray,
    *,
    min_m: float | None = None,
    max_m: float | None = None,
    annotate: bool = True,
) -> np.ndarray:
    """Render a 2D metric depth map (meters) into a high-contrast RGB image.

    Near surfaces map to bright warm tones (yellow/red) and far surfaces map
    to dark cool tones (blue/indigo). When `annotate=True`, a compact scale
    legend bar is drawn along the bottom edge showing the near/far metric range.
    """
    arr = np.asarray(depth_m, dtype=np.float64)
    if arr.ndim != 2:
        raise ValueError(f"depth_to_rgb expects a 2D array, got shape {arr.shape}")
    finite = np.isfinite(arr) & (arr < 1e4)
    if np.any(finite):
        vals = arr[finite]
        lo = float(min_m) if min_m is not None else float(np.percentile(vals, 2))
        hi = float(max_m) if max_m is not None else float(np.percentile(vals, 98))
    else:
        lo, hi = 0.0, 1.0
    if hi <= lo + 1e-6:
        hi = lo + 1e-3

    # norm = 0 (near) -> 1 (far); invert so near = bright warm, far = dark cool
    norm = np.clip((arr - lo) / (hi - lo), 0.0, 1.0)
    t = 1.0 - np.where(finite, norm, 1.0)
    r = np.clip(1.5 * t - 0.1, 0.0, 1.0)
    g = np.clip(1.6 * t - 0.45, 0.0, 1.0)
    b = np.clip(0.85 - 0.9 * np.abs(t - 0.35), 0.0, 1.0)
    rgb = np.stack([r, g, b], axis=-1)
    rgb = np.where(finite[..., None], rgb, 0.0)
    out = np.clip(rgb * 255.0, 0, 255).astype(np.uint8)

    if annotate and out.shape[0] >= 32 and out.shape[1] >= 64:
        img = Image.fromarray(out, mode="RGB")
        draw = ImageDraw.Draw(img)
        h, w = out.shape[:2]
        bar_h = 12
        draw.rectangle([0, h - bar_h, w - 1, h - 1], fill=(12, 12, 16))
        draw.text((3, h - bar_h + 1), f"near {lo:.2f}m", fill=(255, 220, 80))
        far_txt = f"far {hi:.2f}m"
        draw.text((max(w // 2, w - len(far_txt) * 6 - 4), h - bar_h + 1), far_txt, fill=(110, 180, 255))
        out = np.asarray(img, dtype=np.uint8)
    return out
