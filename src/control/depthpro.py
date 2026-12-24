"""Local, opt-in DepthPro2-B inference. Never request simulator depth or infer object identity."""
from __future__ import annotations

import hashlib
import io
import json
import math
import os
import subprocess
import sys
import time
from functools import lru_cache
from pathlib import Path

import numpy as np

WEIGHT_SHA = "244ff85e0d9bde6e0f985de1c61420abc4c2110265b495c974556225ac2b60ed"


def enabled():
    return os.getenv("PAI_DEPTHPRO_B") == "1"


@lru_cache(maxsize=1)
def load_model():
    """Run only inside the dedicated Conda environment with local research weights."""
    import torch
    from depth_pro_2 import DepthPro2

    root = Path.home() / ".cache/omni-depthpro2/B"
    with (root / "model.safetensors").open("rb") as weights:
        if hashlib.file_digest(weights, "sha256").hexdigest() != WEIGHT_SHA:
            raise ValueError("DepthPro2-B checksum mismatch")
    return DepthPro2.from_pretrained(str(root), precision=torch.bfloat16, strict=True).to("cuda").eval()


def infer(rgb, focal):
    import torch
    from depth_pro_2.model import to_normalized_tensor

    model = load_model()
    with torch.inference_mode():
        image = to_normalized_tensor(rgb, device=torch.device("cuda"))
        return model.infer(image, f_px=focal)["depth"].float().cpu().numpy()


@lru_cache(maxsize=4)
def _predict(raw, shape, focal):
    interpreter = Path.home() / "miniconda3/envs/gear_depth/bin/python"
    env = {k: os.environ[k] for k in ("HOME", "PATH", "LD_LIBRARY_PATH", "CUDA_VISIBLE_DEVICES")
           if k in os.environ}
    result = subprocess.run([str(interpreter), "-I", str(Path(__file__).resolve()), str(focal),
                             *map(str, shape)], input=raw, capture_output=True, check=True,
                            timeout=35, env=dict(env, HF_HUB_OFFLINE="1"))
    depth = np.load(io.BytesIO(result.stdout), allow_pickle=False)
    if depth.shape != shape[:2]:
        raise ValueError("depth dimensions")
    return depth


def predict(rgb, camera):
    h, w = camera["height"], camera["width"]
    if rgb.shape != (h, w, 3) or rgb.dtype != np.uint8 or not 0 < camera["fovy_deg"] < 180:
        raise ValueError("invalid camera input")
    focal = h / (2 * math.tan(math.radians(camera["fovy_deg"]) / 2))
    return _predict(rgb.tobytes(), rgb.shape, focal)


def sample_gap(obs, cameras, arm, camera, pixel, surface_pixel):
    """Use a nearby bare work surface as the metric reference in the same image."""
    from control.geometry import _ray, vertical_gap

    base = vertical_gap(obs, arm, camera)
    if base["kind"] == "unavailable":
        return base
    try:
        cal = cameras[camera]
        ee = obs.proprio["arms"][arm]
        table_z = ee["ee_pos"][2] - ee["ee_z_above_floor_m"]
        camera_height = cal["pos"][2] - table_z
        if not math.isfinite(camera_height) or camera_height <= 0:
            raise ValueError
        patches = []
        for point in (pixel, surface_pixel):
            if not isinstance(point, list) or len(point) != 2:
                raise ValueError
            _ray(cal, {"pixel": point})
            x, y = point
            if not (2 <= x < cal["width"]-2 and 2 <= y < cal["height"]-2):
                raise ValueError
            patches.append((x, y))
        if math.dist(*patches) < 7:
            raise ValueError
        right, up = np.asarray([cal["image_right_world"], cal["image_up_world"]])
        forward = np.cross(up, right)
        focal = cal["height"] / (2 * math.tan(math.radians(cal["fovy_deg"]) / 2))
        depth = predict(obs.frames[camera], cal)
        distances = []
        for x, y in patches:
            v, u = np.mgrid[y-2:y+3, x-2:x+3]
            dz = (forward[2] + ((u+.5-cal["width"]/2)*right[2]
                                - (v+.5-cal["height"]/2)*up[2]) / focal)
            patch = depth[v, u]
            if np.any(dz >= -.2) or not np.isfinite(patch).all() or np.any(patch <= 0):
                raise ValueError
            distances.append(np.percentile(-dz * patch, [10, 50, 90]))
        target, surface = distances
        scale = camera_height / surface[1]
        if abs(surface[1] - camera_height) > .005:
            return {**base, "reason": "surface_depth_mismatch", "kind": "unavailable"}
        if max(d[2]-d[0] for d in distances) * scale > .01:
            return {"kind": "unavailable", "reason": "unstable_depth"}
        low = camera_height * (1 - target[2] / surface[0])
        high = camera_height * (1 - target[0] / surface[2])
        if high < -.005 or low >= camera_height:
            return {"kind": "unavailable", "reason": "check_surface_reference"}
        gap = [round(base["ee_above_surface_mm"] - float(z)*1000, 1) for z in (high, low)]
        return {**base, "kind": "estimated_z_gap", "target_source": "depthpro2_b",
                "gap_mm": gap,
                "meaning": "Patch spread only. Positive = EE above target. No clearance guarantee."}
    except (KeyError, TypeError, ValueError, IndexError, OverflowError):
        return {"kind": "unavailable", "reason": "invalid_depth_or_pixels"}
    except (OSError, subprocess.SubprocessError):
        return {"kind": "unavailable", "reason": "depth_inference_failed"}


def shadow(root, cameras, timeout=240):
    """Process completed RGB files in a separate process. No writes to the controller directory."""
    from PIL import Image

    offline = (root / "bench/bench_summary.json").is_file()
    folder = root / ("shadow-replay" if offline else "shadow")
    folder.mkdir()
    leg = root / "bench/leg_01"
    deadline = time.monotonic() + timeout
    seen = set()
    with (folder / "measurements.jsonl").open("x", encoding="utf8") as log:
        while time.monotonic() < deadline:
            done = (root / "bench/bench_summary.json").is_file()
            for path in sorted((leg / "observations").glob("step_*.png")):
                camera = path.stem.split("_", 2)[-1]
                if path in seen or camera not in cameras:
                    continue
                try:
                    with Image.open(path) as img:
                        rgb = np.array(img.convert("RGB"))
                except OSError:
                    if done:
                        raise
                    continue
                cal = cameras[camera]
                if rgb.shape[:2] != (cal["height"], cal["width"]):
                    raise ValueError("camera size mismatch")
                focal = cal["height"] / (2 * math.tan(math.radians(cal["fovy_deg"]) / 2))
                start = time.monotonic()
                depth = infer(rgb, focal)
                if depth.shape != rgb.shape[:2]:
                    raise ValueError("invalid depth map")
                invalid = ~np.isfinite(depth) | (depth <= 0)
                if invalid.any():
                    depth = np.where(invalid, np.nan, depth)
                elapsed = round((time.monotonic() - start) * 1000, 2)
                np.save(folder / path.with_suffix(".npy").name, depth, allow_pickle=False)
                record = dict(image=path.name, sha256=hashlib.sha256(rgb.tobytes()).hexdigest(),
                              f_px=focal, inference_ms=elapsed, invalid_pixels=int(invalid.sum()),
                              during_run=not (root / "bench/bench_summary.json").exists())
                print(json.dumps(record), file=log, flush=True)
                seen.add(path)
            if done:
                return len(seen)
            time.sleep(.25)
    raise TimeoutError("Shadow observer timed out")


if __name__ == "__main__" and sys.argv[1] == "--shadow":
    root = Path(sys.argv[2])
    load_model()
    print(shadow(root, json.loads((root / "intrinsics.json").read_bytes())))
elif __name__ == "__main__":
    from contextlib import redirect_stdout

    shape = tuple(map(int, sys.argv[2:]))
    pixels = np.frombuffer(sys.stdin.buffer.read(), dtype=np.uint8).reshape(shape).copy()
    with io.BytesIO() as stream:
        with redirect_stdout(sys.stderr):
            np.save(stream, infer(pixels, float(sys.argv[1])), allow_pickle=False)
        sys.stdout.buffer.write(stream.getvalue())
