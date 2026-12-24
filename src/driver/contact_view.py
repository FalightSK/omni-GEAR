"""Current-frame surface proposals for non-grasping manipulation."""

from __future__ import annotations

import base64
import io
import math
import re
from dataclasses import dataclass

import numpy as np
from PIL import ImageDraw, ImageFont

from driver import coordinated
from driver.adaptive import schema
from driver.grounding import xyz


@dataclass(frozen=True)
class Edge:
    camera: str
    center: tuple[int, int]
    offset: tuple[int, int]

    def patches(self, size):
        x, y = self.center
        u, v = self.offset
        for t in (0, -1, 1):
            a, b = x + t*u, y + t*v
            radius = min(9, a, b, size[0]-1-a, size[1]-1-b)
            if radius < 3:
                return
            yield dict(x0=a-radius, x1=a+radius, y0=b-radius, y1=b+radius)


@dataclass(frozen=True)
class MeasuredEdge(Edge):
    anchors: tuple
    generation: int


def fit_edge(edge, patches, generation):
    """Fit a straight horizontal segment across windows, excluding background and posts."""
    samples = []
    seed = np.asarray(patches[0]["center_3d"])
    for i, patch in enumerate(patches):
        for p in patch.get("points", []):
            point = xyz(p.get("xyz"))
            if (point and abs(point[2]-seed[2]) <= 0.006 and math.dist(point, seed) <= 0.15
                    and all(type(p.get(k)) is int for k in ("u", "v"))):
                samples.append((*point, p["u"], p["v"], i))
    if len(samples) < 7:
        return None
    cloud = np.array(samples)
    # Drop isolated hits beyond the thin band until the fit stabilizes. A single line
    # must be supported by different depth queries on the same observation.
    for _ in range(5):
        if len(cloud) < 7 or len(set(cloud[:, 5])) < 2:
            return None
        xy = cloud[:, :2]
        center = xy.mean(axis=0)
        values, axes = np.linalg.eigh(np.cov(xy.T))
        keep = np.abs((xy-center) @ axes[:, 0]) <= 0.009
        if keep.all():
            break
        cloud = cloud[keep]
    else:
        return None
    along = (xy-center) @ axes[:, 1]
    lo, hi = np.quantile(along, [0.05, 0.95])
    if (not 0.032 <= hi-lo <= 0.21 or values[1] < 6*values[0]
            or np.diff(np.sort(along)).max() > 0.024
            or abs((seed[:2]-center) @ axes[:, 0]) > 0.013):
        return None
    z = float(np.median(cloud[:, 2]))
    anchors = tuple((*map(float, center + d*axes[:, 1]), z) for d in ((lo+hi)/2, lo, hi))
    # Refine the overlay, too. A leading/trailing background pixel should
    # never be painted as an available part of the physical stroke.
    slope, intercept = np.polyfit(along, cloud[:, 3:5], 1)
    pixel = tuple(map(round, intercept + (lo+hi)/2*slope))
    half = tuple(map(round, 0.5*(hi-lo)*slope))
    return MeasuredEdge(edge.camera, pixel, half, anchors, generation)


def family(instruction):
    if not re.search(r"^\s*(?:please\s+)?(?:press|tap|depress|push|slide|close|shut)\b",
                     instruction, flags=re.I):
        return None
    if re.search(r"\b(?:press|depress|tap|button|switch)\b", instruction, re.I):
        return "press"
    return "push_line"


def parallel_bar(gray, edge):
    """Look for a finite, shorter ridge beside a long edge of either polarity."""
    scale = max(1.0, max(gray.shape) / 256)
    radius = math.hypot(*edge.offset)
    if radius < 7 * scale:
        return None
    along = np.asarray(edge.offset) / radius
    normal = np.array([along[1], -along[0]])

    def sample(a, b):
        pos = edge.center + a[..., None] * along + b[..., None] * normal
        u, v = np.moveaxis(np.rint(pos).astype(int), -1, 0)
        return gray[v.clip(0, gray.shape[0]-1), u.clip(0, gray.shape[1]-1)]

    # A bright side panel can merge a dark handle and the gap behind it.
    # Check both flanks along five cross-sections, independent of camera roll.
    a, b, half = np.meshgrid(np.arange(-0.45*radius, 0.45*radius, scale),
                             np.r_[-16:-4, 5:17]*scale, np.arange(3, 6)*scale, indexing="ij")
    t = a[..., None] + np.arange(-2, 3)*0.19*radius
    y, w = b[..., None], half[..., None]
    middle, left, right = sample(t, y), sample(t, y-w), sample(t, y+w)
    polarity = np.sign((left + right - 2*middle).mean(axis=-1, keepdims=True))
    contrast = np.minimum((left-middle)*polarity, (right-middle)*polarity)
    quality = contrast.clip(-60, 80).mean(axis=-1) - middle.std(axis=-1)
    quality[(contrast > 18).sum(axis=-1) < 4] = 0
    quality[np.abs(sample(t, y-w*0.4)-sample(t, y+w*0.4)).mean(axis=-1) > 38] = 0
    ends = sample(a[..., None] + np.array([-radius, radius]), y)
    termination = ((ends-middle.mean(axis=-1, keepdims=True))*polarity).min(axis=-1)
    quality[termination < 20] = 0
    quality -= np.maximum(0, 35-termination) + 0.02*np.abs(a)
    index = np.unravel_index(np.argmax(quality), quality.shape)
    if quality[index] < 45:
        return None
    center = tuple(map(round, edge.center + along*a[index] + normal*b[index]))
    offset = tuple(map(round, 0.46*np.asarray(edge.offset)))
    return Edge(edge.camera, center, offset)


async def survey(ctx, instruction, read):
    """Check plausible edges with public depth before paying for a semantic choice."""
    state, ground = ctx.adaptive, ctx.grounding
    if (family(instruction) != "push_line" or state.manual or state.surveyed_edges is not None
            or state.monitor.loads or state.monitor.blocked or ctx.holding_likely
            or "read_depth" not in ctx.tool_names or state.generation != ground.generation):
        return
    floor = next((v["floor_z_world_m"] for v in ground.heights.values()
                  if v.get("floor_z_world_m") is not None), None)
    accepted = state.surveyed_edges = {}
    if floor is None:
        return
    remaining = min(18, max(0, (ctx.recovery.depth_left or 0) - 3))

    async def measure(edge, size):
        nonlocal remaining
        patches = []
        for j, region in enumerate(edge.patches(size)):
            if remaining <= 0:
                break
            remaining -= 1
            data = await read(ctx, edge.camera, region)
            center = xyz(data.get("center_3d"))
            if (data.get("step") != ground.step or data.get("outcome") != "completed"
                    or data.get("center_on_robot") or data.get("closest_on_robot")
                    or not center or (not j and not 0.024 <= center[2]-floor <= 0.35)):
                if not j:
                    return None
                continue
            patches.append(data)
        return fit_edge(edge, patches, ground.generation) if len(patches) >= 2 else None

    serial = 0
    for camera in ("agentview", "birdview"):
        if not ground.images.get(camera):
            continue
        image = coordinated._rgb(ground.images[camera])
        gray = np.asarray(image.convert("L"), dtype=float)
        for edge in edges(camera, image):
            if remaining < 2 or len(accepted) >= 5:
                break
            tag = chr(65 + serial)
            serial += 1
            result = await measure(edge, image.size)
            if not result and remaining >= 3 and (bar := parallel_bar(gray, edge)):
                result = await measure(bar, image.size)
            if result:
                accepted[tag] = result
    ctx.log({"type": "contact_survey", "frame": state.frame, "candidates": serial,
             "eligible": {k: {"camera": e.camera, "center": e.center, "anchors": e.anchors}
                          for k, e in accepted.items()}})


def _components(mask):
    """Connected foreground runs at one contrast threshold."""
    for row, col in zip(*mask.nonzero(), strict=True):
        if not mask[row, col]:
            continue
        todo = [(int(col), int(row))]
        mask[row, col] = False
        pixels = []
        while todo:
            x, y = todo.pop()
            pixels.append((x, y))
            for a, b in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
                if 0 <= a < mask.shape[1] and 0 <= b < mask.shape[0] and mask[b, a]:
                    mask[b, a] = False
                    todo.append((a, b))
        if len(pixels) >= 10:
            yield np.asarray(pixels, dtype=float)


def edges(camera, frame):
    """Find narrow bars using local contrast and the principal axis of each region."""
    w, h = frame.size
    scale = max(1.0, max(w, h)/256)
    gray = np.asarray(frame.convert("L").resize((round(w/scale), round(h/scale))), dtype=float)
    # Compare neighbouring strips. This retains both light and dark ridges on broad surfaces.
    context = np.pad(gray, 8, mode="edge")
    contrast = np.zeros_like(gray)
    for u, v in ((7, 0), (0, 7), (5, 5), (5, -5)):
        high = context[8+v:8+v+len(gray), 8+u:8+u+gray.shape[1]] - gray
        low = context[8-v:8-v+len(gray), 8-u:8-u+gray.shape[1]] - gray
        contrast = np.maximum(contrast, np.maximum(np.minimum(high, low), np.minimum(-high, -low)))
    ranked = []
    for threshold in (15, 25, 40, 60, 90):
        for points in _components(contrast >= threshold):
            if len(points) > 1800:
                continue
            center = points.mean(axis=0)
            values, axes = np.linalg.eigh(np.cov(points.T))
            length, width = np.sqrt(np.maximum(0, 12*values[::-1]))
            if not (10 <= length <= 110 and 1.4 <= width <= 17 and length > 2.25*width
                    and len(points) >= 0.47*length*width):
                continue
            along = axes[:, 1]
            # Center three independent samples well inside the ends of the bar.
            uv = np.rint(center + np.outer([-0.28, 0, 0.28], along*length)).astype(int)
            if (uv.min() < 1 or (uv[:, 0] >= gray.shape[1]-1).any()
                    or (uv[:, 1] >= gray.shape[0]-1).any()):
                continue
            strengths = contrast[uv[:, 1], uv[:, 0]]
            if strengths.min() < 12:
                continue
            xy = tuple(map(round, (center + 0.5)*scale - 0.5))
            offset = tuple(map(round, 0.28 * length * scale * along))
            score = length * min(width, 5) * math.sqrt(float(np.median(strengths)))
            ranked.append((score, Edge(camera, xy, offset)))
    found = []
    for _, edge in sorted(ranked, key=lambda entry: -entry[0]):
        if all(math.dist(edge.center, other.center) > 6 * scale for other in found):
            found.append(edge)
    return found[:12]


def _panel(frame, index):
    """Connect a non-obscuring letter to each measured location."""
    image = frame.copy()
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default(size=16)
    occupied = []
    for tag, feature in index.items():
        if isinstance(feature, Edge):
            x, y = feature.center
            u, v = feature.offset
            draw.line((x-u, y-v, x+u, y+v), fill="yellow", width=2)
        else:
            a, b, w, h = feature.box
            x, y = a + w//2, b + h//2
            draw.rectangle((a, b, a+w, b+h), outline="yellow", width=2)
        for dx, dy in ((-27, -6), (27, -6), (0, -27), (0, 27), (30, 20), (-30, 20)):
            px, py = min(max(x+dx, 11), frame.width-12), min(max(y+dy, 11), frame.height-12)
            if all(math.dist((px, py), q) > 21 for q in occupied):
                break
        occupied.append((px, py))
        draw.line((x, y, px, py), fill="cyan", width=1)
        draw.rectangle((px-9, py-10, px+9, py+10), fill="black", outline="cyan")
        draw.text((px, py), tag, font=font, fill="white", anchor="mm")
    buf = io.BytesIO()
    image.save(buf, "PNG")
    url = "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode("ascii")
    return {"type": "image_url", "image_url": {"url": url}}


def offer(ctx, instruction, frame, alternatives):
    """Use the language to offer a family of actions. Only the model binds a target."""
    kind = family(instruction)
    if kind is None:
        return None
    state, ground = ctx.adaptive, ctx.grounding
    vertical = kind == "press"
    cameras = [f"{a}_eye_in_hand" for a in ground.limits] if vertical else ["agentview", "birdview"]
    content, proposals = [], {}
    for camera in cameras:
        encoded = ground.images.get(camera)
        if not encoded:
            continue
        view = coordinated._rgb(encoded)
        index = {}
        if vertical:
            for feature in coordinated.regions(camera, view):
                tag = chr(65 + len(proposals))
                proposals[tag] = index[tag] = feature
        else:
            index = {k: v for k, v in (state.surveyed_edges or {}).items()
                     if v.camera == camera and v.generation == ground.generation}
            proposals.update(index)
        label = f"{camera}. Letters {list(index)}. "
        if vertical:
            label += "Hue degrees " + ", ".join(f"{k} {round(v.hue*360/256)}" for k,v in index.items())
        elif index:
            label += "Stroke directions in birdview. "
            for k, edge in index.items():
                _, a, b = edge.anchors
                axis = "left or right" if abs(a[0]-b[0]) > abs(a[1]-b[1]) else "up or down"
                label += f"{k} {axis}. "
        content.extend([{"type": "text", "text": label}, _panel(view, index)])
    if not proposals:
        if vertical:
            return None
        prompt = f"Task: {instruction}\nNo consistent raised linear surface. Reinspect or finish safely."
        return ([{"role": "system", "content": prompt}, {"role": "user", "content": content}],
                alternatives)
    state.contacts = proposals
    choice = {"type": "string", "enum": list(proposals)}
    if vertical:
        operation = schema("press", "Press in order. Each stroke centers, depresses, holds and lifts clear.",
                           {"frame": frame, "order": {"type": "array", "items": choice,
                                                     "minItems": 1, "maxItems": len(ground.limits)}},
                           ("frame", "order"))
        guide = ("Choose the letters in the requested order from the wrist images, one per hand. "
                 "Press once with the full sequence. Hue 0/360 red, 60 yellow, 120 green, 240 blue.")
    else:
        fields = {"frame": frame, "target": choice,
                  "toward": {"type": "string", "enum": ["left", "right", "up", "down"]}}
        if len(ground.limits) > 1:
            fields["arm"] = {"type": "string", "enum": list(ground.limits)}
        operation = schema("push_line", "Push against one bar along the normal to its measured long axis.",
                           fields, tuple(fields))
        guide = ("Select the yellow line on the requested movable part, preferably across the middle "
                 "of its handle in agentview. The cyan leader joins a label to a line. Check birdview "
                 "to choose the approximate PUSH direction in the overhead image, from the contact "
                 "toward the desired position. The controller measures the precise angle using depth.")
    correction = (" Last interruption: " + state.last_correction) if state.last_correction else ""
    prompt = (f"Task: {instruction}\n{guide} Use take_control for a different approach or finish if "
              f"unsafe.{correction}")
    content.append({"type": "text", "text": f"Current frame {state.frame}. Actions left "
                    f"{ctx.recovery.remaining}."})
    return ([{"role": "system", "content": prompt}, {"role": "user", "content": content}],
            [operation, *alternatives])
