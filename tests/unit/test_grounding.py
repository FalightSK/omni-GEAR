"""Observation-only geometry and memory invariants."""

import json

import pytest

from driver import llm_agent as driver
from driver.grounding import Grounding, surface

pytestmark = pytest.mark.unit


def patch(x, z=0.4):
    return {
        "step": 7,
        "center_3d": [x, 0, z],
        "outcome": "completed",
        "points": [{"xyz": [x + i / 1000, 0, z]} for i in range(-10, 11)],
    }


def test_cross_view_identity_is_a_hypothesis():
    ground = Grounding(limits={"left": {"max_delta_pos_m": [0.01, 0.02, 0.05]}})
    ground.snapshot({"step": 7, "proprio": {"arms": {"left": {"ee_pos": [0, 0, 0.4]}}}}, {})
    first = ground.measure("parcel", "side", patch(0.1))
    assert first["agreement"] == "single_view"
    assert first["approach_estimates"]["left"]["min_translation_steps"] == 10
    assert len(first["surface_samples"]) == 2
    assert ground.measure("parcel", "top", patch(0.101))["agreement"] == "overlap"
    assert ground.measure("parcel", "wrist", patch(0.3))["agreement"] == "conflict"
    assert ground.measure("other", "wrist", patch(0.1))["agreement"] == "single_view"
    ground.snapshot({"step": 8}, {})
    assert ground.measure("parcel", "side", patch(0.3))["agreement"] == "single_view"


def test_unreliable_depth_does_not_create_target():
    assert surface({"center_on_robot": True})["state"] == "occluded"
    assert surface({"center_3d": [0, 0, float("nan")]})["state"] == "missing_depth"
    assert surface({"center_3d": [1, 2, 3]})["state"] == "sparse"
    filtered = driver._public_feedback(
        {
            "touching": [{"part": "finger", "other": "hidden"}],
            "center_geom": "hidden",
            "scene_gt": {"name": "hidden"},
        }
    )
    assert filtered == {"touching": [{"part": "finger"}]}


async def test_duplicate_queries_are_snapshot_local(monkeypatch):
    requests = []

    class Session:
        async def call_tool(self, name, args):
            requests.append(args)
            return patch(0.12)

    monkeypatch.setattr(driver, "json_text", lambda r: r)
    ctx = driver._DriverContext(Session(), [], lambda _: None, direct_control=True)
    ctx.grounding.snapshot({"step": 7}, {})
    query = {"camera": "side", "region": {"x0": 2, "y0": 3, "x1": 6, "y1": 8}, "label": "parcel"}
    for _ in range(2):
        await driver._handle_read_depth(ctx, "id", query)
    assert json.loads(ctx.messages[-1]["content"])["cached"] and len(requests) == 1
    assert "label" not in requests[0]
    ctx.grounding.snapshot({"step": 8}, {}, moved=True)
    await driver._handle_read_depth(ctx, "next", query)
    assert len(requests) == 2


def test_raised_ring_requires_a_depression_and_surrounding_wall():
    import numpy as np

    from environments.libero.backend import _raised_ring

    x, y = np.mgrid[-12:13, -12:13].reshape(2, -1) * 0.005
    radius = np.hypot(x, y)
    ridge = (radius > 0.035) & (radius < 0.045)

    def detect(mask):
        return _raised_ring(np.stack([x, y, mask * 0.05]), [0.03, 0])

    ring = detect(ridge)
    assert ring and np.linalg.norm(ring["center_xy"]) < 0.01
    assert 0.03 < ring["radius_m"] < 0.05
    assert detect(radius < 0.045) is None
    assert detect(x > 0) is None
    assert detect(ridge & (x > 0) & (y > 0)) is None


async def test_visual_index_maps_bounded_windows_and_rejects_expired_tags():
    import base64
    import io

    from PIL import Image, ImageDraw

    img = Image.new("RGB", (512, 512), "gray")
    draw = ImageDraw.Draw(img)
    draw.ellipse((290, 150, 330, 190), fill="black")
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    ctx = driver._DriverContext(None, [], lambda _: None)
    ctx.assisted = True
    blocks = driver._indexed_observation(ctx, {}, {"birdview": base64.b64encode(buf.getvalue()).decode()})
    box = ctx.visual_regions["A"]
    with Image.open(io.BytesIO(base64.b64decode(blocks[-1]["image_url"]["url"].split(",")[1]))) as panel:
        assert panel.size == (704, 448)
        # A black source remains visible at its original relative location on the left.
        assert max(panel.getpixel((16 + round(310 * 416/512), 16 + round(170 * 416/512)))) < 10
    assert box["x0"] < 310 < box["x1"] and box["y0"] < 170 < box["y1"]
    assert (box["x1"] - box["x0"] + 1) * (box["y1"] - box["y0"] + 1) <= 1024
    ctx.visual_regions.clear()
    recent = driver._assisted_history([{"role": "user", "content": blocks}], ctx, 1)
    assert "Birdview candidates" not in json.dumps(recent)
    assert "Birdview candidates" in json.dumps(blocks)
    await driver._handle_read_depth(ctx, "read", {"candidate": "A", "camera": "birdview"})
    assert "Expired" in ctx.messages[-1]["content"]


async def test_transfer_blocks_incorrect_spatial_selection():
    ctx = driver._DriverContext(None, [], lambda _: None)
    ctx.requires_between = True
    ctx.visual_regions = {
        k: dict(x0=x - 6, x1=x + 6, y0=y - 6, y1=y + 6)
        for k, x, y in [("A", 20, 20), ("B", 20, 40), ("C", 20, 60), ("D", 60, 20)]
    }
    assert driver.between_candidates(ctx.visual_regions)["B"] == ["A", "C"]
    await driver._handle_transfer(ctx, "test", {"source": "D", "destination": "C", "between": ["A", "C"]})
    assert "check source" in ctx.messages[-1]["content"]
    assert ctx.actions == 0


async def test_transfer_rejects_edge_of_broader_inclined_surface():
    ctx = driver._DriverContext(None, [], lambda _: None)
    ctx.visual_regions = {"A": {}, "B": {}, "C": {}}
    ctx.measured_candidates = {
        "A": {"shape": "tall", "window_px": 9},
        "B": {"shape": "inclined surface", "window_px": 9},
        "C": {"shape": "inclined surface", "window_px": 27},
    }
    await driver._handle_transfer(ctx, "test", {"source": "A", "destination": "B", "inclined": True})
    assert "surface C" in ctx.messages[-1]["content"] and not ctx.actions


def test_front_sheet_projects_centers_and_skips_behind_camera():
    import base64
    import io

    from PIL import Image

    from driver.grounding import front_sheet

    rgb = Image.new("RGB", (128, 128), "red")
    rgb.paste("blue", (64, 0, 128, 128))
    buf = io.BytesIO()
    rgb.save(buf, "PNG")
    frame = base64.b64encode(buf.getvalue())
    pose = dict(pos=[0, 0, 0], quat_wxyz=[1, 0, 0, 0], fovy_deg=90)
    centers = {"B": [.5, 0, -1], "A": [-.5, 0, -1], "C": [0, 0, 1]}
    sheet = Image.open(io.BytesIO(base64.b64decode(front_sheet(frame, pose, centers))))
    assert sheet.size == (256, 180)
    assert sheet.getpixel((60, 60)) == (0, 0, 255)
    assert sheet.getpixel((190, 60)) == (255, 0, 0)
    single = Image.open(io.BytesIO(base64.b64decode(front_sheet(frame, pose, {"Z": centers["A"]}))))
    assert single.size == (128, 180) and single.getpixel((60, 60)) == (255, 0, 0)
    assert front_sheet(frame, None, centers) is None


def test_front_visibility_requires_unique_current_consistent_surface():
    from driver.grounding import front_visibility

    center = [0, 0, 1]
    sample = {"center_3d": [0, 0, 0.97], "step": 5}
    boxes = {"A": (128, 128), "B": (80, 100)}

    def check(mapping, **update):
        return front_visibility("A", mapping, (256, 256), center, sample | update, 5)

    assert check(boxes) == check(dict(reversed(boxes.items()))) == "visible"
    assert check({}) == "outside"
    assert check(boxes | {"A": (2, 128)}) == "clipped"
    assert check(boxes | {"B": (130, 126)}) == "overlap"
    assert check(boxes, center_on_robot=True) == "occluded"
    assert check(boxes, step=4) == "unverified"
    assert check(boxes, center_3d=[0, 0, .87]) == "depth_conflict"


def test_comparison_retains_all_candidates_and_hides_conflicting_views():
    import base64
    import io

    from PIL import Image

    from driver.grounding import comparison_sheet

    def image(color):
        stream = io.BytesIO()
        Image.new("RGB", (128, 128), color).save(stream, format="PNG")
        return base64.b64encode(stream.getvalue()).decode()

    frames = {"agentview": image("blue"), "birdview": image("red")}
    regions = {k: dict(x0=30, x1=40, y0=30, y1=40) for k in "ZQAJ"}
    pixels = {k: (64, 64) for k in regions}
    sheet = comparison_sheet(frames, regions, pixels, {"Z": "overlap", "A": "visible"})
    with Image.open(io.BytesIO(base64.b64decode(sheet))) as result:
        assert result.size == (576, 272)
        assert result.getpixel((10, 160)) == (255, 0, 0)
        assert result.getpixel((120, 60)) == (24, 24, 24)
        assert result.getpixel((504, 60)) == (0, 0, 255)
