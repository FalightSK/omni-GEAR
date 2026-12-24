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


@pytest.mark.parametrize("adaptive, calls", [(False, 13), (True, 12)])
async def test_survey_preserves_same_frame_candidates_for_lift_budget(monkeypatch, adaptive, calls):
    from driver.adaptive import State

    requests = []

    class Session:
        async def call_tool(self, name, args):
            requests.append(args)
            return patch(0.12)

    monkeypatch.setattr(driver, "json_text", lambda r: r)
    ctx = driver._DriverContext(Session(), [], lambda _: None, direct_control=True)
    ctx.grounding.snapshot({"step": 7}, {})
    if adaptive:
        State(10).refresh(ctx.grounding)
    probe = driver._evidence_probe(ctx)
    probe.direct_control = True
    for x in [*range(12), 0]:
        await driver._handle_read_depth(probe, "probe", {
            "camera": "side" if x < 8 else "front", "region": dict(x0=x, x1=x+2, y0=2, y1=5),
        })
    assert len(requests) == calls
    ctx.grounding.snapshot({"step": 8}, {}, moved=True)
    assert not probe.grounding.cache


@pytest.mark.parametrize("field", ["closest_on_robot", "center_on_robot"])
async def test_self_occlusion_takes_precedence_over_an_edge_shift(field, monkeypatch):
    class Session:
        async def call_tool(self, name, args):
            data = patch(0)
            data[field] = True
            data["closest_3d"] = [0.04, 0, 0.5]
            data["points"] = [
                {"xyz": [0, 0, 0.4 if x < 12 else 0.5], "u": x, "v": y}
                for x in (0, 5, 10, 15) for y in (0, 5, 10, 15)
            ]
            return data

    monkeypatch.setattr(driver, "json_text", lambda r: r)
    ctx = driver._DriverContext(Session(), [], lambda _: None)
    ctx.assisted = True
    query = dict(camera="birdview", region=dict(x0=0, x1=15, y0=0, y1=15))
    await driver._handle_read_depth(ctx, "target", query)
    result = json.loads(ctx.messages[-1]["content"])
    assert result["warning"].startswith("probe_hit_robot_arm")
    assert not ctx.saved_targets


def test_recentered_depth_must_match_same_rim():
    from driver.planning import matching_rim

    ring = dict(center_xy=[0, 0], top_z=0.07, radius_m=0.05)
    sample = dict(raised_ring=dict(ring, center_xy=[0.008, 0]))
    assert matching_rim(ring, sample)
    assert not matching_rim(ring, dict(sample, closest_on_robot=True))
    for change in [dict(center_xy=[0.03, 0]), dict(top_z=0.09), dict(radius_m=0.03)]:
        assert not matching_rim(ring, dict(raised_ring=dict(ring, **change)))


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


@pytest.mark.parametrize("slope", [(-0.29, 0.03), (0.0, 0.25), (0.30, 0.0), (-0.17, 0.13)])
def test_tilted_ring_needs_a_consistent_plane_around_a_depression(slope):
    import numpy as np

    from environments.libero.backend import _tilted_ring

    x, y = np.mgrid[-0.1:0.101:0.005, -0.1:0.101:0.005].reshape(2, -1)
    radius = np.hypot(x, y)
    inside = radius < 0.051
    level = np.where(inside, 0.04 + 0.045 * (radius / 0.05)**3, 0)
    tilted = level + inside * (slope[0]*x + slope[1]*y)

    def fit(z):
        return _tilted_ring(np.stack([x, y, z]), [0, 0, 0.04])

    ring = fit(tilted)
    assert ring["slope_xy"] == pytest.approx(slope, abs=0.018)
    assert ring["radius_m"] == pytest.approx(0.05, abs=0.004)
    assert ring["top_z"] == pytest.approx(tilted.max(), abs=0.00001)
    assert ring["level_z"] == pytest.approx(0.085, abs=0.004)
    assert fit(level) is None
    assert fit(np.where(x > 0, tilted, 0)) is None
    assert fit(np.where(radius < 0.01, 0.12, tilted)) is None
    assert fit(np.where(inside, 0.07 + slope[0]*x + slope[1]*y, 0)) is None
    assert fit(np.where((x > 0.025) & (y > 0.025), tilted + 0.03, tilted)) is None


def test_tilted_contact_needs_matching_slopes_and_uses_local_wall_height():
    from driver.grounding import recessed_contact

    ring = dict(center_xy=[0, 0], radius_m=0.05, base_z=0.04, level_z=0.085, top_z=0.10,
                slope_xy=[0.30, 0], observed_y_m=[0.10, 0.12])
    sample = dict(tilted_ring=ring, step=4, camera="birdview", outcome="completed", center_3d=[0, 0, 0.04])

    def check(**updates):
        return recessed_contact(sample, dict(sample, tilted_ring=dict(ring, **updates)), 0, 0.08, 0)

    assert check()["contact_xyz"] == pytest.approx([0, 0.031, 0.065])
    for change in (dict(level_z=0.09), dict(level_z=None), dict(slope_xy=[-0.3, 0]),
                   dict(slope_xy=None), dict(slope_xy=[0.3, float("nan")]), dict(observed_y_m=[0.03, 0.04])):
        assert check(**change) is None


def test_recessed_ring_must_have_an_inner_ridge_and_a_separate_boundary():
    import numpy as np

    from environments.libero.backend import _recessed_ring

    x, y = np.mgrid[-0.09:0.091:0.005, -0.09:0.091:0.005].reshape(2, -1)
    radius = np.hypot(x, y)
    dish = np.where(radius < 0.053, 0.21 + 0.045 * (radius / 0.053)**3, 0.20)
    wall = y < -0.065

    def detect(z, aim=(0, 0, 0.21)):
        return _recessed_ring(np.stack([x, y, z]), list(aim))

    fit = detect(np.where(wall, 0.27, dish))
    assert fit and np.linalg.norm(fit["center_xy"]) < 0.01
    assert 0.045 < fit["radius_m"] < 0.06
    assert 0.245 < fit["top_z"] < 0.26
    assert fit["observed_y_m"][0] < fit["observed_y_m"][1]
    assert detect(dish) is None
    assert detect(np.where(wall, 0.27, 0.21)) is None
    assert detect(np.where(wall, 0.27, np.where(x < 0, 0.21, dish))) is None
    assert detect(np.where(wall | (radius < 0.008), 0.27, dish)) is None


def test_recessed_contact_uses_both_jaws_and_rejects_a_disagreeing_wider_view():
    from driver.grounding import recessed_contact

    ring = {"center_xy": [0, 0], "top_z": 0.25, "base_z": 0.2,
            "radius_m": 0.05, "observed_y_m": [0.066, 0.063]}
    start = dict(step=2, outcome="completed", camera="birdview", center_3d=[0, 0, 0.21],
                 recessed_ring=ring)
    wider = {**start, "recessed_ring": {**ring, "observed_y_m": [0.063, 0.09]}}

    def check(sample):
        return recessed_contact(start, sample, 0.0, 0.04, 0.5)

    assert check(wider)["contact_xyz"] == [0, 0.030, 0.23]
    assert check(start) is None
    for change in ({"step": 1}, {"center_on_robot": True}, {"camera": "agentview"}, {"recessed_ring": {}}):
        assert check({**wider, **change}) is None
    for change in ({"top_z": 0.26}, {"center_xy": [0.02, 0]}, {"observed_y_m": [0.012, 0.10]},
                   {"observed_y_m": [0.08]}, {"top_z": float("nan")}, {"base_z": None}):
        assert check({**wider, "recessed_ring": {**wider["recessed_ring"], **change}}) is None
    assert recessed_contact(start, wider, None, 0.04, 0.5) is None
    assert recessed_contact(start, wider, 0.0, 0.01, 0.5) is None


def test_repeated_texture_only_adds_a_new_distinct_region():
    import numpy as np

    from driver.grounding import _textured_peer

    frame = np.full((110, 110), 80, dtype=np.uint8)
    known = [(24, 28, 19)]
    assert _textured_peer(frame, known) is None
    rng = np.random.default_rng(1)
    frame[22:35, 18:31] = rng.integers(0, 220, size=(13, 13))
    frame[70:83, 60:73] = rng.integers(0, 220, size=(13, 13))
    assert _textured_peer(frame, known) is None
    frame[70:83, 60:73] = frame[22:35, 18:31] + 20
    peer = _textured_peer(frame, known)
    assert peer == (66, 76, 19)
    assert _textured_peer(frame, known + [peer]) is None


def test_repeated_texture_accepts_small_changes_but_not_a_smooth_lookalike():
    import numpy as np

    from driver.grounding import _textured_peer

    rng = np.random.default_rng(19)
    x, y = np.mgrid[-6:7, -6:7]
    surface = 120 + 35*np.sign(x + y*0.35) + 30*np.sign(y - 2)
    frame = np.full((100, 100), 120, dtype=np.uint8)
    for r, c in ((22, 18), (70, 60)):
        frame[r:r+13, c:c+13] = np.clip(surface + rng.normal(0, 42, (13, 13)), 0, 255)
    known = [(24, 28, 19)]
    assert _textured_peer(frame, known) == (66, 76, 19)
    frame[70:83, 60:73] = surface
    assert _textured_peer(frame, known) is None


def test_survey_requires_another_patch_like_the_one_partially_obscured():
    import base64
    import io

    import numpy as np
    from PIL import Image

    from driver.grounding import has_textured_peer

    frame = np.full((256, 256), 80, dtype=np.uint8)
    frame[22:35, 18:31] = np.random.default_rng(1).integers(0, 220, size=(13, 13))
    box = dict(x0=14, x1=34, y0=18, y1=38)

    def encode():
        buff = io.BytesIO()
        Image.fromarray(frame).save(buff, format="PNG")
        return base64.b64encode(buff.getvalue()).decode()

    assert not has_textured_peer(None, box)
    assert not has_textured_peer(encode(), box)
    frame[70:83, 60:73] = frame[22:35, 18:31] + 20
    assert has_textured_peer(encode(), box)
    # A match elsewhere in the image should never move the arm for an unrelated region.
    assert not has_textured_peer(encode(), dict(x0=90, x1=110, y0=50, y1=70))


def test_clear_partial_arm_occlusion_in_the_direction_away_from_the_measured_surface():
    from driver.grounding import edge_survey_direction

    sample = dict(step=8, center_3d=[0.2, 0.25, 0.04], closest_on_robot=True, center_on_robot=False,
                  camera="birdview", outcome="completed")
    assert edge_survey_direction(sample, [0, 0.07, 0.4], 0, 8) == "-Y"
    assert edge_survey_direction(sample, [0, 0.35, 0.4], 0, 8) == "+Y"
    for change in (dict(step=7), dict(camera="other"), dict(outcome="partial"), dict(center_on_robot=True),
                   dict(closest_on_robot=False), dict(center_3d=[0.24, 0, 0]), dict(center_3d=[0, 0, 0.6])):
        assert edge_survey_direction(dict(sample, **change), [0, 0.07, 0.4], 0, 8) is None
    assert edge_survey_direction(sample, None, 0, 8) is None
    assert edge_survey_direction(sample, [0, 0, 0.4], None, 8) is None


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


@pytest.mark.parametrize("dx,dy", [(20, 0), (0, 20), (16, 12), (-12, 16), (14, -14), (-16, -12)])
def test_separate_touching_outlines_in_any_direction(dx, dy):
    import numpy as np

    from driver.grounding import _split_outline

    y, x = np.indices((80, 80))
    center = (40, 40)
    adjacent = (40+dx, 40+dy)
    outer = (x-center[0])**2 + (y-center[1])**2
    other = (x-adjacent[0])**2 + (y-adjacent[1])**2
    # Contrast a hollow outline with a solid patch so density cannot pick the cut.
    mask = ((outer <= 100) & (outer >= 64)) | (other <= 100)
    pieces = _split_outline(*np.nonzero(mask))
    assert len(pieces) == 2
    for point in (center, adjacent):
        assert min(np.linalg.norm(np.subtract(p[1:3], point)) for p in pieces) < 2


def test_one_elongated_outline_and_a_small_protrusion_are_not_two_objects():
    import numpy as np

    from driver.grounding import _split_outline

    y, x = np.indices((64, 64)) - 32
    radius = (x + y)**2 / 800 + (x - y)**2 / 128
    for mask in ((radius < 1) & (radius > 0.73),
                 ((abs(x) <= 18) & (abs(y) <= 8)) | ((x-19)**2 + y**2 < 9)):
        assert not _split_outline(*np.nonzero(mask))


async def test_lower_carry_requires_coverage_and_clearance_over_the_whole_route(monkeypatch):
    import base64
    import io

    from PIL import Image

    buf = io.BytesIO()
    Image.new("RGB", (256, 256)).save(buf, format="PNG")
    ctx = driver._DriverContext(None, [], lambda _: None, current_floor_z=0)
    ctx.grounding.images["birdview"] = base64.b64encode(buf.getvalue()).decode()
    pose = dict(pos=[0, 0, 1], quat_wxyz=[1, 0, 0, 0], fovy_deg=90)
    ctx.grounding.cache["birdview", "source"] = {"camera_pose": pose}
    obj = dict(raised_ring={"center_xy": [-0.1, -0.10], "radius_m": 0.04},
               geom_hint={"height_span_m": 0.05})
    goal = {"center_3d": [0.1, 0.1, 0.01]}
    sample = {"closest_3d": [0, 0, 0.06]}
    queries = []

    async def check(ctx, camera, box):
        assert camera == "birdview"
        assert all(0 <= box[key+"1"]-box[key+"0"] < 32 for key in "xy")
        queries.append(box)
        return sample if len(queries) % 2 == 0 else {"closest_3d": [0, 0, 0.05]}

    monkeypatch.setattr(driver, "_depth_sample", check)
    ctx.recovery.depth_left = 4
    assert not await driver._low_route(ctx, obj, goal)
    ctx.recovery.depth_left = 5
    assert not await driver._low_route(ctx, obj, {"center_3d": [2, 1, 0]})
    assert not queries
    assert await driver._low_route(ctx, obj, goal)
    assert len(queries) == 2
    assert queries[0]["x0"] < queries[1]["x0"] < queries[0]["x1"]
    assert queries[0]["y1"] > queries[1]["y1"] > queries[0]["y0"]
    for invalid in ({"closest_3d": [0, 0, 0.09]}, {"closest_3d": [0, 0, 0.04], "closest_on_robot": True}, {}):
        sample = invalid
        assert not await driver._low_route(ctx, obj, goal)
    pose["quat_wxyz"] = [0.8, 0.6, 0, 0]
    assert not await driver._low_route(ctx, obj, goal)
    assert len(queries) == 8


@pytest.mark.parametrize("dx,dy", [(16, 12), (14, 14), (18, 9)])
def test_split_depth_windows_stay_on_their_own_side(dx, dy):
    import base64
    import io
    import math

    from PIL import Image, ImageDraw

    img = Image.new("RGB", (256, 256), "gray")
    draw = ImageDraw.Draw(img)
    centers = [(128, 128), (128+dx, 128+dy)]
    for (x, y), fill in zip(centers, ("black", "white"), strict=True):
        draw.ellipse((x-10, y-10, x+10, y+10), fill=fill)
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    boxes, _ = driver.visual_index(base64.b64encode(buf.getvalue()).decode())
    for i, box in enumerate(boxes.values()):
        for x in (box["x0"], box["x1"]):
            for y in (box["y0"], box["y1"]):
                assert math.dist((x, y), centers[i]) <= math.dist((x, y), centers[1-i])
    assert len(boxes) == 2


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


def test_support_detail_preserves_full_front_view_and_shows_below_the_aim():
    import base64
    import io

    from PIL import Image

    from driver.grounding import front_context

    rgb = Image.new("RGB", (256, 256), "red")
    rgb.paste("blue", (100, 158, 156, 169))
    buf = io.BytesIO()
    rgb.save(buf, "PNG")
    frame = base64.b64encode(buf.getvalue())
    assert front_context(frame, {}) == frame
    rendered = front_context(frame, {"L": (128, 128), "M": (254, 248)})
    sheet = Image.open(io.BytesIO(base64.b64decode(rendered)))
    assert sheet.crop((0, 0, 256, 256)).tobytes() == rgb.tobytes()
    assert sheet.getpixel((42, 351)) == (0, 0, 255)
    assert sheet.getpixel((162, 351)) == (0, 0, 0)


def test_context_centers_use_only_live_unobstructed_measurements():
    ctx = driver._DriverContext(None, [], lambda _: None)
    ctx.grounding.step = 7
    for i, (letter, sample) in enumerate(zip("PKYAT", (
        patch(0.1), dict(patch(0.2), center_on_robot=True), dict(patch(0.3), step=5),
        dict(patch(0.4), closest_on_robot=True), dict(patch(0.5), center_3d=[1, 2, float("inf")]),
    ), strict=True)):
        region = {"x0": i, "x1": i+1, "y0": 0, "y1": 2}
        ctx.visual_regions[letter] = region
        ctx.measured_candidates[letter] = {"shape": "raised ring"}
        ctx.grounding.cache[("birdview", json.dumps(region, sort_keys=True))] = sample
    assert driver._context_centers(ctx) == {"P": [0.1, 0, 0.4]}
    ctx.grounding.step = 8
    assert not driver._context_centers(ctx)


def test_operating_floor_feedback_is_per_arm_and_never_imputed():
    ground = Grounding()
    arms = {"left": dict(ee_pos=[0, 0, 0.12], ee_z_above_floor_m=0.155),
            "right": dict(ee_pos=[0, 0, 0.2], ee_z_above_floor_m=0.235),
            "missing": dict(ee_pos=[0, 0, 0.2]),
            "invalid": dict(ee_pos=[0, 0, 0.1], ee_z_above_floor_m=float("inf"))}
    ground.snapshot({"step": 7, "proprio": {"arms": arms}}, {})
    assert set(ground.heights) == {"left", "right"}
    assert ground.heights["left"]["floor_z_world_m"] == ground.heights["right"]["floor_z_world_m"] == -0.035
    assert ground.heights["right"]["ee_z_above_floor_m"] == 0.235
    ground.snapshot({"step": 8}, {}, moved=True)
    assert not ground.heights


def test_local_rim_requires_a_depression_near_the_requested_aim_on_a_raised_base():
    from driver.grounding import local_rim

    ring = dict(center_xy=[0, 0], radius_m=0.05, top_z=0.24)
    sample = dict(center_3d=[0.01, 0.02, 0.20], closest_3d=[0.05, 0, 0.24], full_min_z=0.19,
                  raised_ring=ring)
    for change in (dict(full_min_z=0.0), dict(full_min_z=0.05), dict(center_on_robot=True),
                   dict(center_3d=[0.05, 0, 0.20]), dict(center_3d=[0, 0, 0.24]),
                   dict(raised_ring=None), dict(closest_3d=[0, 0, 0.28])):
        assert not local_rim({**sample, **change}, 0)
    assert local_rim(sample, 0)
    assert not local_rim(sample, None)


def test_stack_recheck_keeps_aim_and_rejects_unrelated_depth_windows():
    from driver.grounding import inset_patches, matching_rims

    ring = dict(center_xy=[0, 0], radius_m=0.05, top_z=0.24)
    sample = dict(step=43, camera="birdview", center_3d=[0.01, 0.02, 0.20],
                  closest_3d=[0.05, 0, 0.24], full_min_z=0.19, raised_ring=ring)
    full = dict(sample, full_min_z=0, raised_ring=None)
    assert matching_rims(full, sample, sample, 0)
    for change in (dict(camera="side"), dict(step=42), dict(center_on_robot=True),
                   dict(raised_ring=dict(ring, radius_m=0.03)),
                   dict(raised_ring=dict(ring, center_xy=[0.02, 0.02]))):
        assert not matching_rims(full, sample, {**sample, **change}, 0)
    assert not matching_rims(dict(full, center_3d=[0, 0.08, 0.2]), sample, sample, 0)
    boxes = inset_patches(dict(x0=10, x1=40, y0=20, y1=50))
    assert boxes[0] != boxes[1]
    assert all(b["x0"]+b["x1"] == 50 and b["y0"]+b["y1"] == 70 for b in boxes)
    assert not inset_patches(dict(x0=10, x1=18, y0=20, y1=28))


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
