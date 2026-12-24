import asyncio
import base64
import json
import time
from types import SimpleNamespace

import pytest

from driver import adaptive, agent, coordinated
from recorded_data import campaigns

pytestmark = pytest.mark.unit


def test_current_command_is_user_content_and_correction_retains_reference_only():
    prior = "Move the cup next to the bowl."
    current = "Actually, leave it still and tell me where it is."
    assert agent.command_message(current) == {"role": "user", "content": current}
    message = agent.command_message(current, prior)
    assert message["role"] == "user"
    assert json.loads(message["content"]) == {
        "prior_request_for_reference_only": prior, "current_request": current}
    assert current not in agent.prompt({"arm": {}})


def test_partial_reach_requires_fresh_contact_free_progress():
    evidence = dict(contact_parts_during_action=[], touching=[])
    ctx = SimpleNamespace(adaptive=SimpleNamespace(agent_led=True), holding_likely=False,
                          grounding=SimpleNamespace(step=8),
                          last_act_observation={"step": 8, "proprio": evidence})

    def partial(x=.03):
        error = adaptive.grip_interruption(ctx, [0,0,0], [x,0,0], [.1,0,0], .49, .03)
        return isinstance(error, adaptive.PartialReach)

    assert partial() and not partial(-.01) and not partial(.001)
    ctx.holding_likely = True
    assert not partial()
    ctx.holding_likely = False
    ctx.last_act_observation["step"] = 7
    assert not partial()
    ctx.last_act_observation["step"] = 8
    evidence["contact_parts_during_action"] = ["finger"]
    assert not partial()
    del evidence["contact_parts_during_action"]
    assert not partial()


def test_rejection_memory_survives_inspection_but_expires_after_motion():
    state = adaptive.State(time.monotonic()+20, agent_led=True, generation=1)
    history = [{"role": "system", "content": "task"}]
    state.rejected_requests.append("measured travel exceeds local limit")
    state.refresh(SimpleNamespace(generation=1))
    assert "measured travel" in agent.recovery_context(history, state)[1]["content"]
    state.refresh(SimpleNamespace(generation=2))
    assert agent.recovery_context(history, state) is history


def test_recovery_context_is_transient_and_only_follows_rejection():
    history = [{"role": "user", "content": "Original request"}]
    state = SimpleNamespace(failures=2, last_correction="No clear route. occluded path")
    updated = agent.recovery_context(history, state)
    assert len(history) == 1 and "waypoint" in updated[-1]["content"]
    state.last_correction = "No feasible grasp"
    assert "operate" in agent.recovery_context(history, state)[-1]["content"]
    state.failures = 0
    assert agent.recovery_context(history, state) is history


def test_rejection_is_local_to_geometry_grasp_and_generation():
    ctx = SimpleNamespace(adaptive=SimpleNamespace(agent_led=True, pick="top_rim"),
                          grounding=SimpleNamespace(generation=1), visual_regions={"SOURCE": {"x0": 1}})
    keys = [agent.contact_key(ctx, "SOURCE")]
    ctx.adaptive.pick = "top"
    keys.append(agent.contact_key(ctx, "SOURCE"))
    ctx.visual_regions["SOURCE"]["x0"] += 1
    keys.append(agent.contact_key(ctx, "SOURCE"))
    ctx.grounding.generation += 1
    keys.append(agent.contact_key(ctx, "SOURCE"))
    assert len(set(keys)) == 4


@pytest.mark.parametrize("issue", ["fresh", "cached", "sparse", "stale", "blocked", "rejected"])
def test_measurement_progress_is_bounded(issue):
    import json

    policy = adaptive.State(time.monotonic()+30, agent_led=True)
    policy.failures = 2
    policy.proposals.add("attempt")
    if issue == "blocked":
        policy.monitor.blocked = "slipped"
    args = dict(camera="cam", window=[2, 4, 6, 8])
    key = "cam", json.dumps(dict(x0=2, x1=6, y0=4, y1=8), sort_keys=True)
    data = dict(step=4 if issue == "stale" else 5,
                outcome="rejected" if issue == "rejected" else "completed")
    ctx = SimpleNamespace(adaptive=policy, grounding=SimpleNamespace(step=5, generation=2, cache={key: data}))
    result = dict(visibility="sparse" if issue == "sparse" else "measured")
    prior = {key} if issue == "cached" else set()
    assert agent.measurement_progress(ctx, args, result, prior) == (issue == "fresh")
    assert not agent.measurement_progress(ctx, {"windows": [args]}, {"evidence": [result]}, prior)
    assert policy.failures == (1 if issue == "fresh" else 2)
    assert "attempt" in policy.proposals


def test_height_feedback_is_local_fresh_and_strips_private_fields():
    import json

    box = dict(x0=1, x1=14, y0=2, y1=15)
    data = dict(step=5, outcome="completed", points=[
        dict(u=3, v=6, xyz=[.3, .4, .125], geom="hidden"),
        dict(u=24, v=6, xyz=[0, 0, .05]), dict(u=2, v=5, xyz=[0, 0, float("nan")])])
    ground = SimpleNamespace(step=5, cache={("cam", json.dumps(box, sort_keys=True)): data})
    info = agent.window_heights(ground, "cam", box)
    assert info["pixel_xy_world_z_m"] == [[3, 6, .125]]
    assert "hidden" not in str(info)
    for change in ({"step": 4}, {"outcome": "rejected"}, {"center_on_robot": True},
                   {"closest_on_robot": True}, {"points": None}):
        key, = ground.cache
        ground.cache[key] = dict(data, **change)
        assert agent.window_heights(ground, "cam", box) is None


def test_changed_source_requires_current_explicit_review():
    state = adaptive.State(time.monotonic()+30, agent_led=True)
    size = (256, 256)
    args = dict(frame=0, source=[10, 20, 16, 26], destination=[58, 64, 72, 77],
                grasp="top", support="surface")
    agent.checked_windows(state, args, size)
    agent.checked_windows(state, dict(args, source=[11, 21, 17, 27]), size)
    changed = dict(args, source=[90, 110, 100, 120])
    with pytest.raises(adaptive.Interrupted, match="does not match"):
        agent.checked_windows(state, dict(changed, confirm_change=True), size)
    with pytest.raises(adaptive.Interrupted, match="Source changed"):
        agent.checked_windows(state, changed, size)
    base = agent.tools([adaptive.schema(k, "", {}) for k in ("act", "read_depth")], {"robot0": {}})
    revised = agent.available_tools(base, 10, pending_source=state.pending_source)
    assert "confirm_change" in str(revised) and "confirm_change" not in str(base)
    for override in (dict(source=[88, 110, 99, 120]), dict(confirm_change=1)):
        with pytest.raises(adaptive.Interrupted):
            agent.checked_windows(state, {**changed, "confirm_change": True, **override}, size)
    state.frame += 1
    with pytest.raises(adaptive.Interrupted):
        agent.checked_windows(state, dict(changed, frame=1, confirm_change=True), size)
    with pytest.raises(adaptive.Interrupted, match="Source changed"):
        agent.checked_windows(state, dict(changed, frame=1), size)
    result = agent.checked_windows(state, dict(changed, frame=1, confirm_change=True), size)
    assert result["SOURCE"]["x0"] == 90 and state.pending_source is None


def test_model_observation_preserves_both_camera_origins():
    import io

    from PIL import Image

    inputs = {}
    for i, name in enumerate(("birdview", "a_eye_in_hand")):
        buf = io.BytesIO()
        panel = Image.new("RGB", (256, 192), (100*i, 10, 20))
        panel.putpixel((70, 40), (4, 5, 6))
        panel.save(buf, format="PNG")
        inputs[name] = base64.b64encode(buf.getvalue()).decode()
    ground = SimpleNamespace(images=inputs, generation=1, limits={"a": {}})
    ctx = SimpleNamespace(grounding=ground, adaptive=adaptive.State(time.monotonic()+30, agent_led=True),
                          recovery=SimpleNamespace(remaining=40, depth_left=24))
    parts = agent.observation(ctx, {"proprio": {}}, inputs)
    pair = parts[-1]["image_url"]["url"].split(",")[1]
    image = coordinated._rgb(pair)
    assert image.size == (512, 192)
    for x, encoded in zip((0, 256), inputs.values(), strict=True):
        assert image.crop((x, 0, x+256, 192)).tobytes() == coordinated._rgb(encoded).tobytes()


def test_budget_notice_is_metered_and_does_not_replace_the_last_reply():
    from driver.llm_agent import _decision_budget, _prompt_reserve

    messages = [{"role": "user", "content": "original command"}]
    reserve = _prompt_reserve(messages, [])
    for turns, room in ((2, 2000), (4, 600), (4, 20000), (4, -1)):
        assert _decision_budget(messages, [], "", reserve, reserve+room, 10000, turns) == (messages, reserve)
    updated, total = _decision_budget(messages, [], "", reserve, reserve+3500, 10000, 4)
    assert len(messages) == 1 and updated[0] == messages[0]
    assert "2500 per turn" in updated[-1]["content"]
    assert total == _prompt_reserve(updated, []) > reserve


def test_relocate_needs_a_free_top_down_hand():
    menu = [adaptive.schema(k, "", {}) for k in ("act", "position", "operate", "relocate")]
    assert agent.available_tools(menu, 10, tilt_deg=15) is menu
    for state in ({"holding": True}, {"tilt_deg": 15.1}):
        assert agent.available_tools(menu, 10, **state) == menu[:-1]


def test_initial_view_shift_disappears_after_motion():
    menu = [adaptive.schema(k, "", {}) for k in ("act", "position", "clear_view")]
    assert agent.available_tools(menu, 20, actions=0) is menu
    assert agent.available_tools(menu, 20, actions=1) == menu[:2]


def test_compact_views_preserves_current_pixels_and_history():
    from driver.llm_agent import _prompt_reserve

    png = campaigns() / "53/blocked.png"
    data = base64.b64encode(png.read_bytes()).decode()
    parts = [{"type": "text", "text": "Current frame 1."}]
    for name in ("top", "wrist"):
        parts.extend([{"type": "text", "text": "camera: "+name},
                      {"type": "image_url", "image_url": {"url": "data:image/png;base64,"+data}}])
    original = [{"role": "user", "content": parts}]
    packed = agent.compact_views(original)
    assert _prompt_reserve(packed, []) < _prompt_reserve(original, [])
    assert len(parts) == 5 and packed[0]["content"][0] == parts[0]
    im = coordinated._rgb(packed[0]["content"][-1]["image_url"]["url"].split(",")[1])
    assert im.tobytes() == coordinated._rgb(data).tobytes()*2


def test_compact_views_fits_wrist_pair_and_two_overviews():
    import io

    from PIL import Image

    images = {}
    for i, name in enumerate(("agentview", "birdview", "a_eye_in_hand", "b_eye_in_hand")):
        buf = io.BytesIO()
        Image.new("RGB", (512, 512), (i, 0, 0)).save(buf, "PNG")
        images[name] = base64.b64encode(buf.getvalue()).decode()
    parts = []
    for label, encoded in agent._views(images):
        parts.extend([{"type": "text", "text": "camera: " + label},
                      {"type": "image_url", "image_url": {"url": "data:image/png;base64," + encoded}}])
    packed = agent.compact_views([{"role": "user", "content": parts}])[0]["content"]
    assert len(packed) == 2 and "columns 512-1023: camera: birdview" in packed[0]["text"]
    grid = coordinated._rgb(packed[1]["image_url"]["url"].split(",")[1])
    assert grid.size == (1024, 1024)
    assert [grid.getpixel((x, y))[0] for y in (0, 1023) for x in (0, 1023)] == [2, 3, 0, 1]


def test_mixed_depth_requires_a_near_non_robot_surface():
    sample = {"center_3d": [0, 0, .88], "closest_3d": [0, 0, 1.06]}
    assert agent.mixed_wrist_depth(sample, [0, 0, 1])
    assert not agent.mixed_wrist_depth(sample, [0, 0, .95])
    assert not agent.mixed_wrist_depth(sample, [0, 0, 1.2])
    assert not agent.mixed_wrist_depth({**sample, "closest_on_robot": True}, [0, 0, 1])


def test_monitored_load_menu_tracks_redirect_and_motion_preconditions():
    names = ("act", "observe", "read_depth", "finish", "check_reachability")
    menu = agent.tools([adaptive.schema(k, "", {}) for k in names], {"a": {}, "b": {}})
    monitor = SimpleNamespace(loads={}, blocked=None)

    def offered(depth=1):
        return {t["function"]["name"] for t in agent.available_tools(menu, depth, monitor)}

    assert "place_held" not in offered()
    assert {"servo_pose", "operate"} <= offered()
    monitor.loads["a"] = object()
    assert not offered() & {"place_held", "operate", "servo_pose", "clear_view", "press_at"}
    assert {"act", "observe", "finish", "check_reachability"} <= offered()
    for monitor.blocked in ("destination moved", "destination visibility lost"):
        assert "place_held" in offered()
        assert "place_held" not in offered(0)
    monitor.loads.clear()
    assert "place_held" not in offered()
    monitor.blocked = None
    assert "servo_pose" in offered()


def test_depth_exhaustion_keeps_non_depth_controls_and_does_not_mutate_menu():
    names = ("observe", "act", "finish", "read_depth", "check_reachability")
    menu = agent.tools([adaptive.schema(k, "", {}) for k in names], {"robot0": {}})
    remaining = {t["function"]["name"] for t in agent.available_tools(menu, 0)}
    assert {"act", "finish", "observe", "check_reachability", "operate", "position"} <= remaining
    assert not remaining & {"plan_motion", "read_depth", "relocate", "inspect_patch", "press_at",
                            "push_at", "measure_windows"}
    assert agent.available_tools(menu, 1) is menu and len(menu) > len(remaining)


def test_tools_preserve_direct_control():
    base = [adaptive.schema(k, "", {}) for k in ("observe", "act", "finish", "read_depth", "transfer")]
    names = {t["function"]["name"] for t in agent.tools(base, {"robot0": {}})}
    assert names == {"act", "observe", "finish", "read_depth", "position", "push_at", "press_at",
                     "relocate", "clear_view", "inspect_patch", "operate", "measure_windows"}
    dual = agent.tools(base, {"robot0": {}, "robot1": {}})
    assert not {"relocate", "clear_view"} & {t["function"]["name"] for t in dual}
    assert agent.tools([], {}) == []


def test_optional_tracking_filters_wrap_area_and_camera(monkeypatch):
    ctx = SimpleNamespace(grounding=SimpleNamespace(images={"front": "rgb", "side": "other"}))
    monkeypatch.setattr(coordinated, "_rgb", lambda image: image)
    monkeypatch.setattr(coordinated, "regions", lambda camera, image: [
        coordinated.Region(camera, (2, 4, 30, 25), hue) for hue in (255, 2, 70)])
    args = dict(frame=1, cameras=["front"], hue_ranges=[[350, 10]], area_px=[700, 800])
    assert set(agent.track_patches(ctx, args)) == {"A", "B"}
    assert all(r.camera == "front" for r in ctx.paired_regions.values())
    assert not agent.track_patches(ctx, dict(args, area_px=[100, 400]))
    assert not ctx.paired_regions
    for patch in (dict(hue_ranges=[[0, 360]]), dict(cameras=["unknown"]), dict(area_px=[1, False])):
        with pytest.raises(adaptive.Interrupted):
            agent.track_patches(ctx, dict(args, **patch))


def test_relocate_requires_explicit_in_frame_windows():
    args = dict(frame=1, source=[0, 0, 10, 10], destination=[24, 30, 50, 48],
                grasp="rim", support="surface")
    assert agent.windows(args, (64, 56))["SOURCE"] == dict(x0=0, y0=0, x1=10, y1=10)
    for invalid in (dict(source=args["destination"]), dict(destination=[0, 0, 64, 20]),
                    dict(source=[10, 2, 2, 8]), dict(grasp="auto"), dict(support="basket")):
        with pytest.raises(adaptive.Interrupted):
            agent.windows({**args, **invalid}, (64, 56))


def test_inner_window_requires_consistent_measurement():
    box = agent.inner_window(dict(x0=132, y0=128, x1=145, y1=144))
    assert box == dict(x0=134, y0=132, x1=142, y1=140)
    assert agent.inner_window(box) is None
    old = dict(center_3d=[0, 0, 0.12])
    new = dict(center_3d=[0.002, 0, 0.12], outcome="completed", surface={"state": "measured"})
    assert agent.consistent_center(old, new)
    assert not agent.same_aim(old, {**new, "center_3d": [0.01, 0, .12]})
    assert not agent.same_aim(old, {**new, "closest_on_robot": True})
    for patch in (dict(center_3d=[0, 0, .13]), dict(closest_on_robot=True),
                  dict(warning="clipped_edge_box"), dict(surface={})):
        assert not agent.consistent_center(old, {**new, **patch})


def test_support_strips_preserve_aim():
    box = dict(x0=4, y0=6, x1=12, y1=10)
    outer = dict(x0=0, y0=0, x1=16, y1=16)
    assert list(agent.support_strips(box, outer)) == [
        dict(box, y0=0, y1=16), dict(box, x0=0, x1=16)]
    assert not list(agent.support_strips(outer, outer))


def test_rejected_line_reports_other_rgb_views_and_measured_heights():
    png = campaigns() / "53/blocked.png"
    data = base64.b64encode(png.read_bytes()).decode()
    edge = agent.contact_view.Edge("top", (12, 11), (0, 6))
    patches = [dict(center_3d=[0, 0, z]) for z in (0.12, 0.16, 0.17)]
    text = agent.line_feedback({"top": data, "side": data, "side_depth": data}, edge, patches)
    assert "side" in text and "side_depth" not in text and "[0.12, 0.16, 0.17]" in text
    assert "Other RGB" not in agent.line_feedback({"top": data}, edge, patches)


def test_raw_observation_and_invalid_points():
    png = campaigns() / "53/blocked.png"
    encoded = base64.b64encode(png.read_bytes()).decode()
    ground = SimpleNamespace(images={"front": encoded}, generation=1, limits={"a": {}})
    state = adaptive.State(time.monotonic()+30, agent_led=True)
    ctx = SimpleNamespace(grounding=ground, adaptive=state, holding_likely=False,
                          recovery=SimpleNamespace(remaining=40, depth_left=24))
    content = agent.observation(ctx, {"proprio": {}}, ground.images)
    assert content[-1]["image_url"]["url"] == "data:image/png;base64,"+encoded
    assert not state.contacts and not state.menu
    (label, pair), = agent._views({"b_eye_in_hand": encoded, "a_eye_in_hand": encoded})
    assert "left panel a_eye_in_hand" in label
    original = coordinated._rgb(encoded)
    combined = coordinated._rgb(pair)
    w, h = original.size
    assert combined.size == (2*w, h)
    assert combined.crop((w, 0, 2*w, h)).tobytes() == original.tobytes()
    (label, _), = agent._views({"birdview": encoded, "a_eye_in_hand": encoded})
    assert "left panel birdview, right panel a_eye_in_hand" in label
    for point in ([True, 250], [999, 0], [100, -1], [1], [1.1, 80]):
        args = dict(frame=1, camera="front", arm="a", pixel=point, along=[0, 10], toward="left")
        with pytest.raises(adaptive.Interrupted):
            asyncio.run(agent.contact(ctx, "push_at", args, None, None))

@pytest.mark.parametrize("arms", [("robot0",), ("left", "right")])
def test_atomic_ablation_has_no_workflows(arms):
    base = [adaptive.schema(k, "", {}) for k in
            ("act", "finish", "observe", "read_depth", "check_reachability", "relocate")]
    schemas = agent.atomic_tools(base, arms)
    names = {s["function"]["name"] for s in schemas}
    assert {"position", "operate", "act", "finish", "measure_windows"} <= names
    assert names <= agent.ATOMIC_TOOLS
    for name in ("manipulate", "relocate", "clear_view", "place_held", "press_at", "push_at", "servo_path"):
        assert name not in json.dumps(schemas)
    raw = agent.atomic_prompt(arms, "raw")
    assert agent.atomic_prompt(arms, "principles").startswith(raw + " ")
    policy = adaptive.State(time.monotonic()+20, agent_led=True, atomic=True)
    policy.last_correction = "grasp failed"
    context = agent.recovery_context([], policy)
    assert "grasp failed" in str(context) and "Inspect a different" not in str(context)


def test_late_atomic_request_preserves_command_frame_and_latest_exchange():
    from driver.llm_agent import _fit_atomic_history, _prompt_reserve

    system = {"role": "system", "content": "safety"}
    command = agent.command_message("move it", "the object")
    frame = {"role": "user", "content": [{"type": "text", "text": "Current frame 7"}]}
    error = {"role": "user", "content": "blocked"}
    old = [{"role": "assistant", "tool_calls": [{"id": "a"}, {"id": "b"}]},
           {"role": "tool", "tool_call_id": "a", "content": "a"*500},
           {"role": "tool", "tool_call_id": "b", "content": "b"*500}]
    latest = [{"role": "assistant", "tool_calls": [{"id": "c"}]},
              {"role": "tool", "tool_call_id": "c", "content": "no contact"}]
    full = [system, command, *old, frame, *latest, error]
    keep = [system, command, frame, *latest, error]
    reserve = _prompt_reserve(full, [])
    reduced = _prompt_reserve(keep, [])
    assert _fit_atomic_history(full, [], "", reserve, reduced+512) == (keep, reduced)
    for remaining in (reserve+512, reduced+511):
        assert _fit_atomic_history(full, [], "", reserve, remaining) == (full, reserve)
    assert full[2:5] == old


def test_compact_results_keeps_changes_and_original_record():
    state = {"positions": {"left": [1, 2, 3]}, "effects": {"contact": True}, "remaining": 8}
    event = dict(state, type="adaptive_event", skill="position", frame=4, stage="blocked")
    old = dict(event, effects={"contact": False}, remaining=9)
    messages = [{"role": "tool", "tool_call_id": str(i), "content": json.dumps(v)}
                for i, v in enumerate([old, event, event])]
    messages.extend([{"role": "user", "content": [{"type": "image_url"}]},
                     {"role": "tool", "content": "{incomplete"}])
    before = json.dumps(messages)
    result = agent.compact_results(messages)
    first, second, last = [json.loads(m["content"]) for m in result[:3]]
    assert first["effects"] == old["effects"] and first["remaining"] == 9
    assert second == {"frame": 4, "stage": "blocked"}
    assert last == dict(state, frame=4, stage="blocked")
    assert result[3:] == messages[3:] and json.dumps(messages) == before
    assert len(json.dumps(result)) < len(before)


def test_named_points_expire_after_motion_and_do_not_select_targets():
    policy = adaptive.State(time.monotonic()+30, agent_led=True, atomic=True)
    ground = SimpleNamespace(generation=1)
    policy.refresh(ground)
    region = dict(x0=6, x1=7, y0=1, y1=4)
    for name in "abcde":
        agent.remember_point(policy, name, "front", region, {"world_xyz_m": [.2, .3, .4]})

    def memory():
        message, = agent.recovery_context([], policy)
        return json.loads(message["content"].removeprefix("Controller data "))["measured_points"]

    assert list(memory()) == list("bcde")
    assert not memory()["b"]["stale"]
    ground.generation += 1
    policy.refresh(ground)
    assert memory()["b"]["stale"] and memory()["b"]["frame"] == 1
    agent.remember_point(policy, "b", "front", region, {"world_xyz_m": None})
    assert "b" not in memory()
    assert policy.pick is None and policy.place is None
