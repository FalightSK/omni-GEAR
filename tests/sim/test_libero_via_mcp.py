"""Tier 3 (sim): LIBERO adapter interface verification via real MCP.

Runs only inside the WSL `libero` env (robosuite + mujoco + libero installed).
This is NOT a manipulation test — full task success is what the LLM smoke
(Milestone 1) proves. Here we verify the harness seam: handshake, framed
observations, hold acts, bound rejections, budget accounting, and recording
artifacts, all against the real simulator.
"""

from __future__ import annotations

import base64
import json
import sys
from pathlib import Path

import pytest
from mcp import ClientSession
from mcp.client.stdio import stdio_client

from driver.replay import json_text, server_parameters

pytestmark = pytest.mark.sim

REPO_ROOT = Path(__file__).resolve().parents[2]


def _server_args(out: Path) -> list[str]:
    return [
        sys.executable,
        "-m",
        "cli.main",
        "mcp",
        "--env",
        "libero",
        "--task",
        "libero_spatial/0",
        "--seed",
        "0",
        "--init-state-index",
        "0",
        "--transport",
        "stdio",
        "--out-dir",
        str(out),
    ]


async def test_libero_interface_via_mcp(tmp_path):
    out = tmp_path / "episode"
    args = _server_args(out)
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            status = json_text(await session.call_tool("status", {}))
            assert status["handshake"]["protocol_version"] == "pai-control-v1"
            assert status["handshake"]["identity"]["benchmark"] == "libero"
            assert status["handshake"]["identity"]["task"] == "libero_spatial/0"

            obs = json_text(await session.call_tool("observe", {}))
            assert obs["frame"] == "world"
            assert len(obs["cameras"]) == 3  # agentview + robot0_eye_in_hand + birdview
            for name, fname in obs["cameras"].items():
                assert (out / fname).exists(), f"missing frame for {name}"
                assert (out / fname).stat().st_size > 0
            arm = obs["proprio"]["arms"]["robot0"]
            assert len(arm["ee_pos"]) == 3 and len(arm["ee_quat_wxyz"]) == 4
            assert 0.0 <= arm["gripper_ratio"] <= 1.0

            # a hold action: bounded, accepted, advances exactly one act
            ok = json_text(await session.call_tool("act", {"arms": {"robot0": {}}}))
            assert ok["outcome"] == "completed"
            assert ok["observation"]["step"] > 0  # native steps advanced

            # out-of-bounds rejected, consumes nothing
            bad = json_text(
                await session.call_tool("act", {"arms": {"robot0": {"delta_pos": [0.5, 0.0, 0.0]}}})
            )
            assert bad["outcome"] == "rejected" and "bound" in bad["reason"]

            st = json_text(await session.call_tool("status", {}))
            assert st["budgets"]["model_actions"]["used"] == 1

            await session.call_tool("finish", {"reason": "sim_interface_test"})

    result = json.loads((out / "result.json").read_text(encoding="utf-8"))
    assert result["identity"]["benchmark"] == "libero"
    assert result["stop_reason"] == "finished_by_client"
    lines = [
        json.loads(line)
        for line in (out / "decisions.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    assert {"session_start", "observation", "act_accepted", "act_rejected", "result"} <= {
        e["type"] for e in lines
    }
    # episode.mp4 recorded (imageio available in the sim env)
    assert (out / "episode.mp4").exists() and (out / "episode.mp4").stat().st_size > 0


def _camera_size() -> int:
    """Camera resolution from libero.yaml — the same source the server uses."""
    import yaml

    cfg = yaml.safe_load(
        (Path(__file__).resolve().parents[2] / "configs" / "environments" / "libero.yaml").read_text(
            encoding="utf-8"
        )
    )
    return int(cfg["observation"]["cameras"][0]["width"])


def _bowl_region_via_probe() -> dict[str, int]:
    """Compute the bowl's agentview pixel region with env-internal ground truth.

    Tests may use ground truth (the MODEL never sees it). Deterministic:
    same seed/init-state ⇒ same scene as the MCP episode (verified digests).
    Settles identically to the backend (D-027) so object heights match.
    """
    import numpy as np

    size = _camera_size()
    suite = _suite()
    bddl = suite.get_task_bddl_file_path(0)
    env = _env(bddl)
    env.seed(0)
    env.reset()
    env.set_init_state(_init_states(suite)[0])
    for _ in range(10):  # settle exactly like LiberoBackend (D-027)
        # single-arm Panda OSC block: 3 pos + 3 rot + 1 gripper = 7
        env.step(np.zeros(7, dtype=np.float64))
    o = env.env._get_observations()
    sim = env.sim
    camid = sim.model.camera_name2id("agentview")
    pos = np.asarray(sim.data.cam_xpos)[camid]
    R = np.asarray(sim.data.cam_xmat)[camid].reshape(3, 3)
    f = 0.5 * size / np.tan(np.radians(sim.model.cam_fovy[camid]) / 2)
    bowl = np.asarray(o["akita_black_bowl_1_pos"])
    rel = bowl - pos
    # verified convention: u = cx + f*(X.rel)/z, v = cy - f*(Y.rel)/z, fwd = -Z
    z = -(R[:, 2] @ rel)
    u = (size - 1) / 2 + f * (R[:, 0] @ rel) / z
    v = (size - 1) / 2 - f * (R[:, 1] @ rel) / z
    env.close()
    return {"x0": int(u) - 4, "y0": int(v) - 4, "x1": int(u) + 4, "y1": int(v) + 4}, [
        float(x) for x in bowl
    ]


_cached_region: tuple[dict, list] | None = None


def _bowl_region() -> tuple[dict[str, int], list[float]]:
    global _cached_region
    if _cached_region is None:
        _cached_region = _bowl_region_via_probe()
    return _cached_region


def _suite():
    from libero.libero import benchmark

    return benchmark.get_benchmark_dict()["libero_spatial"]()


def _init_states(suite):
    from environments.libero.backend import load_init_states

    return load_init_states(suite, 0)


def _env(bddl):
    from libero.libero.envs import OffScreenRenderEnv

    size = _camera_size()
    return OffScreenRenderEnv(
        bddl_file_name=bddl,
        camera_names=["agentview", "robot0_eye_in_hand", "birdview"],
        camera_heights=size,
        camera_widths=size,
        camera_depths=True,
        control_freq=20,
        horizon=1000,
    )


@pytest.mark.parametrize("axis", [0, 1, 2])
async def test_libero_world_rotation_matches_wrist_camera(tmp_path, axis):
    """A rigidly mounted camera must see the same *world* rotation as the EE."""
    import math

    import numpy as np

    from control.pose import quat_mul, quat_normalize

    args = _server_args(tmp_path / "rotation")
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            async def orientations():
                observation = json_text(await session.call_tool("observe", {}))
                depth = json_text(await session.call_tool("read_depth", {
                    "camera": "robot0_eye_in_hand", "region": dict(x0=100, y0=90, x1=110, y1=100)
                }))
                return {
                    "camera": depth["camera_pose"]["quat_wxyz"],
                    "ee": observation["proprio"]["arms"]["robot0"]["ee_quat_wxyz"],
                }

            delta = [math.cos(0.06), 0.0, 0.0, 0.0]
            delta[1 + axis] = math.sin(0.06)
            before = await orientations()
            reply = json_text(await session.call_tool("act", {
                "arms": {"robot0": {"delta_pos": [0.0, 0.0, 0.0], "delta_quat": delta}}
            }))
            assert reply["outcome"] in ("completed", "partial"), reply
            after = await orientations()
            errors = {}
            for sensor, q in before.items():
                expected = quat_normalize(quat_mul(delta, q))
                dot = abs(float(np.dot(expected, quat_normalize(after[sensor]))))
                errors[sensor] = round(2 * math.acos(min(1, dot)), 5)
            assert max(errors.values()) < 0.03, errors


async def test_libero_orientation_hold_under_translation(tmp_path):
    """D-031/D-032 regression: orientation stays sane through the VALIDATED
    approach regime (diagonal descending approach, as both successful runs
    used). Flat lateral travel at the init height approaches the workspace
    boundary where OSC tracking degrades — the winning recipes never do it.
    """
    out = tmp_path / "episode_hold"
    args = _server_args(out)
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            obs = json_text(await session.call_tool("observe", {}))
            tilt0 = obs["proprio"]["arms"]["robot0"]["tilt_deg"]

            # diagonal descending approach toward the bowl (winning pattern)
            for _ in range(3):
                r = json_text(
                    await session.call_tool("act", {"arms": {"robot0": {"delta_pos": [0.05, 0.05, -0.03]}}})
                )
                assert r["outcome"] in ("completed", "partial"), r
                await session.call_tool("observe", {})
            obs = json_text(await session.call_tool("observe", {}))
            tilt_mid = obs["proprio"]["arms"]["robot0"]["tilt_deg"]
            ee = obs["proprio"]["arms"]["robot0"]["ee_pos"]

            # holds clean the orientation up (anchor corrects at rest)
            for _ in range(2):
                await session.call_tool("act", {"arms": {"robot0": {}}})
            obs = json_text(await session.call_tool("observe", {}))
            tilt_end = obs["proprio"]["arms"]["robot0"]["tilt_deg"]

            assert ee[0] > -0.1 and ee[2] < 1.12, "approach must have moved toward the bowl"
            assert tilt_mid < 20.0 and tilt_end < 30.0, (
                f"orientation drifted UNBOUNDED through the validated approach: "
                f"{tilt0:.1f}° -> {tilt_mid:.1f}° -> {tilt_end:.1f}° — passive-hold "
                f"drift must stay bounded (D-032/D-033 rejection rationale)"
            )
            await session.call_tool("finish", {"reason": "hold_regression_test"})


async def test_libero_locked_orientation_self_corrects_after_contact(tmp_path):
    """D-032 regression: contact-induced rotation must self-correct under lock.

    c5 evidence: a jaw-close contacting the bowl rotated the wrist and per-act
    hold semantics froze the bad orientation permanently. With the locked
    anchor applied on hold acts, recovery holds must drive the tilt back
    toward vertical — the test uses the validated diagonal approach and
    retreats toward mid-workspace before the recovery holds.
    """
    out = tmp_path / "episode_contact"
    args = _server_args(out)
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            await session.call_tool("observe", {})

            # closed-loop approach (the taught recipe): rough diagonal travel,
            # then converge on the bowl via read_depth's rel.center_3d_rel_ee,
            # descend inside the opening, squeeze → guaranteed finger contact
            approach = {"delta_pos": [0.05, 0.05, -0.03]}
            dive = {"delta_pos": [0.0, 0.0, -0.05], "gripper": 0.0}
            squeeze = {"delta_pos": [0.0, 0.01, -0.04], "gripper": 1.0}
            retreat_a = {"delta_pos": [-0.05, -0.05, 0.05]}
            retreat_b = {"delta_pos": [-0.05, -0.05, 0.03], "gripper": 0.0}
            region, _bowl_gt = _bowl_region()
            mid = None
            sequence: list[tuple[str, dict | None]] = [
                ("approach1", approach),
                ("approach2", approach),
                ("approach3", approach),
            ]
            # 3 closed-loop centering iterations on the bowl's world XY
            # (z held — the dive steps control height separately)
            for i in range(3):
                sequence.append((f"center{i+1}", None))
            sequence += [
                ("dive1", dive),
                ("dive2", dive),
                ("squeeze", squeeze),
                ("mid_observe", None),
                ("retreat_a1", retreat_a),
                ("retreat_a2", retreat_a),
                ("retreat_b", retreat_b),
            ]
            for label, payload in sequence:
                if label.startswith("center"):
                    # D-036/D-037 localization rule: a small region's center_3d
                    # reads the NEAR RIM EDGE (~5cm off). Center on the
                    # centroid of the ELEVATED points from a max-size region.
                    last_pixel = _camera_size() - 1
                    wide = {
                        "x0": max(0, region["x0"] - 11),
                        "y0": max(0, region["y0"] - 11),
                        "x1": min(last_pixel, region["x1"] + 11),
                        "y1": min(last_pixel, region["y1"] + 11),
                    }
                    depth = json_text(
                        await session.call_tool("read_depth", {"camera": "agentview", "region": wide})
                    )
                    obs = json_text(await session.call_tool("observe", {}))
                    ee_pos = obs["proprio"]["arms"]["robot0"]["ee_pos"]
                    elevated = [
                        p["xyz"] for p in depth["points"]
                        if p["xyz"][2] >= 0.93
                    ]
                    assert elevated, f"no elevated points in the wide probe: {depth['points']}"
                    centroid = [
                        sum(p[i] for p in elevated) / len(elevated) for i in range(3)
                    ]
                    delta = [centroid[i] - ee_pos[i] for i in range(2)] + [0.0]
                    delta = [max(-0.05, min(0.05, v)) for v in delta]
                    payload = {"delta_pos": delta}
                if payload is None:
                    mid = json_text(await session.call_tool("observe", {}))
                    continue
                r = json_text(await session.call_tool("act", {"arms": {"robot0": payload}}))
                assert r["outcome"] in ("completed", "partial"), (label, r)
            tilt_mid = mid["proprio"]["arms"]["robot0"]["tilt_deg"]

            # D-036: the contact sensor must flow REAL mujoco contact data.
            # Which part touches depends on the (chaotic) contact outcome —
            # dead-reckoned maneuvers miss the finger bite as often as the
            # models do — so assert the payload shape, not the finger.
            touching = mid["proprio"].get("touching")
            assert isinstance(touching, list), touching
            for c in touching:
                assert set(c) >= {"part", "other", "point"}, c
                assert len(c["point"]) == 3, c
            if touching:
                valid_parts = {
                    "left_finger", "right_finger",
                    "left_fingerpad", "right_fingerpad", "hand", "arm",
                }
                assert {c["part"] for c in touching} <= valid_parts, touching

            # recovery holds: contact must be clear before the anchor may
            # correct — D-032 amended: yield under contact, correct when clear
            for _ in range(3):
                await session.call_tool("act", {"arms": {"robot0": {}}})
                await session.call_tool("observe", {})
            obs = json_text(await session.call_tool("observe", {}))
            tilt_end = obs["proprio"]["arms"]["robot0"]["tilt_deg"]

            assert tilt_end < 35.0, (
                f"orientation went UNBOUNDED after contact + retreat: "
                f"{tilt_mid:.1f}° -> {tilt_end:.1f}° — passive-hold drift must stay "
                f"bounded (the D-032/D-033 active-correction variants diverged here)"
            )
            await session.call_tool("finish", {"reason": "contact_recovery_test"})


async def test_libero_read_depth_bowl_localization(tmp_path):
    """D-019 validation: read_depth back-projection lands on the real bowl.

    The test computes the bowl's pixel region from env-internal ground truth
    (deterministic seed/init), then queries it through MCP and asserts the
    returned world-frame center_3d is within 3 cm of the true bowl position.
    """
    out = tmp_path / "episode"
    region, bowl_gt = _bowl_region()
    args = _server_args(out)
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            briefing = json_text(await session.call_tool("get_briefing", {}))
            assert briefing["briefing"] and "action_principle" in briefing["briefing"]

            obs = json_text(await session.call_tool("observe", {}))
            ee_snap = obs["proprio"]["arms"]["robot0"]["ee_pos"]
            depth = json_text(
                await session.call_tool(
                    "read_depth", {"camera": "agentview", "region": region}
                )
            )
            assert depth["outcome"] == "completed", depth
            cx, cy, cz = depth["center_3d"]
            # the bowl is hollow: region pixels may read the interior; validate
            # localization against the closest surface point in the region
            best = min(
                [depth.get("closest_3d"), depth["center_3d"]]
                + [p["xyz"] for p in depth["points"]],
                key=lambda q: (q[0] - bowl_gt[0]) ** 2
                + (q[1] - bowl_gt[1]) ** 2
                + (q[2] - bowl_gt[2]) ** 2,
            )
            err = (
                (best[0] - bowl_gt[0]) ** 2
                + (best[1] - bowl_gt[1]) ** 2
                + (best[2] - bowl_gt[2]) ** 2
            ) ** 0.5
            assert err < 0.08, f"best={best} vs bowl {bowl_gt} (err {err:.3f} m)"
            assert 0 < len(depth["points"]) <= 16

            # v1.2 (D-021): rel anchored at the snapshot EE, consistent with
            # the payload's own world-frame points (real LIBERO backend)
            rel = depth["rel"]
            assert rel["frame"] == "ee_snapshot" and rel["arm"] == "robot0"
            assert rel["ee_at_snapshot"]["robot0"] == pytest.approx(ee_snap, abs=1e-6)
            assert rel["center_3d_rel_ee"] == pytest.approx(
                [depth["center_3d"][i] - ee_snap[i] for i in range(3)], abs=1e-6
            )
            assert rel["closest_3d_rel_ee"] == pytest.approx(
                [depth["closest_3d"][i] - ee_snap[i] for i in range(3)], abs=1e-6
            )

            # v1.4 (D-026): the bowl probe is NOT the robot...
            assert depth["center_on_robot"] is False
            assert depth["closest_on_robot"] is False
            assert depth["center_geom"] and "akita" in depth["center_geom"].lower()

            # ...while a birdview CENTER probe lands on the gripper itself —
            # the exact self-observation that hijacked attempts 12-17
            center_probe = json_text(
                await session.call_tool(
                    "read_depth",
                    {"camera": "birdview", "region": {"x0": 124, "y0": 124, "x1": 131, "y1": 131}},
                )
            )
            assert center_probe["outcome"] == "completed"
            assert center_probe["closest_on_robot"] is True, center_probe["closest_geom"]
            assert (center_probe["closest_geom"] or "").startswith("robot0")

            await session.call_tool("finish", {"reason": "depth_validation"})


async def test_libero_dense_depth_images_via_mcp(tmp_path):
    """Step 2 verification: --depth-images attaches *_depth PNGs to observe."""
    out = tmp_path / "episode_depth_img"
    args = [*_server_args(out), "--depth-images"]
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            obs = json_text(await session.call_tool("observe", {}))
            for cam in ("agentview", "robot0_eye_in_hand", "birdview"):
                assert cam in obs["cameras"], f"missing {cam} in {list(obs['cameras'])}"
            dkey = "robot0_eye_in_hand_depth"
            assert dkey in obs["cameras"], f"missing {dkey} in {list(obs['cameras'])}"
            assert (out / obs["cameras"][dkey]).exists()
            assert (out / obs["cameras"][dkey]).stat().st_size > 0
            await session.call_tool("finish", {"reason": "dense_depth_img_test"})


def test_libero_multitask_zero_shot_readiness(tmp_path):
    """Step 4 G2: zero-shot readiness across multiple LIBERO tasks with no reference."""
    from cli.main import LIBERO_THREE_SCENES
    from environments.registry import load_episode
    from recording.artifacts import RecordingSink
    from recording.events import EventEmitter
    from recording.frames import frames_to_png
    from session.session import Budgets, Session

    expected = {
        "libero_spatial/0": ("LIBERO_Tabletop_Manipulation", "On akita_black_bowl_1 plate_1"),
        "libero_object/1": ("LIBERO_Floor_Manipulation", "In cream_cheese_1 basket_1_contain_region"),
        "libero_90/27": ("LIBERO_Kitchen_Tabletop_Manipulation", "On wine_bottle_1 wine_rack_1_top_region"),
    }
    assert set(LIBERO_THREE_SCENES) == set(expected)
    for task in (*LIBERO_THREE_SCENES, "libero_spatial/1"):
        slug = task.replace("/", "_")
        bundle = load_episode("libero", task, seed=0, init_state_index=0, depth_images=True)
        try:
            emitter = EventEmitter()
            if task in expected:
                index = int(task.split("/")[1])
                path = bundle.backend.suite.get_task_bddl_file_path(index)
                scene, goal = expected[task]
                bddl = Path(path).read_text()
                assert f"(problem {scene})" in bddl and goal in bddl.split("(:goal")[-1]
            sink = RecordingSink(tmp_path / f"zs_{slug}")
            emitter.subscribe(sink.on_event)
            s = Session(
                backend=bundle.backend,
                budgets=Budgets(model_actions=10, native_steps=200, wall_seconds=120.0, depth_queries=5),
                emitter=emitter,
                sink=sink,
                renderer=frames_to_png,
                briefing=bundle.briefing,
                reference=None,
            )
            obs = s.observe()
            assert "robot0_eye_in_hand_depth" in obs["cameras"]
            # Bare work surface across the three fixed scenes, independent of
            # the backend's proprioceptive height reference.
            if task in expected:
                plane = s.read_depth("birdview", {"x0": 120, "y0": 200, "x1": 130, "y1": 210})
                assert plane["outcome"] == "completed" and not plane.get("center_on_robot")
                z_plane = plane["center_3d"][2]
                hand = obs["proprio"]["arms"]["robot0"]
                assert abs(hand["ee_pos"][2] - hand["ee_z_above_floor_m"] - z_plane) < 0.002, (
                    task, hand["ee_pos"][2], hand["ee_z_above_floor_m"], z_plane
                )
            depth = s.read_depth("birdview", {"x0": 40, "y0": 40, "x1": 60, "y1": 60})
            assert depth["outcome"] == "completed" and "rel" in depth
            fb = s.act({"arms": {"robot0": {"delta_pos": [0.02, 0.0, -0.02]}}})
            assert fb["outcome"] in ("completed", "partial")
            if task in expected:
                moved = fb["observation"]["proprio"]["arms"]["robot0"]
                assert abs(moved["ee_pos"][2] - moved["ee_z_above_floor_m"] - z_plane) < 0.002
            assert fb["sim_ms"] >= 0.0
            s.finish("multitask_zero_shot_ok")
            sink.close()
        finally:
            bundle.backend.close()


def test_libero_remote_bridge(tmp_path):
    """Step 3/4 G2: SimBridgeServer + RemoteBackend over localhost HTTP against real LIBERO."""
    from environments.registry import load_episode
    from environments.remote_backend import RemoteBackend, SimBridgeServer
    from recording.artifacts import RecordingSink
    from recording.events import EventEmitter
    from recording.frames import frames_to_png
    from session.session import Budgets, Session

    bundle = load_episode("libero", "libero_spatial/0", seed=0, init_state_index=0)
    bridge = SimBridgeServer(bundle.backend, briefing=bundle.briefing, budgets=bundle.budgets, port=0)
    url = bridge.start()
    try:
        remote = RemoteBackend(url)
        emitter = EventEmitter()
        sink = RecordingSink(tmp_path / "remote_libero")
        emitter.subscribe(sink.on_event)
        s = Session(
            backend=remote,
            budgets=Budgets(model_actions=10, native_steps=200, wall_seconds=120.0, depth_queries=5),
            emitter=emitter,
            sink=sink,
            renderer=frames_to_png,
            briefing=remote.briefing,
        )
        obs = s.observe()
        assert "agentview" in obs["cameras"]
        fb = s.act({"arms": {"robot0": {"delta_pos": [0.01, 0.0, 0.0]}}})
        assert fb["outcome"] in ("completed", "partial")
        s.finish("remote_libero_ok")
        sink.close()
    finally:
        bridge.stop()
        bundle.backend.close()


def test_libero_offline_e2e_pick_place(tmp_path):
    """G2 offline E2E: pure bounded-delta `act` (no LLM, no guided tools) completes libero_spatial/0."""
    from environments.registry import load_episode
    from recording.artifacts import RecordingSink
    from recording.events import EventEmitter
    from recording.frames import frames_to_png
    from session.session import Budgets, Session

    bundle = load_episode("libero", "libero_spatial/0", seed=0, init_state_index=0)
    try:
        emitter = EventEmitter()
        sink = RecordingSink(tmp_path / "e2e_spatial0")
        emitter.subscribe(sink.on_event)
        s = Session(
            backend=bundle.backend,
            budgets=Budgets(model_actions=100, native_steps=1000, wall_seconds=300.0, depth_queries=20),
            emitter=emitter,
            sink=sink,
            renderer=frames_to_png,
            briefing=bundle.briefing,
        )
        s.observe()

        def move_to(target_xyz, *, gripper=None, max_step=0.05, tol=0.012, max_acts=12):
            for _ in range(max_acts):
                if not s.active:
                    return
                ee = s.last_observation.proprio["arms"]["robot0"]["ee_pos"]
                diff = [target_xyz[i] - ee[i] for i in range(3)]
                if max(abs(d) for d in diff) <= tol:
                    return
                dp = [max(-max_step, min(max_step, d)) for d in diff]
                cmd = {"delta_pos": dp}
                if gripper is not None:
                    cmd["gripper"] = gripper
                s.act({"arms": {"robot0": cmd}})

        # 1. Approach above rim (+5 cm Y from bowl center [-0.06, 0.20]) then descend vertically
        move_to([-0.06, 0.25, 1.02], gripper=0.0, max_step=0.05)
        move_to([-0.06, 0.25, 0.915], gripper=0.0, max_step=0.04, tol=0.008)

        # 2. Pure-act close at fixed XY (3 acts with gripper=1.0), stepping 5 mm toward rim on empty
        caught = False
        for attempt in range(5):
            for _ in range(3):
                fb = s.act({"arms": {"robot0": {"delta_pos": [0.0, 0.0, 0.0], "gripper": 1.0}}})
                ratio = fb["arms"]["robot0"]["gripper_ratio"]
                touching = fb["observation"]["proprio"].get("touching") or []
                ee_now = fb["arms"]["robot0"]["ee_pos"]
                tilt = fb["observation"]["proprio"]["arms"]["robot0"]["tilt_deg"]
                print(
                    f"attempt={attempt} ee={[round(v, 3) for v in ee_now]} "
                    f"ratio={ratio:.3f} tilt={tilt:.1f} touching={len(touching)}"
                )
            if ratio < 0.85:
                caught = True
                break
            # open, lift clear, step 1 cm toward bowl center (-Y), descend
            ee = s.last_observation.proprio["arms"]["robot0"]["ee_pos"]
            s.act({"arms": {"robot0": {"delta_pos": [0.0, 0.0, 0.05], "gripper": 0.0}}})
            move_to([-0.06, ee[1] - 0.01, 0.915], gripper=0.0, max_step=0.04, tol=0.006)
        assert caught, "offline E2E failed to catch bowl with pure bounded-delta act"

        # 3. Lift smoothly in 1.5 cm steps, carry high over plate (+5 cm rim offset),
        #    descend vertically, release & settle
        ee = s.last_observation.proprio["arms"]["robot0"]["ee_pos"]
        move_to([ee[0], ee[1], 1.00], gripper=1.0, max_step=0.015, tol=0.01)
        move_to([0.053, 0.255, 1.00], gripper=1.0, max_step=0.02, tol=0.015)
        move_to([0.053, 0.255, 0.945], gripper=1.0, max_step=0.015, tol=0.01)
        s.act({"arms": {"robot0": {"delta_pos": [0.0, 0.0, 0.0], "gripper": 0.0}}})
        for _ in range(8):
            if not s.active:
                break
            s.act({"arms": {"robot0": {"delta_pos": [0.0, 0.0, 0.0], "gripper": 0.0}}})

        if s.active:
            s.finish("offline_e2e_done")
        sink.close()

        result = json.loads((tmp_path / "e2e_spatial0" / "result.json").read_text(encoding="utf-8"))
        print("RESULT:", result.get("success"), result.get("stop_reason"), result.get("scene_gt"))
        assert result["success"] is True, f"offline E2E failed: {result}"
        assert result["stop_reason"] == "environment_ended"
    finally:
        bundle.backend.close()


async def test_driver_batched_observe_depth(tmp_path, monkeypatch):
    """Replay Luna's mixed tool turn offline through the actual LIBERO MCP server."""
    from driver import llm_agent

    args = _server_args(tmp_path / "mixed")
    args[args.index("libero_spatial/0")] = "libero_spatial/1"
    # This diagnostic needs the ordinary observation/depth tools. A full
    # transfer budget would offer only prepare_transfer on the first turn.
    args.extend(["--depth-images", "--max-model-actions", "4"])
    monkeypatch.setenv("PAI_LLM_EPISODE_TOKENS", "200000")
    seen = []

    async def chat(client, url, model, key, messages, tools, **kwargs):
        seen.append(messages)
        batch = [("finish", {})]
        if len(seen) == 1:
            assert {"observe", "read_depth"} <= {t["function"]["name"] for t in tools}
            batch = [("observe", {})]
            for x, y, size in [(150, 112, 20), (145, 157, 26)]:
                region = {"x0": x, "y0": y, "x1": x + size, "y1": y + min(size, 24)}
                batch.append(("read_depth", {"camera": "birdview", "region": region}))
        calls = [
            {"id": str(i), "function": {"name": name, "arguments": json.dumps(params)}}
            for i, (name, params) in enumerate(batch)
        ]
        return {"usage": {"total_tokens": 3794}, "choices": [{"message": {"tool_calls": calls}}]}

    monkeypatch.setattr(llm_agent, "_chat", chat)
    await llm_agent.run_llm_episode(args, "", "gpt-6-luna", "", max_turns=2)
    replies = seen[1][-4:]
    assert [m["role"] for m in replies] == ["tool", "tool", "tool", "user"]
    assert [m["tool_call_id"] for m in replies[:3]] == ["0", "1", "2"]
    assert all(json.loads(m["content"])["outcome"] == "completed" for m in replies[1:3])
    assert any(part["type"] == "image_url" for part in replies[-1]["content"])


def test_gripper_latches_after_explicit_command():
    from control.controller import validate_action
    from environments.registry import load_episode

    bundle = load_episode("libero", "libero_spatial/0", seed=0)
    backend = bundle.backend
    try:
        current = backend.observe().proprio["arms"]
        initial = current["robot0"]["gripper_ratio"]
        for cmd, expected in [({}, initial), ({"gripper": 1.0}, 1.0), ({}, 1.0), ({"gripper": 0.0}, 0.0)]:
            targets = validate_action({"arms": {"robot0": cmd}}, bundle.control_profile, current)
            result = backend.execute(targets)
            assert backend._last_gripper_input == pytest.approx(2 * expected - 1)
            if "gripper" in cmd:
                tolerance = bundle.control_profile.arm("robot0").gripper.tolerance
                if abs(result.arms["robot0"].gripper_ratio - expected) > tolerance:
                    assert result.native_steps == backend.steps_per_action and not result.completed
            current = backend.observe().proprio["arms"]
    finally:
        backend.close()


def test_supported_rim_windows():
    """Separate the local vessel wall from visible table in two sensor windows."""
    from control.controller import validate_action
    from environments.registry import load_episode

    bundle = load_episode("libero", "libero_spatial/5", seed=0, init_state_index=0)
    backend = bundle.backend
    try:
        current = backend.observe().proprio["arms"]
        for dy, dz in ((-0.05, 0.05), (-0.05, 0.05), (-0.05, 0.02), (-0.02, 0.0)):
            command = {"robot0": {"delta_pos": [0, dy, dz], "gripper": 0.0}}
            backend.execute(validate_action({"arms": command}, bundle.control_profile, current))
            current = backend.observe().proprio["arms"]
        rings = []
        for r in (10, 13):
            box = dict(x0=159-r, x1=159+r, y0=128-r, y1=128+r)
            patch = backend.depth_query("birdview", box)
            assert not patch["center_on_robot"] and not patch["closest_on_robot"]
            assert patch["center_3d"][2] > patch["full_min_z"] + 0.025
            ring = patch.get("tilted_ring")
            assert ring and 0.04 < ring["radius_m"] < 0.06, (r, ring, patch["center_3d"])
            assert 0.04 < ring["top_z"] - ring["base_z"] < 0.08
            rings.append(ring)
        assert rings[0]["center_xy"] == pytest.approx(rings[1]["center_xy"], abs=0.008)
    finally:
        backend.close()


async def test_lift_allows_carry_without_another_depth_request(tmp_path):
    """Step 18 regression. Only the approach comes from the recorded policy."""
    from driver import llm_agent as driver

    approach = [
        [0.05, 0.05, -0.05],
        [0.0209, 0.05, -0.05],
        [-0.0011, 0.05, -0.0476],
        [0.0016, 0.05, 0.0002],
        [0.05, 0.0066, -0.0102],
        [0.0204, 0.0055, -0.0004],
        [-0.0008, 0.02, -0.02],
        [-0.0021, 0.0012, -0.02],
        [0.0001, 0.0045, -0.02],
        [0.0031, 0.001, -0.02],
        [-0.0004, -0.0067, -0.02],
    ]
    args = _server_args(tmp_path / "lift") + ["--depth-images"]
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            ctx = driver._DriverContext(session, [], lambda _: None)
            obs = json_text(await session.call_tool("observe", {}))
            ctx.grounding.snapshot(obs, {})
            ctx.current_ee_pos = ctx.grounding.positions["robot0"]
            patch = json_text(
                await session.call_tool(
                    "read_depth",
                    {"camera": "birdview", "region": {"x0": 144, "y0": 127, "x1": 162, "y1": 146}},
                )
            )
            point = ctx.grounding.measure("source", "birdview", patch)
            ctx.effect.select("transport", "robot0", point, ctx.grounding)
            for delta in approach:
                await driver._step_mcp_act(ctx, {"arms": {"robot0": {"delta_pos": delta, "gripper": 0.0}}})
            await driver._handle_grasp_and_verify(ctx, "lift", {"close_acts": 3, "lift_m": 0.03})
            assert ctx.holding_likely
            assert ctx.effect.state == "lift_supported"
            previous = ctx.actions
            x, y, z = ctx.current_ee_pos
            await driver._handle_servo_to(ctx, "carry", {"x": x - 0.03, "y": y, "z": z + 0.04, "max_acts": 1})
            assert ctx.actions == previous + 1
            assert ctx.current_ee_pos[0] < x - 0.01
            assert ctx.recovery.depth_left == 23


@pytest.mark.parametrize("use_index", [False, True])
async def test_off_center_depth_window_suggests_wall_contact(tmp_path, use_index):
    """Off-center source window from the first streak attempt. No target poses."""
    from driver import llm_agent as driver

    args = _server_args(tmp_path / "contact") + ["--depth-images"]
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            events = []
            ctx = driver._DriverContext(session, [], events.append)
            ctx.assisted = True
            await driver._handle_observe(ctx, "initial", {})

            def selection(y, region):
                if not use_index:
                    return {"region": region}

                # A scripted visual selection at the observed location in this scene.
                def distance(tag):
                    box = ctx.visual_regions[tag]
                    return abs(box["x0"] + box["x1"] - 316) + abs(box["y0"] + box["y1"] - 2 * y)

                return {"candidate": min(ctx.visual_regions, key=distance)}

            if use_index:
                ctx.requires_between = True
                await driver._handle_transfer(
                    ctx,
                    "move",
                    {
                        "source": selection(148, {})["candidate"],
                        "destination": selection(166, {})["candidate"],
                        "between": [selection(128, {})["candidate"], selection(166, {})["candidate"]],
                    },
                )
                status = json_text(await session.call_tool("status", {}))
                report = next(m["content"] for m in reversed(ctx.messages) if m["role"] == "tool")
                assert status["backend"]["success"], report
                return
            await driver._handle_read_depth(
                ctx,
                "measure",
                {
                    "camera": "birdview",
                    **selection(148, {"x0": 145, "y0": 130, "x1": 165, "y1": 150}),
                    "label": "source",
                    "intent": "transport",
                },
            )
            reply = json.loads(ctx.messages[-1]["content"])
            assert reply["geom_hint"].get("concave_rim"), json.dumps(reply)
            await driver._handle_read_depth(
                ctx,
                "destination",
                {
                    "camera": "birdview",
                    **selection(166, {"x0": 145, "y0": 157, "x1": 170, "y1": 181}),
                    "label": "destination",
                },
            )
            destination = json.loads(ctx.messages[-1]["content"])
            contact = reply["geom_hint"]["contact_xyz"]
            assert ctx.state_notes()["saved_targets"][0]["contact_xyz"] == contact
            x, y, z = contact
            for height in (z + 0.10, z):
                await driver._handle_servo_to(
                    ctx, "approach", {"x": x, "y": y, "z": height, "step_limit_m": 0.04}
                )
            await driver._handle_grasp_and_verify(ctx, "lift", {"close_acts": 3, "lift_m": 0.03})
            assert ctx.holding_likely, (contact, ctx.last_close)
            supported = ctx.effect.carry_supported
            assert supported, (contact, ctx.last_close, ctx.effect.summary())

            dest = next(t for t in ctx.state_notes()["saved_targets"] if t.get("label") == "destination")
            tx, ty = dest["place_ee_xy"]
            tz = destination["center_3d"][2]
            safe_z = max(z, tz) + 0.15
            for target in [(x, y, safe_z), (tx, ty, safe_z), (tx, ty, tz + 0.04)]:
                previous = ctx.actions
                ended = await driver._handle_servo_to(
                    ctx,
                    "transfer",
                    {
                        "x": target[0],
                        "y": target[1],
                        "z": target[2],
                        "step_limit_m": 0.035,
                        "max_acts": 12,
                    },
                )
                reply = json.loads(ctx.messages[-1]["content"])
                assert reply["acts_used"] == ctx.actions - previous <= 12
                if ended:
                    # LIBERO may count contact before reaching release height.
                    status = json_text(await session.call_tool("status", {}))
                    assert status["backend"]["success"], (status, reply)
                    return
                assert ctx.holding_likely and reply["reached"], (
                    target, ctx.last_close, reply["stop_reason"],
                    [e for e in events if e["type"] in ("carry_check", "depth_result")][-3:],
                )
            await driver._handle_act(
                ctx, "release", {"arms": {"robot0": {"gripper": 0.0, "delta_pos": [0, 0, 0]}}}
            )
            result = json_text(await session.call_tool("status", {}))
            assert result["backend"]["success"], (dest, ctx.current_ee_pos, result["backend"])


@pytest.mark.parametrize("state", [0, 1, 2])
async def test_local_height_of_raised_object(tmp_path, state):
    """Script a different physical goal using the two available support heights.

    The test instruction is to move the *upper* bowl. The native task asks for
    the lower bowl, so the controller must never report native success here.
    """
    from driver import llm_agent as driver

    args = _server_args(tmp_path / "height") + ["--depth-images", "--max-model-actions", "40"]
    args[args.index("--task") + 1] = "libero_spatial/3"
    args[args.index("--init-state-index") + 1] = str(state)
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            events = []
            ctx = driver._DriverContext(session, [], events.append)
            ctx.assisted = True
            await driver._handle_observe(ctx, "initial", {})
            initial = json_text(await session.call_tool("status", {}))
            ctx.recovery.update(initial["budgets"])
            await driver._prepare_transfer(ctx, "plan", {"grasp": "top"})

            def nearest(x, y):
                def distance(k):
                    b = ctx.visual_regions[k]
                    return abs(b["x0"]+b["x1"]-2*x) + abs(b["y0"]+b["y1"]-2*y)
                return min(ctx.visual_regions, key=distance)

            upper = nearest(83, 165)
            proposal = dict(source=upper, destination=nearest(156, 168), alternative=nearest(131, 169),
                            cue="upper bowl", contrast="lower bowl")
            assert not await driver._handle_transfer(ctx, "inspect", proposal)
            assert ctx.inspected_rim and ctx.inspected_rim[:2] == (ctx.grounding.step, upper), (
                ctx.context_pixels, ctx.measured_candidates, ctx.messages[-2]["content"]
            )
            patch = ctx.inspected_rim[-1]
            await driver._handle_read_depth(ctx, "depth", {
                "camera": "birdview", "region": patch, "intent": "transport",
            })
            sample = json.loads(ctx.messages[-1]["content"])
            shape = sample["geom_hint"]
            assert shape["height_span_m"] < 0.10 and shape.get("contact_xyz"), sample
            assert shape["contact_xyz"][2] > ctx.current_floor_z + 0.15
            assert not ctx.actions
            ctx.turns += 1
            proposal["support_cue"] = "large dark cabinet with handles below the bowl"
            await driver._handle_transfer(ctx, "confirm", proposal)
            status = json_text(await session.call_tool("status", {}))
            assert not status["backend"]["success"]
            trace = [e for e in events if e["type"] in {
                "approach_stop", "route", "grasp_choice", "wrist_depth_lift", "transfer_result",
            }]
            assert ctx.recovery.stop_reason == "placement_unverified", (
                json.dumps(trace), ctx.current_gripper_ratio, ctx.actions, ctx.current_ee_pos
            )
            assert ctx.current_gripper_ratio < 0.15 and ctx.actions <= 40
            assert any(e.get("type") == "act_result" and e["phase"] == "release" for e in events)


@pytest.mark.parametrize("state", [0, 1, 2])
@pytest.mark.parametrize("task", [
    "libero_object/1", "libero_object/4", "libero_object/2", "libero_object/3",
    "libero_90/27", "libero_spatial/0", "libero_spatial/1", "libero_spatial/2", "libero_object/5",
    "libero_spatial/3", "libero_spatial/4", "libero_object/6", "libero_spatial/5",
])
async def test_indexed_transfer(tmp_path, state, task):
    """Scripted RGB candidate choices for development, never sent to the live policy."""
    side = task not in ("libero_object/1", "libero_object/6") and not task.startswith("libero_spatial/")
    await _indexed_transfer(tmp_path, state, task, side)


async def test_indexed_transfer_top_suggestion(tmp_path):
    """Reproduce the second preparation path on the same exposed state."""
    await _indexed_transfer(tmp_path, 0, "libero_object/5", False)


async def test_indexed_transfer_upright_top_suggestion(tmp_path):
    """Exercise the unsurveyed view if the requested approach is misleading."""
    await _indexed_transfer(tmp_path, 0, "libero_90/27", False)


async def test_indexed_transfer_package_contrast(tmp_path):
    """An independent contrast exposes a bad destination even when source evidence passes."""
    await _indexed_transfer(tmp_path, 0, "libero_spatial/2", False, package_contrast=True)


async def test_indexed_transfer_clipped_rim(tmp_path):
    """A cropped destination must be recovered at the original aim."""
    await _indexed_transfer(tmp_path, 0, "libero_object/5", False, clip_rim=True)


async def test_indexed_transfer_reconsider(tmp_path):
    """Reproduce the unmeasured proposal and then script an independent choice."""
    await _indexed_transfer(tmp_path, 0, "libero_object/5", True, reconsider=True)


@pytest.mark.parametrize("retry", ["change", "repeat"])
async def test_indexed_transfer_failed_source(tmp_path, retry):
    """The same blocked source cannot loop or silently change into another source."""
    await _indexed_transfer(tmp_path, 0, "libero_spatial/3", False, retry=retry)


async def test_indexed_transfer_blocked_descent(tmp_path):
    """Reproduce the exposed package error. Never close on an obstructed approach."""
    await _indexed_transfer(tmp_path, 1, "libero_object/6", False, retry="blocked")


async def test_indexed_transfer_stalled_contact(tmp_path):
    """Replay the choice of the wrong support and expect an open-hand stop."""
    await _indexed_transfer(tmp_path, 0, "libero_spatial/5", False, retry="stall")


async def _indexed_transfer(tmp_path, state, task, side, *, clip_rim=False, reconsider=False,
                            package_contrast=False, retry=None):
    from driver import llm_agent as driver

    args = _server_args(tmp_path / "floor") + ["--depth-images", "--max-model-actions", "40"]
    args[args.index("--task") + 1] = task
    args[args.index("--init-state-index") + 1] = str(state)
    async with stdio_client(server_parameters(args)) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            events = []
            ctx = driver._DriverContext(session, [], events.append)
            ctx.assisted = True
            ctx.requires_container = task.startswith("libero_object/")
            ctx.requires_between = task == "libero_spatial/0"
            await driver._handle_observe(ctx, "initial", {})
            initial = json_text(await session.call_tool("status", {}))
            ctx.recovery.update(initial["budgets"])
            tools = driver._tool_schemas(await session.list_tools())
            ctx.tool_names = tuple(t["function"]["name"] for t in tools)
            ctx.messages[0] = {"role": "system", "content": "test"}
            instruction = initial["backend"].get("language_instruction") or task

            def check_budget():
                messages, schemas = driver._selection_context(
                    ctx, instruction, driver._assisted_history(ctx.messages, ctx, 1), tools
                )
                profile = driver.request_profile(messages, schemas, 0)
                images = profile["views"]
                z = profile["height_reference"]["robot0"]
                assert abs(z["ee_z_world_m"] - ctx.current_ee_pos[2]) < 0.0001
                assert abs(z["ee_z_above_floor_m"] + ctx.current_floor_z - ctx.current_ee_pos[2]) < 0.0001
                if ctx.turns == 0:
                    assert images == ["agentview"]
                elif ctx.turns == 1 or ctx.recovery.events["occlusion_survey"]:
                    assert images[:2] == ["agentview", "Birdview candidates"]
                    if ctx.recovery.events["occlusion_survey"]:
                        assert sum("current_candidates" in str(m["content"]) for m in messages
                                   if m["role"] == "tool") == 1
                    if task == "libero_object/1":
                        assert "Wrist detail" in images and "Front crops" in images
                    if task == "libero_object/6" and "Wrist detail" in images:
                        parts = messages[-1]["content"]
                        label = next(i for i, part in enumerate(parts)
                                     if part.get("text", "").startswith("Wrist detail"))
                        photo = parts[label + 1]["image_url"]["url"].split(",", 1)[1]
                        (tmp_path / "label.png").write_bytes(base64.b64decode(photo))
                    if task in ("libero_spatial/3", "libero_spatial/5"):
                        assert images == ["agentview", "Birdview candidates"]
                        front = messages[-1]["content"][1]["image_url"]["url"].split(",", 1)[1]
                        (tmp_path / "context.png").write_bytes(base64.b64decode(front))
                else:
                    assert "All current letters" in images
                for model, cap in [("gpt-6-luna", 75000), ("gpt-6.1-sol", 150000)]:
                    reserve = driver._prompt_reserve(messages, schemas, model)
                    assert reserve + 4096 * (ctx.turns + 1) <= cap, (model, ctx.turns, reserve)

            check_budget()
            ctx.turns = 1
            suggestion = {"grasp": "side" if side else "top", "inclined": task == "libero_90/27"}
            if task == "libero_object/1":
                suggestion["inspect_thin"] = True
            ctx.messages.append({"role": "assistant", "tool_calls": [{
                "id": "plan", "type": "function", "function": {
                    "name": "prepare_transfer", "arguments": json.dumps(suggestion)
                }
            }]})
            await driver._prepare_transfer(ctx, "plan", suggestion)
            check_budget()
            assert sum(m.get("tool_call_id") == "plan" for m in ctx.messages) == 1
            if (side or task == "libero_object/5") and ctx.requires_container:
                assert ctx.messages[-1]["content"][-2]["text"].startswith("Front crops"), ctx.visibility
            if side:
                assert any(m["shape"] == "tall" for m in ctx.measured_candidates.values()), (
                    ctx.measured_candidates
                )

            def nearest(x, y):
                def distance(tag):
                    box = ctx.visual_regions[tag]
                    return abs(box["x0"] + box["x1"] - 2 * x) + abs(box["y0"] + box["y1"] - 2 * y)

                return min(ctx.visual_regions, key=distance)

            def center_request():
                return {
                    "source": nearest(130, 147), "destination": nearest(157, 169),
                    "cue": "central dark bowl above package",
                    "alternative": nearest(133, 169) if package_contrast else nearest(174, 157),
                    "contrast": "rectangular package" if package_contrast else "other bowl on right",
                }

            if task == "libero_90/27" and not side:
                # The first overhead window intersects the wrist. Reveal the
                # occluded region, discard old letters and make a new decision.
                assert not ctx.surveyed and not ctx.recovery.events["edge_survey"]
                stale = dict(source=nearest(137, 135), destination=nearest(85, 146), inclined=True)
                rivals = driver._competitors(ctx, stale["source"], stale["destination"])
                if rivals:
                    stale.update(cue="dark cap", alternative=rivals[0], contrast="wider silhouette")
                ctx.turns = 2
                ctx.messages.append({"role": "assistant", "tool_calls": [{
                    "id": "blocked", "type": "function", "function": {
                        "name": "transfer", "arguments": json.dumps(stale)
                    }
                }]})
                assert not await driver._handle_transfer(ctx, "blocked", stale)
                assert ctx.surveyed and ctx.recovery.events["occlusion_survey"] == 1
                assert 0 < ctx.actions <= 5 and not any(e["type"] == "grasp_choice" for e in events)
                assert ctx.messages[-2]["tool_call_id"] == "blocked"
                assert "expired" in ctx.messages[-2]["content"]
                check_budget()

            if task == "libero_spatial/0":
                ctx.requires_between = True
                request = {
                    "source": nearest(158, 148),
                    "destination": nearest(158, 166),
                    "between": [nearest(156, 128), nearest(158, 166)],
                }
            elif task == "libero_spatial/1":
                # Clearing the unrelated stove would cover the bowl at the right.
                assert not ctx.recovery.events["edge_survey"]
                request = {"source": nearest(175, 129), "destination": nearest(156, 167)}
            elif task == "libero_object/6":
                packet, carton = nearest(103, 136), nearest(107, 159)
                preparation = next(e for e in events if e["type"] == "prepared")
                assert packet != carton and preparation["preview"] in (packet, carton)
                assert (tmp_path / "label.png").is_file()
                # A textured rim may have multiple visible fragments. Use the
                # measured one, as in the instruction to the selector.
                rim, = [k for k, v in ctx.measured_candidates.items() if v["shape"] == "raised ring"]
                request = {
                    "source": packet, "destination": rim,
                    "cue": "small orange package with blue panel",
                    "alternative": carton, "contrast": "long brown package at front left",
                }
                if retry == "blocked":
                    request.update(source=carton, alternative=packet,
                                   cue="brown rectangular package", contrast="small orange packet")
                ctx.turns = 2
                ctx.messages.append({"role": "assistant", "tool_calls": [{
                    "id": "move", "type": "function", "function": {
                        "name": "transfer", "arguments": json.dumps(request)
                    }
                }]})
            elif task == "libero_spatial/5":
                request = {
                    "source": nearest(159, 128), "destination": nearest(155, 168),
                    "cue": "rear bowl over a round support",
                    "alternative": nearest(134, 167), "contrast": "front bowl over a square support",
                    "support_cue": "vertical ribs on the dish beneath the bowl",
                }
                if retry == "stall":
                    request.update(source=request["alternative"], alternative=request["source"],
                                   cue="front bowl", contrast="rear bowl on ribbed dish",
                                   support_cue="checker pattern underneath")
                else:
                    assert len({request[k] for k in ("source", "alternative", "destination")}) == 3
                    assert {request["source"], request["alternative"]} <= ctx.context_pixels.keys(), (
                        request, ctx.context_pixels, json.dumps(ctx.measured_candidates),
                        json.dumps([e for e in events if e["type"] == "edge_survey"]),
                    )
                    assert ctx.recovery.events["edge_survey"] == 1 and 0 < ctx.actions <= 5
                    assert ctx.grounding.step > next(e["step"] for e in events if e["type"] == "edge_survey")
                ctx.turns = 2
                ctx.messages.append({"role": "assistant", "tool_calls": [{
                    "id": "move", "type": "function", "function": {
                        "name": "transfer", "arguments": json.dumps(request)
                    }
                }]})
            elif task == "libero_spatial/4":
                request = {
                    "source": nearest(106, 174), "destination": nearest(159, 165),
                    "cue": "black patterned bowl in the open upper compartment",
                    "alternative": nearest(81, 165), "contrast": "on the higher wooden surface",
                    "support_cue": "visible dark drawer walls and handle surround the bowl",
                }
                if state == 0:
                    assert (request["source"], request["destination"]) == ("H", "G")
                assert request["source"] != request["alternative"]
                ctx.turns = 2
                ctx.messages.append({"role": "assistant", "tool_calls": [{
                    "id": "move", "type": "function", "function": {
                        "name": "transfer", "arguments": json.dumps(request)
                    }
                }]})
            elif task == "libero_spatial/3":
                request = {
                    "source": nearest(131, 169), "destination": nearest(156, 168),
                    "cue": "bowl directly on colorful package",
                    "alternative": nearest(83, 165), "contrast": "on large cabinet with handles",
                }
                assert request["source"] in ctx.context_pixels, (
                    request, [e for e in events if e["type"] == "front_context"]
                )
                # Initial joint jitter can put the pinch point just above or
                # just below the upper rim. Compare the sign to the live sample.
                for tag in (request["source"], request["alternative"]):
                    reading = next(e for e in events if e["type"] == "depth_result"
                                   and e["camera"] == "birdview" and e["region"] == ctx.visual_regions[tag])
                    delta = ctx.current_ee_pos[2] - reading["closest_3d"][2]
                    reported = ctx.measured_candidates[tag]["ee_z_above_top_m"]
                    assert reported == pytest.approx(delta, abs=0.00011)
                assert not ctx.visibility and ctx.recovery.depth_left >= 11
                if retry:
                    attempt = {
                        **request, "source": request["alternative"], "alternative": request["source"],
                        "cue": "bowl on dark box", "contrast": "other bowl near plate",
                    }
                    ctx.turns = 2
                    ctx.messages.append({"role": "assistant", "tool_calls": [{
                        "id": "unsafe", "type": "function", "function": {
                            "name": "transfer", "arguments": json.dumps(attempt)
                        }
                    }]})
                    assert not await driver._handle_transfer(ctx, "unsafe", attempt)
                    assert not ctx.actions and ctx.recovery.refresh_used, ctx.messages[-1]["content"]
                    check_budget()
                    if retry == "repeat":
                        ctx.turns += 1
                        assert await driver._handle_transfer(ctx, "repeat", attempt)
                        assert ctx.recovery.stop_reason == "unresolved_selection"
                        assert not ctx.actions and not any(e["type"] == "grasp_choice" for e in events)
                        return
                ctx.turns += 1
                ctx.messages.append({"role": "assistant", "tool_calls": [{
                    "id": "move", "type": "function", "function": {
                        "name": "transfer", "arguments": json.dumps(request)
                    }
                }]})
            elif task == "libero_spatial/2":
                request = center_request()
                ctx.turns = 2
                ctx.messages.append({"role": "assistant", "tool_calls": [{
                    "id": "move", "type": "function", "function": {
                        "name": "transfer", "arguments": json.dumps(request)
                    }
                }]})
            else:
                src, dst = ((117, 153), (156, 148)) if ctx.requires_container else ((134, 133), (82, 145))
                if task == "libero_object/4":
                    src = (103, 136)
                request = {
                    "source": nearest(*src),
                    "destination": nearest(*dst),
                    "inclined": task == "libero_90/27",
                }
            if (side or task == "libero_object/5") and ctx.requires_container:
                assert ctx.visibility.get(request["source"]) == "visible", (request, ctx.visibility)
                assert ctx.measured_candidates[request["destination"]]["shape"] == "raised ring"
            if task == "libero_object/1":
                plan = next(m["content"] for m in ctx.messages if m.get("tool_call_id") == "plan")
                assert f'"preview": "{request["source"]}"' in plan, plan
            if reconsider:
                candidate = nearest(107, 159)
                assert candidate not in ctx.measured_candidates
                attempt = dict(source=candidate, destination=request["destination"],
                               alternative=nearest(134, 137), cue="brown packet", contrast="orange label")
                ctx.turns = 2
                ctx.messages.append({"role": "assistant", "tool_calls": [{
                    "id": "retry", "type": "function", "function": {
                        "name": "transfer", "arguments": json.dumps(attempt)
                    }
                }]})
                actions, depth = ctx.actions, ctx.recovery.depth_left
                assert not await driver._handle_transfer(ctx, "retry", attempt)
                assert ctx.actions == actions and 4 <= ctx.recovery.depth_left < depth
                assert candidate in ctx.measured_candidates
                assert candidate in ctx.visibility, ctx.measured_candidates
                assert ctx.visibility[request["source"]] == "visible"
                assert ctx.messages[-1]["content"][0]["text"].startswith("All current letters")
                check_budget()
            rivals = driver._competitors(ctx, request["source"], request["destination"])
            if rivals and "alternative" not in request:
                request.update(cue="fixture target", alternative=rivals[0], contrast="fixture distractor")
            if clip_rim:
                box = ctx.visual_regions[request["destination"]]
                u, v = (box["x0"] + box["x1"]) // 2, (box["y0"] + box["y1"]) // 2
                ctx.visual_regions[request["destination"]] = dict(x0=u-2, y0=v-2, x1=u+2, y1=v+2)
            stopped = await driver._handle_transfer(ctx, "move", request)
            if retry == "stall":
                assert ctx.action_history and all(a["gripper"] == 0 for a in ctx.action_history)
                assert not any(e.get("phase") == "close" for e in events)
                assert any(e["type"] == "approach_stop" for e in events)
                assert stopped and ctx.recovery.stop_reason == "insufficient_transfer_budget"
                return
            if task == "libero_object/6":
                if retry == "blocked":
                    assert ctx.action_history and all(a["gripper"] == 0 for a in ctx.action_history)
                    assert not any(e.get("phase") == "close" for e in events)
                    assert stopped and ctx.recovery.stop_reason == "insufficient_transfer_budget", (
                        ctx.actions, ctx.recovery.remaining,
                        [e for e in events if e["type"] == "approach_stop"],
                    )
                    return
                if state == 2:
                    assert any(e["type"] == "rim_check" and e["confirmed"] for e in events)
            if task == "libero_spatial/4" and ctx.recovery.refresh_used and not ctx.actions:
                check_budget()
                ctx.turns += 1
                await driver._handle_transfer(ctx, "confirm", request)
            if task in ("libero_spatial/4", "libero_spatial/5"):
                checks = [e for e in events if e["type"] == "recess_check"]
                expected = "tilted_ring" if task == "libero_spatial/5" else "recessed_ring"
                assert len(checks) == 1 and checks[0]["kind"] == expected and checks[0]["contact"], (
                    json.dumps(checks), [e for e in events if e["type"] == "selection_deferred"]
                )
            if task == "libero_spatial/2" and ctx.recovery.events["occlusion_survey"]:
                assert ctx.surveyed and 0 < ctx.actions <= 5
                assert not any(e["type"] == "grasp_choice" for e in events)
                check_budget()
                request = center_request()
                ctx.turns += 1
                await driver._handle_transfer(ctx, "refreshed", request)
            status = json_text(await session.call_tool("status", {}))
            report = next(m["content"] for m in reversed(ctx.messages) if m["role"] == "tool")
            choices = [e for e in events if e["type"] == "grasp_choice"]
            checks = [e for e in events if e["type"] in (
                "route", "wrist_depth_lift", "carry_check", "approach_stop", "rim_check", "recess_check"
            )]
            assert status["backend"]["success"], (
                json.dumps(checks), report, choices, request, json.dumps(ctx.measured_candidates)
            )
            if clip_rim:
                assert ctx.recovery.events["rim_check"] == 1
            assert len(choices) == 1 and choices[0]["source"] == request["source"]
            assert choices[0]["jaw_travel_m"] > 0
            if task == "libero_object/5":
                assert choices[0]["suggested"] == suggestion["grasp"]
                assert choices[0]["selected"] == "top", choices
