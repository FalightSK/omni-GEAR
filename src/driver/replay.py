"""Scripted replay client — a first-class in-repo artifact (docs/testing.md).

A deterministic, non-LLM MCP client that drives a full episode: it is the
driver for Tier 2 (contract E2E vs the mock env) and Tier 3 (sim integration),
and the core of the CLI `run` command. LLM smoke tests (Tier 4) replace this
driver with a real model; nothing else changes.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


def server_parameters(server_args: list[str]) -> StdioServerParameters:
    """Forward simulator settings in addition to MCP's default environment."""
    keys = ("MUJOCO_GL", "LIBERO_CONFIG_PATH", "MESA_D3D12_DEFAULT_ADAPTER_NAME", "GALLIUM_DRIVER")
    env = {key: os.environ[key] for key in keys if key in os.environ}
    # Editable installs can point at another checkout. Pin only our own MCP server.
    if server_args[1:4] == ["-m", "cli.main", "mcp"]:
        env["PYTHONPATH"] = str(Path(__file__).resolve().parents[1])
    return StdioServerParameters(command=server_args[0], args=server_args[1:], env=env)


def json_text(result: Any) -> dict[str, Any]:
    """Extract the JSON payload from a tool result (text block, or structured)."""
    if getattr(result, "isError", False):
        for block in result.content:
            if getattr(block, "type", None) == "text":
                raise RuntimeError(f"tool error: {block.text[:300]}")
        raise RuntimeError(f"tool error: {result!r:.300}")
    for block in result.content:
        kind = getattr(block, "type", None)
        if kind == "text":
            try:
                return json.loads(block.text)
            except ValueError:
                continue
    structured = getattr(result, "structuredContent", None)
    if isinstance(structured, dict):
        return structured
    raise RuntimeError(f"tool result contains no JSON payload: {result!r:.300}")


def _clip_step(cur: list[float], goal: list[float], max_step: float) -> list[float]:
    return [
        max(-max_step, min(max_step, g - c))
        for c, g in zip(cur, goal, strict=False)
    ]


class PickPlacePolicy:
    """Deterministic hover -> descend -> grasp -> carry -> place policy.

    Reads proprioception from observations and scene facts (cube/target,
    attached, success) from status. Emits actions within the per-axis bounds.
    """

    def __init__(self, max_step: float, tol: float, hover_clear: float = 0.06):
        self.max_step = max_step
        self.tol = tol
        self.hover_clear = hover_clear
        self.gripper_open = 0.0
        self.gripper_closed = 1.0

    def next_action(self, ee: list[float], status: dict[str, Any]) -> dict[str, Any]:
        cube = status["backend"]["cube_pos"]
        target = status["backend"]["target"]
        attached = status["backend"]["attached"]

        if status["backend"].get("success"):
            return {"hold": True}

        if attached:
            # carry the cube (not the EE) to the target: compensate the grasp offset
            offset = [cube[i] - ee[i] for i in range(3)]
            dist_xy = ((ee[0] - target[0]) ** 2 + (ee[1] - target[1]) ** 2) ** 0.5
            if dist_xy > self.tol:
                goal = [
                    target[0] - offset[0],
                    target[1] - offset[1],
                    target[2] - offset[2] + self.hover_clear,
                ]
            else:
                goal = [target[i] - offset[i] for i in range(3)]
            gripper = self.gripper_closed
        else:
            hover = [cube[0], cube[1], cube[2] + self.hover_clear]
            dist_xy = ((ee[0] - cube[0]) ** 2 + (ee[1] - cube[1]) ** 2) ** 0.5
            if dist_xy < self.tol * 0.5:
                # XY arrival: keep descending toward the cube; close on the way
                goal = cube
                near_cube = abs(ee[2] - cube[2]) <= self.max_step * 0.5
                gripper = self.gripper_closed if near_cube else self.gripper_open
            else:
                goal = hover
                gripper = self.gripper_open

        delta = _clip_step(ee, goal, self.max_step)
        arm = {"delta_pos": [round(d, 6) for d in delta]}
        if gripper is not None:
            arm["gripper"] = gripper
        return {"hold": False, "arm": arm}


# (offset from the start EE position in metres, gripper command) per waypoint.
# Starts by rising, so every sideways move happens above the start pose.
MOTION_CHECK_WAYPOINTS: tuple[tuple[tuple[float, float, float], float], ...] = (
    ((0.0, 0.0, 0.05), 0.0),
    ((0.05, 0.0, 0.05), 0.0),
    ((-0.05, 0.0, 0.05), 0.0),
    ((0.0, 0.05, 0.05), 0.0),
    ((0.0, -0.05, 0.05), 0.0),
    ((0.0, 0.0, 0.05), 1.0),
    ((0.0, 0.0, 0.05), 0.0),
    ((0.0, 0.0, 0.0), 0.0),
)


class MotionCheckPolicy:
    """Ground-truth-free scripted motion check for environments without scene facts.

    Uses only proprioception: visits small bounded-delta waypoints around the
    start EE pose, closes and opens the gripper, and returns to the start. It
    exercises MCP, the controller, the simulator and recording; it does not
    attempt the task (that needs perception, i.e. `pai drive`).
    """

    def __init__(self, max_step: float, tol: float = 0.01, max_acts_per_waypoint: int = 6):
        self.max_step = max_step
        self.tol = tol
        self.max_acts_per_waypoint = max_acts_per_waypoint
        self.start: list[float] | None = None
        self.index = 0
        self.acts_here = 0

    @property
    def complete(self) -> bool:
        return self.index >= len(MOTION_CHECK_WAYPOINTS)

    def next_action(self, ee: list[float], status: dict[str, Any]) -> dict[str, Any]:
        if self.start is None:
            self.start = list(ee)
        while not self.complete:
            offset, gripper = MOTION_CHECK_WAYPOINTS[self.index]
            goal = [self.start[i] + offset[i] for i in range(3)]
            prev_gripper = MOTION_CHECK_WAYPOINTS[self.index - 1][1] if self.index else gripper
            gripper_pending = gripper != prev_gripper and self.acts_here == 0
            arrived = max(abs(goal[i] - ee[i]) for i in range(3)) <= self.tol
            # A workspace limit can stop the arm short of a waypoint: move on after a cap.
            if (arrived and not gripper_pending) or self.acts_here >= self.max_acts_per_waypoint:
                self.index += 1
                self.acts_here = 0
                continue
            self.acts_here += 1
            delta = _clip_step(ee, goal, self.max_step)
            return {"hold": False, "arm": {"delta_pos": [round(d, 6) for d in delta], "gripper": gripper}}
        return {"hold": True}


def _has_scene_facts(status: dict[str, Any]) -> bool:
    backend = status.get("backend") or {}
    return all(key in backend for key in ("cube_pos", "target", "attached"))


async def run_scripted_episode(server_args: list[str]) -> dict[str, Any]:
    """Drive one full episode over MCP stdio and return the episode summary."""
    params = server_parameters(server_args)
    async with stdio_client(params) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            status = json_text(await session.call_tool("status", {}))
            handshake = status["handshake"]
            # first declared arm: robot0 on mock/LIBERO/T701, left on Isaac Sim
            arm_id, arm_cfg = next(iter(handshake["control_profile"]["arms"].items()))
            # the contract wants every configured arm in each act: hold the others with zero deltas
            hold_others = {a: {"delta_pos": [0.0, 0.0, 0.0]} for a in handshake["control_profile"]["arms"]}
            hold_others.pop(arm_id)
            max_step = min(arm_cfg["max_delta_pos_m"]) * 0.9
            budget = status["budgets"]["model_actions"]["limit"]

            if _has_scene_facts(status):
                policy: PickPlacePolicy | MotionCheckPolicy = PickPlacePolicy(max_step=max_step, tol=0.03)
            else:
                policy = MotionCheckPolicy(max_step=max_step)
            acts = 0
            while acts < budget:
                status = json_text(await session.call_tool("status", {}))
                if status["backend"].get("success"):
                    break
                obs = json_text(await session.call_tool("observe", {}))
                ee = obs["proprio"]["arms"][arm_id]["ee_pos"]
                action = policy.next_action(ee, status)
                if action["hold"]:
                    break
                arms = {**hold_others, arm_id: action["arm"]}
                feedback = json_text(await session.call_tool("act", {"arms": arms}))
                if feedback["outcome"] == "rejected":
                    if "budget" in (feedback.get("reason") or ""):
                        break
                    raise RuntimeError(f"scripted policy was rejected: {feedback.get('reason')}")
                acts += 1
                if feedback.get("episode_ended"):
                    break

            await session.call_tool("finish", {"reason": "script_complete"})
            final = json_text(await session.call_tool("status", {}))
            result = final.get("result", {})
            summary: dict[str, Any] = {"policy": "pick_place"}
            if isinstance(policy, MotionCheckPolicy):
                summary = {"policy": "motion_check", "motion_check_complete": policy.complete}
            return {
                **summary,
                "success": bool(result.get("success", False)),
                "reason": result.get("reason"),
                "stop_reason": final.get("stop_reason"),
                "model_actions_used": final["budgets"]["model_actions"]["used"],
                "model_actions_limit": final["budgets"]["model_actions"]["limit"],
            }


if __name__ == "__main__":  # pragma: no cover - manual smoke entry
    raise SystemExit("use the CLI: pai run ...")
