"""MCP server: exposes the session as model-facing tools.

Tools (control-contract v1.2): observe, act, status, finish, read_depth,
get_briefing. `read_reference` appears only when references are configured
(Phase 2). Transport is selectable: stdio (tests, CLI) or streamable-http
(interactive clients).
"""

from __future__ import annotations

import base64
import json
from typing import Any

from mcp.server.fastmcp import FastMCP, Image

from session.session import Session

INSTRUCTIONS = (
    "Physical AI Harness: you are controlling a robot arm in closed loop. "
    "Always call observe before act. Propose SMALL bounded end-effector deltas "
    "(meters; unit quaternions wxyz). Every configured arm must appear in every "
    "act. Check status for budgets. Call finish when the task is done or "
    "impossible."
)


def build_mcp(session: Session) -> FastMCP:
    if getattr(session, "rgb_control", False) is True:
        from server.rgb_mcp import build_rgb_mcp

        return build_rgb_mcp(session)
    mcp = FastMCP("pai", instructions=INSTRUCTIONS)

    if getattr(getattr(session, "backend", None), "supports_reachability", False):
        @mcp.tool()
        def check_reachability(arm: str, target_xyz: list[float]) -> dict:
            """Estimate fixed-orientation world XYZ reach in meters without moving. No collision test."""
            return session.check_reachability(arm, target_xyz)

    @mcp.tool()
    def observe() -> list:
        """Look at the scene right now (all cameras) without moving the robot.

        Returns camera images plus a JSON text block with step, world frame,
        and proprioception. Call this before act; keep observing after actions
        to track the scene.
        """
        payload = session.observe()
        images = [
            Image(data=base64.b64decode(b64), format="png")
            for b64 in payload.get("cameras_b64", {}).values()
        ]
        meta = {
            "step": payload["step"],
            "frame": payload["frame"],
            "proprio": payload["proprio"],
            "cameras": payload["cameras"],
        }
        return [*images, json.dumps(meta, ensure_ascii=False)]

    @mcp.tool()
    def act(arms: dict[str, dict[str, Any]]) -> dict:
        """Execute one bounded action and get feedback plus the next observation.

        arms: mapping of arm_id -> {delta_pos: [dx,dy,dz] meters in the world
        frame; delta_quat: optional [w,x,y,z] unit quaternion, left-multiplied;
        gripper: optional ratio 0..1}. Every configured arm must appear
        explicitly; use zero deltas and an unchanged gripper to hold.
        Out-of-bounds or malformed actions are rejected with actionable
        feedback and do not consume budget.
        """
        return session.act({"arms": arms})

    @mcp.tool()
    def status() -> dict:
        """Query session state: handshake, remaining budgets, and the final
        result once the episode has ended."""
        return session.status()

    @mcp.tool()
    def read_depth(camera: str, region: dict[str, int]) -> dict:
        """Query depth for a BOUNDED pixel region of the last observation (v1.4).

        camera: one of the session cameras. region: {x0, y0, x1, y1} pixel
        ints, at most 32x32 px. Returns back-projected world-frame 3D points
        (center + closest surface + downsampled grid), depth statistics in
        meters, the camera pose of the saved snapshot, and — under "rel" —
        the same points relative to the gripper pose at that observation
        (rel.center_3d_rel_ee / rel.closest_3d_rel_ee are directly usable as
        act delta_pos while the arm has not moved since the snapshot).
        center_on_robot / closest_on_robot flag surfaces that are part of the
        ROBOT ITSELF (e.g. its own arm in a birdview probe) — never treat
        those as scene objects. Answered from the saved observation — it does
        not move the robot or advance physics. Consumes the depth_queries
        budget.
        """
        return session.read_depth(camera, region)

    @mcp.tool()
    def get_briefing() -> dict:
        """Robot spec + action principle briefing (v1.1): read this BEFORE
        planning. Describes the robot, actuation characteristics, how act
        deltas are realized, camera views, and scene notes."""
        return {"briefing": session.briefing or {}}

    if session.reference is not None:

        @mcp.tool()
        def read_reference() -> dict:
            """Prevalidated demonstration reference for this task (v1.3):
            ordered text steps distilled from a successful demonstration.
            Delivered ONE time — read it before planning; later calls are
            rejected. Follow the steps in order, adapting to the live scene."""
            return session.read_reference()

    @mcp.tool()
    def finish(reason: str | None = None) -> dict:
        """End model control. The environment, not the model, judges success."""
        return session.finish(reason)

    return mcp


def serve(
    mcp: FastMCP,
    transport: str = "stdio",
    host: str = "127.0.0.1",
    port: int = 8765,
    log_level: str = "WARNING",
) -> None:
    """Block serving the MCP app over the chosen transport."""
    mcp.settings.log_level = log_level
    if transport == "stdio":
        mcp.run()
    elif transport == "streamable-http":
        mcp.settings.host = host
        mcp.settings.port = port
        mcp.run(transport="streamable-http")
    else:
        raise ValueError(f"unknown transport {transport!r}; expected 'stdio' or 'streamable-http'")
