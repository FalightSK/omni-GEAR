"""The v2 tool allowlist. No generic status, reference or depth dispatch."""

import base64
import json

from mcp.server.fastmcp import FastMCP, Image

from control import depthpro
from session.rgb import RGBControl


def _render(payload):
    images = payload.pop("cameras_b64", {})
    payload["camera_order"] = list(images)
    return [*[Image(data=base64.b64decode(data), format="png") for data in images.values()],
            json.dumps(payload, allow_nan=False)]


def build_rgb_mcp(session, free_volume=None, *, direct_only=False, camera_slide=False, wrist_view=False):
    if direct_only and free_volume is not None:
        raise ValueError("Direct control cannot accept a reach workspace")
    controller = RGBControl(session, free_volume, camera_slide=camera_slide, wrist_view=wrist_view)
    server = FastMCP("omni-GEAR", instructions="Use current RGB and robot feedback. World units are meters.")

    if camera_slide:
        @server.tool(name="observe")
        def slide_observe(frame: int | None = None, camera: str | None = None,
                          right_mm: int = 0, up_mm: int = 0) -> list:
            """No args: home views. Or give current frame, agentview or birdview and signed image-right/up
            offsets from home (10–120 mm total, four slides). One exposure only. Robot stays still.
            Recheck visibility yourself. A new view cannot authorize travel."""
            return _render(controller.observe(frame=frame, camera=camera, right_mm=right_mm, up_mm=up_mm))
    else:
        @server.tool()
        def observe() -> list:
            """Get synchronized RGB, frame number, capabilities, robot state and remaining budgets."""
            return _render(controller.observe())

    if depthpro.enabled():
        @server.tool(name="estimate_position")
        def estimate_z(frame: int, arm: str, camera: str, pixel: list[int], surface_pixel: list[int]) -> dict:
            """DepthPro2-B Z gap only. Use one wrist or overhead image. Give [x,y] pixels within that
            view from top left, target top and nearby bare tabletop respectively. No clearance guarantee."""
            return controller.estimate_height(frame, arm, camera, pixel=pixel, surface_pixel=surface_pixel)
    else:
        @server.tool()
        def estimate_position(frame: int, arm: str, camera: str,
                              target_height_mm: list[float] | None = None) -> dict:
            """Optional vertical gap only. Use wrist or birdview. Supply your rough target height above
            the work surface [low, high] in mm, or omit for EE height only. Positive gap means EE above
            target. No pixels, XYZ or object detection. This is not fingertip clearance."""
            return controller.estimate_height(frame, arm, camera, target_height_mm)

    if not direct_only:
        @server.tool()
        def reach(frame: int, arm: str, target_xyz: list[float], max_actions: int) -> list:
            """Choose a free-space endpoint using all views. Hold grip and rotation. Stop on contact change.
            Up to 12 bounded steps. No advance collision guarantee."""
            return _render(controller.reach(frame, arm, target_xyz, max_actions))

    def act(frame: int, arms: dict) -> list:
        """One direct action. Give all arms a delta_pos, optional delta_quat (wxyz) and gripper ratio."""
        return _render(controller.act(frame, arms))

    if wrist_view:
        act.__doc__ += (
            ' Compare all current views. For a safe inspection only, give one arm, e.g. '
            '{"robot0":{"wrist_mm":[10,0]}}. Translate the arm along wrist image right/up, '
            '1–20 mm total, preserving grip. This moves any payload too. Recheck all views after motion. '
            'Avoid hiding the target or destination. Stop if the move cannot be made safely.'
        )
    server.tool()(act)

    @server.tool()
    def finish(reason: str) -> dict:
        """End the episode with evidence of completion, blockage or a clarification request."""
        with controller.lock:
            return session.finish(reason)

    return server
