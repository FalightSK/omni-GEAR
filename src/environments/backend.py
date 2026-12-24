"""Backend interface: the only surface the Session talks to.

Hardware-portable by design (decision D-007): the Session never sees
environment names and never imports environment-specific code. Environment
adapters implement this interface; a real-robot backend plugs in by
implementing the same methods.

Contract references:
- docs/control-contract.md (action format, budgets, feedback)
- docs/architecture.md (adapter interface draft)
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any

# Frozen control-protocol version (docs/control-contract.md, v1).
CONTROL_PROTOCOL_VERSION = "pai-control-v1"


class ConfigError(Exception):
    """Raised when environment/task configuration is invalid."""


@dataclass(frozen=True)
class CameraSpec:
    name: str
    width: int
    height: int


@dataclass(frozen=True)
class ObservationProfile:
    cameras: tuple[CameraSpec, ...]
    frame: str
    depth: bool = False  # v1.1 (D-019): depth frames available for read_depth
    depth_image: bool = False  # dense colorized depth map images attached to observe
    depth_image_cameras: tuple[str, ...] = ()  # empty = all cameras when depth_image=True

    @property
    def camera_names(self) -> tuple[str, ...]:
        return tuple(c.name for c in self.cameras)

    def wants_depth_image(self, camera_name: str) -> bool:
        if not (self.depth and self.depth_image):
            return False
        return (not self.depth_image_cameras) or (camera_name in self.depth_image_cameras)


@dataclass(frozen=True)
class GripperSpec:
    mode: str  # "ratio" | "open_close" | "metric" | "hand_targets"
    tolerance: float


@dataclass(frozen=True)
class ArmProfile:
    arm_id: str
    max_delta_pos_m: tuple[float, float, float]  # per-axis action bounds (meters)
    max_delta_rot_rad: float
    gripper: GripperSpec
    orientation_lock: bool = False  # v1.5 (D-030): delta_quat rejected; servo holds orientation
    # Optional orientation-hold stiffness (rotation-channel gain), environment-
    # interpreted (D-037): None = the backend's stock hold behavior. On the
    # sim backend this overrides the OSC rotation kp (indices 3:6); stock
    # default is too soft to counter contact-induced drift (SNR ~1, D-032).
    orientation_kp: float | None = None
    # v1.5 (D-051): the orientation ANCHOR — the D-038 counterpart for the
    # rotation channel. With no delta_quat commanded, robosuite's OSC
    # re-baselines its orientation goal to the drifted pose every step
    # (damped floating, zero restoring torque), so contact torques tilt the
    # wrist freely (25->77 deg measured across holds). When enabled, acts
    # that command no rotation bias the target back toward the anchored
    # grasp orientation with a bounded corrective rotation (max per act).
    # The anchor arms at the episode's first act and re-arms on explicit
    # delta_quat acts. Parallel-grasp tasks need ~0 quaternion control —
    # the harness holds the down-facing wrist instead of the model.
    orientation_anchor: bool = False
    orientation_anchor_max_deg: float = 5.0


@dataclass(frozen=True)
class ControlProfile:
    arms: tuple[ArmProfile, ...]

    @property
    def arm_ids(self) -> tuple[str, ...]:
        return tuple(a.arm_id for a in self.arms)

    def arm(self, arm_id: str) -> ArmProfile:
        for a in self.arms:
            if a.arm_id == arm_id:
                return a
        raise KeyError(f"unknown arm id: {arm_id!r}")


@dataclass
class Observation:
    """One observation snapshot; frames are RGB uint8 arrays keyed by camera name."""

    step: int
    frames: dict[str, Any]  # camera name -> numpy uint8 array (h, w, 3)
    proprio: dict[str, Any]  # {"arms": {arm_id: {...}}}


@dataclass(frozen=True)
class ArmTarget:
    """A validated, composed absolute target for one arm (controller output)."""

    arm_id: str
    pos: tuple[float, float, float]
    quat_wxyz: tuple[float, float, float, float]
    gripper: float | None  # mode-specific value; None = hold


@dataclass(frozen=True)
class ArmFeedback:
    arm_id: str
    completed: bool
    ee_pos: tuple[float, float, float]
    ee_quat_wxyz: tuple[float, float, float, float]
    gripper_ratio: float | None  # None for modes without a ratio


@dataclass(frozen=True)
class ExecutionResult:
    completed: bool  # True when every arm reached its target within tolerance
    arms: dict[str, ArmFeedback]
    native_steps: int


class EpisodeBackend(ABC):
    """Adapter interface (see docs/architecture.md).

    Names follow the architecture draft: identity, control_profile,
    observation_profile, observe(), execute(), status(), ended(), result(),
    optional after_policy_action().
    """

    identity: Mapping[str, Any]
    control_profile: ControlProfile
    observation_profile: ObservationProfile

    @abstractmethod
    def observe(self) -> Observation: ...

    @abstractmethod
    def execute(self, targets: Mapping[str, ArmTarget]) -> ExecutionResult: ...

    @abstractmethod
    def status(self) -> Mapping[str, Any]: ...

    @abstractmethod
    def ended(self) -> bool: ...

    @abstractmethod
    def result(self) -> Mapping[str, Any]: ...


    def after_policy_action(self) -> str | None:
        """Optional budget callback called once per accepted policy action.

        Returns a stop reason, or None to continue (see architecture.md).
        The base implementation detects the NATIVE environment end (D-035):
        without it, a natively-terminated episode leaves stop_reason unset
        and the model's next act raises in the backend, crashing the driver
        and losing the recorded result.
        """
        if self.ended():
            return "environment_ended"
        return None

    def depth_query(self, camera: str, region: dict[str, int]) -> dict[str, Any]:
        """v1.1 (D-019): back-projected depth for a bounded pixel region.

        Answered from the SAVED observation (no physics advance). Returns a
        payload with world-frame 3D points and depth statistics; the Session
        validates region/budget generically and calls this for the
        environment-specific back-projection.
        """
        raise NotImplementedError("this environment does not provide depth")

    supports_reachability = False

    def check_reachability(self, arm: str, target_xyz: list[float]) -> dict[str, Any]:
        """Optional fixed-orientation IK estimate. Never moves the robot."""
        return {"outcome": "unsupported"}

    def camera_parameters(self) -> dict[str, Any] | None:
        """v1.3 (D-024): per-camera geometry for the briefing, or None.

        Computed from the live sim at session start (never hand-maintained):
        per camera — pos (world), image_right_world (X_cam), image_up_world
        (Y_cam), fovy_deg. Cameras that move note that their live pose
        arrives with every read_depth response. The Session merges this
        into briefing.scene.camera_parameters.
        """
        return None

    def placement_snapshot(self) -> dict[str, Any] | None:
        """Optional ground truth exclusively for offline replay, never policy feedback."""
        return None

    def set_live_frame_callback(  # noqa: B027 - optional hook for real-time video streaming
        self, cb: Callable[[int, Mapping[str, Any]], None] | None
    ) -> None:
        """Optional callback receiving (native_step, rgb_frames) during physics substeps."""  # noqa: B027

    def close(self) -> None:  # noqa: B027 - optional lifecycle hook, no-op default is intentional
        """Release resources; must be idempotent and never raise.

        Deliberately a no-op default: some adapters hold nothing that needs
        releasing, and forcing an abstract close would duplicate boilerplate.
        """  # noqa: B027
