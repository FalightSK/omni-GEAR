"""`pai` command-line interface.

Commands:
  pai run        -- drive one episode end-to-end via MCP with the scripted client
  pai mcp        -- launch the MCP server (stdio or streamable-http)
 pai summarize   -- print an episode's result.json summary
  pai doctor     -- preflight: load configs, build the backend, print the handshake
"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
from collections import Counter
from importlib import metadata
from pathlib import Path
from typing import Any

from cli.envfile import load_env_file
from cli.streak import checkpoint, gate_signature, resume_capped, verified_luna
from driver.evaluation import reviewed_pair, selection_audit
from environments.registry import load_episode
from recording.artifacts import RESULT_SCHEMA_VERSION, RecordingSink, write_json_atomic
from recording.events import EventEmitter
from recording.frames import frames_to_png
from session.reference import load_reference
from session.session import Budgets, Session


def _positive_seconds(value: str) -> int:
    seconds = int(value)
    if seconds <= 0:
        raise argparse.ArgumentTypeError("expected a positive number of seconds")
    return seconds


def _build_session(
    env: str | None,
    task: str | None,
    seed: int,
    out_dir: Path | None,
    max_model_actions: int | None,
    init_state_index: int = 0,
    reference: str | None = None,
    depth_images: bool | None = None,
    remote_url: str | None = None,
    viewer=None,
    idle_timeout_s: float | None = None,
    max_wall_seconds: int | None = None,
    limit_aware: bool = False,
    closed_loop: bool = False,
    rgb_control: bool = False,
):
    if rgb_control and (reference or remote_url or depth_images):
        raise ValueError("RGB control requires a local simulator without references or depth")
    if remote_url:
        if limit_aware or closed_loop:
            raise ValueError("Select joint tracking at the simulator, not on a remote connection")
        from environments.remote_backend import RemoteBackend

        backend = RemoteBackend(remote_url)
        raw_budgets = backend.budgets or {"model_actions": 40, "native_steps": 600, "wall_seconds": 600.0}
        briefing = backend.briefing
        cam_names = backend.observation_profile.camera_names
        resolved_task = str(task or backend.identity.get("task", ""))
    else:
        if not env or not task:
            raise ValueError("--env and --task are required unless --remote-url is set")
        bundle = load_episode(
            env, task, seed=seed, init_state_index=init_state_index, depth_images=depth_images,
            **({"rgb_only": True} if rgb_control else {}),
            **({"limit_aware": True} if limit_aware else {}),
            **({"closed_loop": True} if closed_loop else {}),
        )
        backend = bundle.backend
        raw_budgets = bundle.budgets
        briefing = bundle.briefing
        cam_names = bundle.observation_profile.camera_names
        resolved_task = task

    budgets = Budgets(
        model_actions=max_model_actions or int(raw_budgets.get("model_actions", 40)),
        native_steps=int(raw_budgets.get("native_steps", 600)),
        wall_seconds=min(float(raw_budgets.get("wall_seconds", 600.0)), max_wall_seconds or float("inf")),
        depth_queries=int(raw_budgets.get("depth_queries", 0)),
    )
    ref_package = load_reference(reference, resolved_task) if reference else None
    emitter = EventEmitter()
    sink = None
    if out_dir is not None:
        video_camera = cam_names[0] if cam_names else None
        sink = RecordingSink(out_dir, video_camera=video_camera)
        emitter.subscribe(sink.on_event)
        if not remote_url:
            versions = {}
            for package in ("mujoco", "robosuite", "libero", "numpy", "Pillow"):
                try:
                    versions[package] = metadata.version(package)
                except metadata.PackageNotFoundError:
                    continue
            write_json_atomic(out_dir / "runtime.json", {
                "config_sha256": bundle.config_sha256,
                "python": sys.version.split()[0],
                "packages": versions,
            })

    if viewer is not None:
        emitter.subscribe(viewer.on_event)

    session = Session(
        backend=backend,
        budgets=budgets,
        emitter=emitter,
        sink=sink,
        renderer=frames_to_png,
        briefing=None if rgb_control else briefing,
        rgb_control=rgb_control,
        reference=ref_package,
        on_frames=viewer.on_frames if viewer is not None else None,
        on_live_rgb=viewer.on_rgb_frames if viewer is not None else None,
    )
    from session.watchdog import EpisodeWatchdog

    watchdog = EpisodeWatchdog(
        session,
        wall_seconds=budgets.wall_seconds,
        idle_timeout_s=idle_timeout_s,
    )
    session.attach_watchdog(watchdog)
    watchdog.start()
    return session, sink, viewer


def _drive_leg(args: argparse.Namespace, out_dir: Path) -> dict:
    """One LLM episode: the MCP server subprocess + the driver. Returns the
    driver summary; the recorded result.json is reconciled here."""
    base_url = args.base_url or os.environ.get("PAI_LLM_BASE_URL", "https://api.openai.com/v1")
    model = args.model or os.environ.get("PAI_LLM_MODEL", "")
    api_key = (
        os.environ.get(args.api_key_env)
        or os.environ.get("PAI_LLM_API_KEY")
        or os.environ.get("OPENAI_API_KEY")
        or ""
    )
    if not api_key:
        print(
            f"error: no API key; set {args.api_key_env}, PAI_LLM_API_KEY, "
            "or OPENAI_API_KEY in the environment",
            file=sys.stderr,
        )
        return {"success": False, "reason": "no_api_key"}
    if not model:
        print("error: no model; pass --model or set PAI_LLM_MODEL", file=sys.stderr)
        return {"success": False, "reason": "no_model"}

    from driver.rgb_agent import POLICIES

    rgb = args.policy in POLICIES
    server_args = [
        sys.executable,
        "-m",
        "cli.main",
        "mcp",
        "--seed",
        str(args.seed),
        "--init-state-index",
        str(args.init_state_index),
        "--transport",
        "stdio",
        "--out-dir",
        str(out_dir),
    ]
    if getattr(args, "remote_url", None):
        server_args += ["--remote-url", args.remote_url]
    else:
        server_args += ["--env", args.env, "--task", args.task]
    if rgb:
        if args.reference or args.remote_url or getattr(args, "depth_images", False):
            raise ValueError("RGB policies require local RGB without references")
        server_args += ["--rgb-control", "--max-model-actions", str(min(args.max_model_actions or 40, 40)),
                        "--max-wall-seconds", str(min(args.max_wall_seconds or 180, 180))]
        if args.policy == "rgb_direct":
            server_args.append("--rgb-direct")
    if not rgb and args.max_model_actions is not None:
        server_args += ["--max-model-actions", str(args.max_model_actions)]
    if not rgb and args.max_wall_seconds is not None:
        server_args += ["--max-wall-seconds", str(args.max_wall_seconds)]
    if getattr(args, "limit_aware", False):
        if args.env != "t701" or args.remote_url:
            raise ValueError("--limit-aware requires a local T701 simulator")
        server_args.append("--limit-aware")
        if args.policy == "gear" or rgb:
            server_args.append("--closed-loop")
    if args.reference:
        server_args += ["--reference", args.reference]
    if getattr(args, "depth_images", False):
        server_args += ["--depth-images"]
    if getattr(args, "live", False):
        server_args += ["--live", "--live-port", str(getattr(args, "live_port", 8780))]

    from driver.llm_agent import run_llm_episode
    from driver.rgb_agent import run_rgb_episode

    try:
        summary = asyncio.run(
            (run_rgb_episode if rgb else run_llm_episode)(
                server_args,
                base_url=base_url,
                model=model,
                api_key=api_key,
                task_instruction=args.instruction or None,
                previous_request=getattr(args, "previous_request", None),
                policy=args.policy,
                episode_tokens=getattr(args, "episode_tokens", None),
                transcript_path=str(out_dir / "transcript.json"),
            )
        )
    except Exception as exc:  # noqa: BLE001 - report and reconcile below
        import traceback

        traceback.print_exc()
        print(f"error: episode failed: {exc}", file=sys.stderr)
        summary = {"success": False, "reason": f"episode_failed: {exc}"}

    if not (out_dir / "result.json").exists():
        write_json_atomic(
            out_dir / "result.json",
            {
                "schema_version": RESULT_SCHEMA_VERSION,
                "success": False,
                "reason": "no_result_recorded",
                "written_by": "cli_reconcile",
            },
        )
    return summary


def cmd_drive(args: argparse.Namespace) -> int:
    out_dir = Path(args.out_dir)
    if out_dir.exists():
        print(f"error: output directory must not already exist: {out_dir}", file=sys.stderr)
        return 2

    summary = _drive_leg(args, out_dir)

    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if summary.get("success") else 1


def aggregate_bench_legs(legs: list[dict[str, Any]], meta: dict[str, Any]) -> dict[str, Any]:
    """Aggregate per-leg records into a GPT-GEAR-style bench summary."""
    n = len(legs)
    successes = sum(1 for leg in legs if leg.get("success"))
    acts_list = [leg["model_actions"] for leg in legs if leg.get("model_actions") is not None]
    toks_list = [leg["total_tokens"] for leg in legs if leg.get("total_tokens") is not None]
    vlm_list = [leg["mean_vlm_ms"] for leg in legs if leg.get("mean_vlm_ms") is not None]
    sim_list = [leg["mean_sim_ms"] for leg in legs if leg.get("mean_sim_ms") is not None]
    walls = [leg["wall_seconds"] for leg in legs if leg.get("wall_seconds") is not None]

    stop_reasons: dict[str, int] = {}
    for leg in legs:
        sr = str(leg.get("stop_reason") or "unknown")
        stop_reasons[sr] = stop_reasons.get(sr, 0) + 1

    out: dict[str, Any] = {
        "schema_version": RESULT_SCHEMA_VERSION,
        **meta,
        "legs": n,
        "success_rate": round(successes / n, 4) if n else 0.0,
        "successes": successes,
        "mean_model_actions": round(sum(acts_list) / len(acts_list), 1) if acts_list else None,
        "mean_tokens": round(sum(toks_list) / len(toks_list), 1) if toks_list else None,
        "mean_vlm_ms": round(sum(vlm_list) / len(vlm_list), 2) if vlm_list else None,
        "mean_sim_ms": round(sum(sim_list) / len(sim_list), 2) if sim_list else None,
        "total_wall_seconds": round(sum(walls), 1) if walls else None,
        "stop_reasons": stop_reasons,
        "legs_detail": legs,
    }
    for metric in ("phase_actions", "phase_turns", "phase_tokens"):
        totals = Counter()
        for leg in legs:
            totals.update(leg.get(metric) or {})
        out[metric] = dict(totals)
    tasks_seen = sorted({str(leg["task"]) for leg in legs if leg.get("task")})
    if len(tasks_seen) > 1:
        by_task: dict[str, Any] = {}
        for t in tasks_seen:
            sub = [leg for leg in legs if str(leg.get("task")) == t]
            t_succ = sum(1 for leg in sub if leg.get("success"))
            t_acts = [leg["model_actions"] for leg in sub if leg.get("model_actions") is not None]
            t_toks = [leg["total_tokens"] for leg in sub if leg.get("total_tokens") is not None]
            by_task[t] = {
                "legs": len(sub),
                "successes": t_succ,
                "success_rate": round(t_succ / len(sub), 4) if sub else 0.0,
                "mean_model_actions": round(sum(t_acts) / len(t_acts), 1) if t_acts else None,
                "mean_tokens": round(sum(t_toks) / len(t_toks), 1) if t_toks else None,
            }
        out["by_task"] = by_task
    return out


LIBERO_THREE_SCENES = ("libero_spatial/0", "libero_object/1", "libero_90/27")


def cmd_bench(args: argparse.Namespace) -> int:
    """D-054/roadmap: the GPT-GEAR-style aggregate — N legs across tasks, one report."""
    out_root = Path(args.out_root)
    if args.max_episodes is not None and (not args.verify_sol or not 2 <= args.max_episodes <= 13):
        raise SystemExit("--max-episodes requires --verify-sol and a total of 2 through 13 including SOL")
    if args.resume_capped and args.max_episodes is None:
        raise SystemExit("--resume-capped needs an explicitly increased --max-episodes")
    if out_root.exists() and not args.resume_capped:
        print(f"error: output root must not already exist: {out_root}", file=sys.stderr)
        return 2
    task_list = (
        [t.strip() for t in args.tasks.split(",") if t.strip()]
        if getattr(args, "tasks", None)
        else [args.task]
    )
    if args.three_scenes:
        if args.env != "libero" or args.remote_url or args.tasks or args.task or args.reference:
            raise SystemExit("--three-scenes requires --env libero and no task, reference or remote URL")
        task_list = list(LIBERO_THREE_SCENES)
    sequential = args.require_streak or args.vary_states
    if sequential and (
        args.legs < 1 or not task_list or not all(task_list) or args.reference or args.remote_url
        or args.init_state_index < 0 or len(set(task_list)) != len(task_list)
    ):
        raise SystemExit("Sequential states need unique local tasks, positive legs and no references")
    if args.vary_states and (args.instruction or not args.model):
        raise SystemExit("--vary-states requires an explicit model and the original task instruction")
    if args.verify_sol:
        if (
            not args.require_streak or args.env != "libero" or args.model != "gpt-6-luna"
            or args.legs != 3 or len(task_list) != 4 or tuple(task_list[1:]) != LIBERO_THREE_SCENES
            or args.instruction or args.seed != 0 or args.init_state_index != 0
            or args.policy != "assisted" or not args.depth_images
            or args.max_model_actions != 40 or args.max_wall_seconds != 180
            or int(os.environ.get("PAI_LLM_EPISODE_TOKENS", "500000")) != 75000
            or int(os.environ.get("PAI_LLM_IMAGE_WINDOW", "1")) != 1
            or os.environ.get("PAI_LLM_PROVIDER_PREFIX")
        ):
            raise SystemExit("--verify-sol requires the frozen four-task Luna protocol in docs/testing.md")
        args.episode_tokens = 75000
    signature = gate_signature(args) if args.max_episodes else None
    if args.resume_capped:
        legs = resume_capped(out_root, args, task_list, signature)
    else:
        out_root.mkdir(parents=True)
        legs = []
    # Reserve the diagnostic before launching any Luna episode. The limit
    # includes prior successful episodes when an approved streak resumes.
    primary_limit = args.max_episodes - 1 if args.max_episodes else len(task_list) * args.legs
    episode_tokens = (getattr(args, "episode_tokens", None)
                      or int(os.environ.get("PAI_LLM_EPISODE_TOKENS", "500000")))
    from driver.agent import ATOMIC_POLICIES, ATOMIC_TOKEN_LIMIT

    if args.policy in (*ATOMIC_POLICIES, "rgb_direct", "rgb_reach"):
        episode_tokens = min(episode_tokens, ATOMIC_TOKEN_LIMIT)
    invalid_record = False
    success = True
    leg_idx = 0
    for task_name in task_list:
        for i in range(1, args.legs + 1):
            leg_idx += 1
            if leg_idx <= len(legs) or leg_idx > primary_limit:
                continue
            leg_dir = (
                out_root / f"leg_{leg_idx:02d}"
                if len(task_list) == 1
                else out_root / f"{str(task_name).replace('/', '_')}_leg_{i:02d}"
            )
            args_for_leg = argparse.Namespace(**vars(args))
            args_for_leg.task = task_name
            if args.three_scenes or sequential:
                args_for_leg.init_state_index += i - 1
            print(f"--- bench [{task_name}] leg {i}/{args.legs} -> {leg_dir} ---", flush=True)
            summary = _drive_leg(args_for_leg, leg_dir)
            result: dict[str, Any] = {}
            metrics: dict[str, Any] = {}
            try:
                result = json.loads((leg_dir / "result.json").read_text(encoding="utf-8"))
            except Exception:  # noqa: BLE001 - the aggregate tolerates a missing result
                pass
            try:
                metrics = json.loads((leg_dir / "driver_metrics.json").read_text(encoding="utf-8"))
            except Exception:  # noqa: BLE001
                pass
            budgets = result.get("budgets", {})
            telemetry = result.get("telemetry") or {}
            acts = budgets.get("model_actions", {}).get("used")
            native = budgets.get("native_steps", {}).get("used")
            wall = budgets.get("wall_seconds", {}).get("elapsed")
            identity = result.get("identity") or {}
            identity_ok = (
                identity.get("task") == task_name
                and identity.get("init_state_index") == args_for_leg.init_state_index
                and identity.get("seed") == args.seed
            )
            if sequential:
                success = result.get("success") is True and identity_ok
            else:
                success = bool(result.get("success", summary.get("success", False)))
            legs.append(
                {
                    "leg": leg_idx,
                    "init_state_index": args_for_leg.init_state_index,
                    "task": task_name,
                    "dir": str(leg_dir),
                    "success": success,
                    "stop_reason": (
                        metrics.get("driver_stop_reason")
                        or result.get("stop_reason")
                        or summary.get("reason")
                    ),
                    "model_actions": acts,
                    "native_steps": native,
                    "wall_seconds": wall,
                    "total_tokens": metrics.get("total_tokens", summary.get("total_tokens")),
                    "mean_vlm_ms": metrics.get("mean_vlm_ms", summary.get("mean_vlm_ms")),
                    "mean_sim_ms": telemetry.get("mean_sim_ms"),
                    "identity_ok": identity_ok,
                    "model_used": metrics.get("model"),
                    "depth_reads": budgets.get("depth_queries", {}).get("used"),
                    "requests": len((metrics.get("selection") or {}).get("requests", [])),
                    "prompt_sha256": metrics.get("system_prompt_sha256"),
                    "selection": metrics.get("selection"),
                    "phase_actions": metrics.get("phase_actions"),
                    "phase_turns": metrics.get("phase_turns"),
                    "phase_tokens": metrics.get("phase_tokens"),
                }
            )
            if args.policy in ("rgb_direct", "rgb_reach") and not metrics.get("usage_complete"):
                invalid_record = True
            elif sequential and args.model and not args.verify_sol:
                leg = legs[-1]
                count = leg["total_tokens"]
                invalid_record = (
                    not identity_ok or type(result.get("success")) is not bool
                    or leg["model_used"] != args.model
                    or type(count) is not int or not 0 < count <= episode_tokens
                    or (leg["stop_reason"] or "").startswith(
                        ("episode_failed", "chat_http_", "token_usage_unavailable")
                    )
                )
            if invalid_record or (args.verify_sol and not verified_luna(legs[-1])):
                legs[-1]["native_success"] = result.get("success")
                legs[-1]["success"] = success = False
            print(
                f"    leg {leg_idx}: success={legs[-1]['success']} stop={legs[-1]['stop_reason']}"
                f" acts={acts} native={native}",
                flush=True,
            )

            if invalid_record or (args.require_streak and not success):
                break
        if invalid_record or (args.require_streak and not success):
            break

    aggregate = aggregate_bench_legs(
        legs,
        {
            "task": task_list[0] if len(task_list) == 1 else task_list,
            "reference": args.reference,
            "policy": args.policy,
            "model": args.model or os.environ.get("PAI_LLM_MODEL"),
            "max_model_actions": args.max_model_actions,
            "max_wall_seconds": args.max_wall_seconds,
            "episode_tokens": episode_tokens,
            "depth_images": args.depth_images,
            "limit_aware": getattr(args, "limit_aware", False),
            "closed_loop": (getattr(args, "limit_aware", False)
                            and args.policy in ("gear", "rgb_direct", "rgb_reach")),
            "instruction": args.instruction or None,
            "seed": args.seed,
            "init_state_index": args.init_state_index,
        },
    )
    if args.require_streak:
        aggregate["required_per_task"] = args.legs
        aggregate["streak_passed"] = aggregate["successes"] == len(task_list) * args.legs
    if args.vary_states:
        aggregate["vary_states"] = True
        aggregate["states_complete"] = len(legs) == primary_limit and not invalid_record
    if invalid_record:
        aggregate["invalid_record"] = legs[-1]["leg"]
    if args.max_episodes:
        aggregate["max_episodes"] = args.max_episodes
        if success and not aggregate["streak_passed"]:
            aggregate["budget_pause"] = checkpoint(out_root, signature, legs, args.max_episodes)
            aggregate["sol_check"] = {"skipped": "episode ceiling reached before failure or 12/12"}
            write_json_atomic(out_root / "bench_summary.json", aggregate)
            print(f"Paused after {len(legs)} Luna successes at the episode ceiling. Gate incomplete.")
            return 3
    write_json_atomic(out_root / "bench_summary.json", aggregate)

    if args.verify_sol:
        aggregate["sol_check"] = _verify_sol(args, aggregate, out_root)
        write_json_atomic(out_root / "bench_summary.json", aggregate)
    print(json.dumps({k: v for k, v in aggregate.items() if k != "legs_detail"}, indent=2))
    return 0 if not invalid_record and aggregate.get("streak_passed", True) else 1


def _verify_sol(args, aggregate, root):
    """One separate check. Never feed SOL outcomes back into Luna's native streak."""
    legs = aggregate["legs_detail"]
    if not all(verified_luna(leg) for leg in legs):
        return {"skipped": "unverified Luna run or infrastructure failure"}
    passed = aggregate["streak_passed"]
    target = legs[0] if passed else legs[-1]
    check = argparse.Namespace(**vars(args))
    check.tasks = None
    check.task = target["task"]
    check.init_state_index = target["init_state_index"]
    check.model, check.episode_tokens, check.legs = "gpt-6.1-sol", 150000, 1
    check.out_root = str(root / "sol")
    check.verify_sol = False
    check.max_episodes = None
    check.resume_capped = False
    cmd_bench(check)
    report = json.loads((root / "sol" / "bench_summary.json").read_text(encoding="utf-8"))
    return {
        "trigger": "luna_12_of_12" if passed else "luna_failure",
        "report": "sol/bench_summary.json",
        "leg": report["legs_detail"][0],
    }


def cmd_run(args: argparse.Namespace) -> int:
    out_dir = Path(args.out_dir)
    if out_dir.exists():
        print(f"error: output directory must not already exist: {out_dir}", file=sys.stderr)
        return 2

    server_args = [
        sys.executable,
        "-m",
        "cli.main",
        "mcp",
        "--seed",
        str(args.seed),
        "--init-state-index",
        str(args.init_state_index),
        "--transport",
        "stdio",
        "--out-dir",
        str(out_dir),
    ]
    if getattr(args, "remote_url", None):
        server_args += ["--remote-url", args.remote_url]
    else:
        server_args += ["--env", args.env, "--task", args.task]
    if args.max_model_actions is not None:
        server_args += ["--max-model-actions", str(args.max_model_actions)]
    if getattr(args, "depth_images", False):
        server_args += ["--depth-images"]
    if getattr(args, "live", False):
        server_args += ["--live", "--live-port", str(getattr(args, "live_port", 8780))]

    from driver.replay import run_scripted_episode

    try:
        summary = asyncio.run(run_scripted_episode(server_args))
    except Exception as exc:  # noqa: BLE001 - report and reconcile below
        print(f"error: episode failed: {exc}", file=sys.stderr)
        summary = {"success": False, "reason": f"episode_failed: {exc}"}

    # Reconciliation: the server writes result.json when the episode ends; if
    # the client never got that far, record an explicit failure result.
    if not (out_dir / "result.json").exists():
        write_json_atomic(
            out_dir / "result.json",
            {
                "schema_version": RESULT_SCHEMA_VERSION,
                "success": False,
                "reason": "no_result_recorded",
                "written_by": "cli_reconcile",
            },
        )

    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if summary.get("success") else 1


def cmd_mcp(args: argparse.Namespace) -> int:
    out_dir = Path(args.out_dir) if args.out_dir else None
    viewer = None
    if getattr(args, "live", False):
        from recording.live_viewer import LiveViewerServer

        viewer = LiveViewerServer(port=args.live_port, run_dir=out_dir)
        viewer.start()
        print(f"Live viewer: {viewer.url} (loading scene)", file=sys.stderr, flush=True)
    try:
        return _serve_session(args, out_dir, viewer)
    finally:
        if viewer is not None:
            viewer.stop()


def _serve_session(args, out_dir, viewer):
    workspace = None
    direct_only = getattr(args, "rgb_direct", False)
    camera_slide = getattr(args, "camera_slide", False)
    wrist_view = getattr(args, "wrist_view", False)
    if wrist_view and (not args.rgb_control or args.reviewed_workspace or camera_slide
                       or args.env not in ("libero", "t701")):
        raise ValueError("--wrist-view requires local RGB control without camera slides or fixtures")
    if camera_slide and (not args.rgb_control or args.reviewed_workspace
                         or args.env not in ("libero", "t701")):
        raise ValueError("--camera-slide requires local LIBERO or T701 RGB control without a fixture")
    if direct_only and (not args.rgb_control or args.reviewed_workspace):
        raise ValueError("--rgb-direct requires --rgb-control without a reviewed workspace")
    if getattr(args, "reviewed_workspace", None):
        if not args.rgb_control:
            raise ValueError("--reviewed-workspace requires --rgb-control")
        from session.rgb import ReviewedWorkspace

        workspace = ReviewedWorkspace(json.loads(args.reviewed_workspace.read_text(encoding="utf-8")))
    session, sink, viewer = _build_session(
        args.env,
        args.task,
        args.seed,
        out_dir,
        args.max_model_actions,
        args.init_state_index,
        reference=args.reference,
        max_wall_seconds=args.max_wall_seconds,
        depth_images=True if getattr(args, "depth_images", False) else None,
        remote_url=getattr(args, "remote_url", None),
        limit_aware=getattr(args, "limit_aware", False),
        closed_loop=getattr(args, "closed_loop", False),
        rgb_control=getattr(args, "rgb_control", False),
        viewer=viewer,
    )
    from server.mcp_server import build_mcp, serve

    if workspace is None and not direct_only and not camera_slide and not wrist_view:
        mcp = build_mcp(session)
    else:
        from server.rgb_mcp import build_rgb_mcp

        if out_dir is not None and workspace is not None:
            write_json_atomic(out_dir / "reviewed_workspace.json", workspace.profile)
        mcp = build_rgb_mcp(session, workspace, direct_only=direct_only,
                            camera_slide=camera_slide, wrist_view=wrist_view)
    try:
        serve(mcp, transport=args.transport, host=args.host, port=args.port, log_level=args.log_level)
    finally:
        if session.active:
            session.finish("mcp_server_exit")
        if sink is not None:
            sink.close()
    return 0


def cmd_sim_serve(args: argparse.Namespace) -> int:
    from environments.remote_backend import SimBridgeServer

    bundle = load_episode(
        args.env,
        args.task,
        seed=args.seed,
        init_state_index=args.init_state_index,
        depth_images=True if getattr(args, "depth_images", False) else None,
    )
    bridge = SimBridgeServer(
        bundle.backend,
        briefing=bundle.briefing,
        budgets=bundle.budgets,
        host=args.host,
        port=args.port,
    )
    url = bridge.start()
    print(f"Sim bridge serving {args.env}/{args.task} at {url}", flush=True)
    try:
        bridge.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop()
        bundle.backend.close()
    return 0


def cmd_replay(args: argparse.Namespace) -> int:
    from driver.trajectory import replay_recording

    if args.report and args.report.exists():
        print(f"report already exists: {args.report}", file=sys.stderr)
        return 2
    reports = []
    for path in args.recordings:
        try:
            report = replay_recording(path, legacy_measured_gripper=args.legacy_measured_gripper,
                                      probe_release=args.probe_release, probe_placement=args.probe_placement,
                                      probe_retention=args.probe_retention, probe_pads=args.probe_pads)
        except (KeyError, ValueError, OSError, RuntimeError) as exc:
            report = {"matched": False, "error": str(exc)}
        reports.append({"recording": str(path), **report})
        print(f"{path}: matched={report['matched']}", file=sys.stderr, flush=True)
    if args.report:
        args.report.write_text(json.dumps(reports, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(reports, indent=2))
    return 0 if all(report["matched"] for report in reports) else 1


def cmd_summarize(args: argparse.Namespace) -> int:
    out_dir = Path(args.out_dir)
    result_path = out_dir / "result.json"
    if not result_path.exists():
        print(f"error: no result.json under {out_dir}", file=sys.stderr)
        return 2
    result = json.loads(result_path.read_text(encoding="utf-8"))

    decisions = out_dir / "decisions.jsonl"
    n_events = 0
    if decisions.exists():
        with decisions.open("r", encoding="utf-8") as f:
            n_events = sum(1 for line in f if line.strip())

    transcript = out_dir / "transcript.json"
    audit = None
    if transcript.exists():
        review = None
        if getattr(args, "review", None):
            reviews = json.loads(Path(args.review).read_text(encoding="utf-8"))
            review = reviews[f"{out_dir.parent.name}/{out_dir.name}"]
        handshake = out_dir / "handshake.json"
        meta = json.loads(handshake.read_text(encoding="utf-8")) if handshake.exists() else {}
        regions = review and "initial_cameras" in review
        audit = selection_audit(
            json.loads(transcript.read_text(encoding="utf-8")), result.get("success"),
            meta.get("observation_profile", {}).get("cameras", []), None if regions else review,
        )
        if regions:
            audit["selection_review"] = reviewed_pair(out_dir, audit["initial_pair"], review)
    obs_dir = out_dir / "observations"
    n_obs = len(list(obs_dir.iterdir())) if obs_dir.is_dir() else 0

    print(json.dumps(
        {
            "identity": result.get("identity"),
            "success": result.get("success"),
            "reason": result.get("reason"),
            "stop_reason": result.get("stop_reason"),
            "budgets": result.get("budgets"),
            "counts": result.get("counts"),
            "events": n_events,
            "observations_saved": n_obs,
            "selection": audit,
            "artifacts": result.get("artifacts"),
        },
        indent=2,
        ensure_ascii=False,
    ))
    return 0 if result.get("success") else 1


def cmd_doctor(args: argparse.Namespace) -> int:
    bundle = load_episode(args.env, args.task, seed=0, init_state_index=0)
    backend = bundle.backend
    obs = backend.observe()
    print(json.dumps(
        {
            "ok": True,
            "identity": dict(backend.identity),
            "protocol_version": "pai-control-v1",
            "arms": bundle.control_profile.arm_ids,
            "cameras": bundle.observation_profile.camera_names,
            "budgets": bundle.budgets,
            "observation_shapes": {k: list(v.shape) for k, v in obs.frames.items()},
        },
        indent=2,
        ensure_ascii=False,
    ))
    backend.close()
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="pai", description="Physical AI Harness")
    sub = parser.add_subparsers(dest="command", required=True)

    playground = sub.add_parser("serve", help="local simulation playground")
    playground.add_argument("--port", type=int, default=8780)
    from cli.playground import serve

    playground.set_defaults(func=serve)

    p_run = sub.add_parser("run", help="run one episode end-to-end via MCP (scripted client)")
    p_run.add_argument("--env", default=None, help="environment name, e.g. mock")
    p_run.add_argument("--task", default=None, help="task name, e.g. mock_pick_place")
    p_run.add_argument("--remote-url", default=None, help="connect to a running `pai sim-serve` URL")
    p_run.add_argument("--out-dir", required=True, help="episode output directory (must not exist)")
    p_run.add_argument("--seed", type=int, default=0)
    p_run.add_argument("--init-state-index", type=int, default=0)
    p_run.add_argument("--max-model-actions", type=int, default=None)
    p_run.add_argument("--depth-images", action="store_true", help="attach colorized depth maps to observe")
    p_run.add_argument("--live", action="store_true", help="start localhost MJPEG + SSE live viewer")
    p_run.add_argument("--live-port", type=int, default=8780)
    p_run.set_defaults(func=cmd_run)

    p_drive = sub.add_parser("drive", help="run one episode with an LLM policy (OpenAI-compatible API)")
    p_drive.add_argument("--env", default=None)
    p_drive.add_argument("--task", default=None)
    p_drive.add_argument("--remote-url", default=None, help="connect to a running `pai sim-serve` URL")
    p_drive.add_argument("--out-dir", required=True, help="episode output directory (must not exist)")
    p_drive.add_argument("--seed", type=int, default=0)
    p_drive.add_argument("--init-state-index", type=int, default=0)
    p_drive.add_argument("--max-model-actions", type=int, default=None)
    p_drive.add_argument("--base-url", default=None, help="default: PAI_LLM_BASE_URL or https://api.openai.com/v1")
    p_drive.add_argument("--model", default=None, help="sol-luna for adaptive or model_planned")
    p_drive.add_argument(
        "--api-key-env",
        default="PAI_LLM_API_KEY",
        help="env var holding the API key (default PAI_LLM_API_KEY; OPENAI_API_KEY also checked)",
    )
    p_drive.add_argument(
        "--instruction", default=None, help="override the task instruction sent to the model"
    )
    p_drive.add_argument("--previous-request", help="Prior user request in the same running scene")
    p_drive.add_argument(
        "--reference",
        default=None,
        help="reference package name (configs/references/<name>.json) or path; enables read_reference",
    )
    p_drive.add_argument("--depth-images", action="store_true", help="attach colorized depth maps to observe")
    p_drive.add_argument("--live", action="store_true", help="start localhost MJPEG + SSE live viewer")
    p_drive.add_argument("--live-port", type=int, default=8780)
    p_drive.set_defaults(func=cmd_drive)

    # D-054/roadmap: the aggregate bench — N legs, one report
    p_bench = sub.add_parser("bench", help="run N LLM legs and aggregate the rate")
    p_bench.add_argument("--env", default=None)
    p_bench.add_argument("--task", default=None)
    p_bench.add_argument(
        "--three-scenes", action="store_true",
        help="LIBERO bowl, cream cheese and wine rack, consecutive initial states per task",
    )
    p_bench.add_argument("--tasks", default=None, help="comma-separated task list for multi-task bench")
    p_bench.add_argument("--remote-url", default=None, help="connect to a running `pai sim-serve` URL")
    p_bench.add_argument("--out-root", required=True, help="parent dir; legs land in leg_01..leg_N")
    sequence = p_bench.add_mutually_exclusive_group()
    sequence.add_argument("--require-streak", action="store_true",
                          help="Advance initial states and stop on the first unconfirmed native success")
    sequence.add_argument("--vary-states", action="store_true",
                          help="Measure consecutive states including failures. Stop on invalid evidence")
    p_bench.add_argument("--verify-sol", action="store_true",
                         help="Run one separate SOL episode after Luna passes 12/12 or fails a state")
    p_bench.add_argument("--max-episodes", type=int, default=None,
                         help="Ceiling for the whole --verify-sol gate, including one reserved SOL episode")
    p_bench.add_argument("--resume-capped", action="store_true",
                         help="Continue an unchanged budget-paused gate with a larger approved ceiling")
    p_bench.add_argument("--legs", type=int, default=3)
    p_bench.add_argument("--seed", type=int, default=0)
    p_bench.add_argument("--init-state-index", type=int, default=0)
    p_bench.add_argument("--max-model-actions", type=int, default=None)
    p_bench.add_argument("--base-url", default=None, help="default: PAI_LLM_BASE_URL or https://api.openai.com/v1")
    p_bench.add_argument("--model", default=None, help="sol-luna for adaptive or model_planned")
    p_bench.add_argument(
        "--api-key-env",
        default="PAI_LLM_API_KEY",
        help="env var holding the API key (default PAI_LLM_API_KEY; OPENAI_API_KEY also checked)",
    )
    p_bench.add_argument(
        "--instruction", default=None, help="override the task instruction sent to the model"
    )
    p_bench.add_argument(
        "--reference",
        default=None,
        help="reference package name (configs/references/<name>.json) or path; enables read_reference",
    )
    p_bench.add_argument("--depth-images", action="store_true", help="attach colorized depth maps to observe")
    p_bench.add_argument("--live", action="store_true", help="start localhost MJPEG + SSE live viewer")
    p_bench.add_argument("--live-port", type=int, default=8780)
    p_bench.set_defaults(func=cmd_bench)

    p_mcp = sub.add_parser("mcp", help="launch the MCP server")
    p_mcp.add_argument("--env", default=None)
    p_mcp.add_argument("--task", default=None)
    p_mcp.add_argument("--remote-url", default=None, help="connect to a running `pai sim-serve` URL")
    p_mcp.add_argument("--out-dir", default=None, help="enable recording when given")
    p_mcp.add_argument("--seed", type=int, default=0)
    p_mcp.add_argument("--init-state-index", type=int, default=0)
    p_mcp.add_argument("--max-model-actions", type=int, default=None)
    p_mcp.add_argument(
        "--reference",
        default=None,
        help="reference package name (configs/references/<name>.json) or path; enables read_reference",
    )
    p_mcp.add_argument("--depth-images", action="store_true", help="attach colorized depth maps to observe")
    p_mcp.add_argument("--rgb-control", action="store_true", help="experimental v2 RGB-only MCP")
    p_mcp.add_argument("--camera-slide", action="store_true", help="offline camera slide via observe")
    p_mcp.add_argument("--wrist-view", action="store_true", help="offline arm motion in wrist image axes")
    p_mcp.add_argument("--rgb-direct", action="store_true", help="direct control without reach")
    p_mcp.add_argument("--reviewed-workspace", type=Path,
                       help="offline only: reviewed static clearance for one empty reach")
    p_mcp.add_argument("--live", action="store_true", help="start localhost MJPEG + SSE live viewer")
    p_mcp.add_argument("--live-port", type=int, default=8780)
    p_mcp.add_argument("--transport", choices=["stdio", "streamable-http"], default="stdio")
    p_mcp.add_argument("--host", default="127.0.0.1")
    p_mcp.add_argument("--port", type=int, default=8765)
    p_mcp.add_argument("--log-level", choices=["DEBUG", "INFO", "WARNING", "ERROR"], default="WARNING")
    for command in (p_drive, p_bench):
        command.add_argument("--policy",
                             choices=("assisted", "minimal", "adaptive", "model_planned", "agent",
                                      "principles", "raw", "gear", "rgb_direct", "rgb_reach"),
                             default="assisted")
    for command in (p_drive, p_bench, p_mcp):
        command.add_argument("--limit-aware", action="store_true",
                             help="Use experimental joint-limit-aware tracking on local T701")
        command.add_argument("--max-wall-seconds", type=_positive_seconds, default=None)
    p_mcp.add_argument("--closed-loop", action="store_true",
                       help="Enable bounded free-space corrections with --limit-aware")
    p_mcp.set_defaults(func=cmd_mcp)

    p_sim = sub.add_parser("sim-serve", help="serve an EpisodeBackend over localhost HTTP")
    p_sim.add_argument("--env", required=True)
    p_sim.add_argument("--task", required=True)
    p_sim.add_argument("--seed", type=int, default=0)
    p_sim.add_argument("--init-state-index", type=int, default=0)
    p_sim.add_argument("--depth-images", action="store_true")
    p_sim.add_argument("--host", default="127.0.0.1")
    p_sim.add_argument("--port", type=int, default=8795)
    p_sim.set_defaults(func=cmd_sim_serve)

    p_replay = sub.add_parser("replay", help="check recorded actions or pre-motion depth probes offline")
    p_replay.add_argument("recordings", type=Path, nargs="+")
    p_replay.add_argument("--report", type=Path)
    p_replay.add_argument(
        "--legacy-measured-gripper", action="store_true",
        help="diagnostic only: substitute measured opening for omitted gripper commands",
    )
    probes = p_replay.add_mutually_exclusive_group()
    probes.add_argument("--probe-pads", help="audit T701 matching, exchange or cube:pad by initial side")
    probes.add_argument(
        "--probe-release", action="store_true",
        help="after matched LIBERO success, test withdrawal offline without changing the recorded score",
    )
    probes.add_argument(
        "--probe-placement", action="store_true",
        help="audit release, withdrawal and load-bearing stability on a matched disposable replay",
    )
    probes.add_argument(
        "--probe-retention", action="store_true",
        help="audit a sliding fixture after evaluator withdrawal and one second without contact",
    )
    p_replay.set_defaults(func=cmd_replay)

    p_sum = sub.add_parser("summarize", help="print an episode summary")
    p_sum.add_argument("out_dir")
    p_sum.add_argument("--review", help="Offline reviewed pairs keyed by campaign/leg")
    p_sum.set_defaults(func=cmd_summarize)

    p_doc = sub.add_parser("doctor", help="preflight check for an environment/task")
    p_doc.add_argument("--env", required=True)
    p_doc.add_argument("--task", required=True)
    p_doc.set_defaults(func=cmd_doctor)

    return parser


def main(argv: list[str] | None = None) -> int:
    load_env_file()
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
