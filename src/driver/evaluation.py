"""Post-episode evidence. Reviewed identities never enter policy messages."""

import hashlib
import json


def request_profile(messages, schemas, reserve):
    """Describe the actual shortened request without copying prompt text or image data."""
    views = []
    height_reference = {}
    for message in messages:
        parts = message.get("content")
        if not isinstance(parts, list):
            continue
        for i, part in enumerate(parts):
            if part.get("type") == "text" and part.get("text", "").startswith("Current pinch center "):
                try:
                    height_reference = json.loads(part["text"].partition("\n")[2])
                except ValueError:
                    pass
            if part.get("type") != "image_url":
                continue
            label = parts[i-1].get("text", "") if i else ""
            if label.startswith("camera: "):
                name = label.removeprefix("camera: ")
            else:
                captions = ("Birdview candidates", "Wrist detail", "Front crops", "All current letters",
                            "Detail from")
                name = next((s for s in captions if label.startswith(s)), "other")
            views.append(name)
    return {
        "prompt_sha256": hashlib.sha256(messages[0]["content"].encode()).hexdigest(),
        "schemas_sha256": hashlib.sha256(
            json.dumps(schemas, sort_keys=True, separators=(",", ":")).encode()
        ).hexdigest(),
        "tools": [t["function"]["name"] for t in schemas],
        "views": views, "reserve": reserve,
        **({"height_reference": height_reference} if height_reference else {}),
    }


def selection_audit(events, success, cameras=(), review=None):
    """Split costs at the first transfer request and retain all attempted pairs."""
    before = after = prior = later = release = 0
    attempts, requests = [], []
    prepared = {}
    step = None
    for e in events:
        kind = e.get("type")
        if kind == "observe_result":
            step = e["meta"].get("step")
        elif kind in ("prepared", "inspection"):
            prepared = e
            step = e.get("step", step)
        elif kind == "assistant":
            tokens = (e.get("usage") or {}).get("total_tokens", 0)
            if e.get("request"):
                requests.append({**e["request"], "turn": e["turn"], "total_tokens": tokens})
            if attempts:
                after += tokens
            else:
                before += tokens
            for call in e.get("tool_calls", []):
                if call.get("name") not in ("transfer", "coordinated_transfer", "manipulate"):
                    continue
                try:
                    args = json.loads(call.get("arguments", "{}"))
                except (ValueError, TypeError):
                    args = {}
                if not isinstance(args, dict):
                    args = {}
                attempts.append({
                    "turn": e["turn"], "step": step,
                    "source": args.get("source"), "destination": args.get("destination"),
                    "cue": args.get("cue"), "alternative": args.get("alternative"),
                    "support_cue": args.get("support_cue"),
                    "contrast": args.get("contrast"), "uncertain": args.get("uncertain"),
                    "candidates": prepared.get("current_candidates", {}),
                    "visibility": prepared.get("visibility", {}),
                    "context_letters": prepared.get("context_letters", []),
                })
                if call["name"] == "coordinated_transfer":
                    attempts[-1]["moves"] = args.get("moves")
                    attempts[-1]["arrangement"] = args.get("arrangement", "separate")
                elif call["name"] == "manipulate":
                    attempts[-1].update(frame=args.get("frame"), steps=args.get("steps"), validated=False,
                                        choice=args.get("plan"))
        elif kind == "program" and attempts and attempts[-1]["turn"] == e["turn"]:
            attempt = attempts[-1]
            attempt.update(validated=True, schedule=e["schedule"], dependency=e["dependency"],
                           steps=e["steps"])
            if len(e["steps"]) == 2:
                attempt.update(source=e["steps"][0]["region"], destination=e["steps"][1]["region"])
        elif (kind == "adaptive_event" and e["skill"] == "manipulate" and attempts
              and attempts[-1]["turn"] == e["turn"]):
            attempts[-1].setdefault("stage", e["stage"][:256])
        elif kind == "paired_lift" and attempts:
            attempts[-1]["lift"] = e["checks"]
        elif kind == "wrist_depth_lift" and attempts:
            attempts[-1].setdefault("wrist_depth", []).append(e.get("evidence"))
        elif kind == "grasp_choice" and attempts:
            attempts[-1]["grasp"] = {k: e.get(k) for k in (
                "suggested", "selected", "scores", "height_m", "width_m", "jaw_travel_m"
            )}
        elif kind == "transfer_result" and attempts:
            attempts[-1]["stage"] = e["stage"]
        elif kind == "act_result" and e.get("outcome") != "rejected":
            if attempts:
                later += 1
            else:
                prior += 1
            release += int(e.get("phase") == "release")
        elif kind == "request_budget":
            step = e.get("step")
    result = {
        "native_success": success, "cameras": cameras, "attempts": attempts, "requests": requests,
        "tokens_through_request": before, "tokens_after_request": after,
        "actions_before_request": prior, "actions_from_request": later, "release_actions": release,
        "selection_review": "unknown",
    }
    if review and attempts:
        first = attempts[0]
        if [first["source"], first["destination"]] != review["pair"]:
            raise ValueError("Reviewed pair does not match this recording")
        result["selection_review"] = review["assessment"]
    return result
