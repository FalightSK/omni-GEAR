"""Post-episode evidence. Reviewed identities never enter policy messages."""

import json


def selection_audit(events, success, cameras=(), review=None):
    """Split costs at the first transfer request and retain all attempted pairs."""
    before = after = prior = later = release = 0
    attempts = []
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
            if attempts:
                after += tokens
            else:
                before += tokens
            for call in e.get("tool_calls", []):
                if call.get("name") not in ("transfer", "coordinated_transfer"):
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
                    "candidates": prepared.get("current_candidates", {}),
                    "visibility": prepared.get("visibility", {}),
                })
                if call["name"] == "coordinated_transfer":
                    attempts[-1]["moves"] = args.get("moves")
        elif kind == "paired_lift" and attempts:
            attempts[-1]["lift"] = e["checks"]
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
        "native_success": success, "cameras": cameras, "attempts": attempts,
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
