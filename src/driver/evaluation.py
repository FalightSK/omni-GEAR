"""Post-episode evidence. Reviewed identities never enter policy messages."""

import hashlib
import json
import math


def initial_pair(events):
    """First explicit pair before any motion. Never substitute later corrections."""
    patches = {}
    for event in events:
        if event.get("type") == "act_result" and event.get("outcome") != "rejected":
            break
        if event.get("type") == "adaptive_event" and event.get("skill") == "track_patches":
            patches = event.get("stage")
            if not isinstance(patches, dict):
                patches = {}
        if event.get("type") != "assistant":
            continue
        for call in event.get("tool_calls") or []:
            name = call.get("name")
            if name not in ("relocate", "manipulate"):
                continue
            try:
                args = json.loads(call["arguments"])
                if args.get("frame") != 1:
                    return None
                if name == "relocate":
                    return [["birdview", *args[k]] for k in ("source", "destination")]
                pick, place = args["steps"]
                if (pick["op"], place["op"]) != ("pick", "place"):
                    return None
                pair = []
                for step in (pick, place):
                    patch = patches[step["region"]]
                    x, y, w, h = patch["xywh"]
                    pair.append([patch["camera"], x, y, x+w-1, y+h-1])
                return pair
            except (ValueError, TypeError, KeyError, AttributeError):
                return None
    return None


def score_roles(pair, review, hashes):
    """Review both windows independently, including when only one is visible."""
    if hashes != review["initial_cameras"] or not hashes:
        raise ValueError("Initial images do not match the review")
    if pair is None:
        return dict(source="missing", destination="missing")
    if not isinstance(pair, list) or len(pair) != 2:
        return dict(source="uncertain", destination="uncertain")

    def check(role, box):
        if not isinstance(box, list) or len(box) != 5 or not isinstance(box[0], str):
            return "uncertain"
        camera, x, y, u, v = box
        region = review[role].get(camera)
        if (camera not in hashes or not region
                or not all(type(i) in (float, int) and math.isfinite(i) for i in box[1:])
                or not 0 <= x <= u or not 0 <= y <= v):
            return "uncertain"
        left, top, right, bottom = region
        if not (left <= (x+u)/2 <= right and top <= (y+v)/2 <= bottom):
            return "wrong"
        return "correct"

    return dict(source=check("source", pair[0]), destination=check("destination", pair[1]))


def score_pair(pair, review, hashes):
    roles = score_roles(pair, review, hashes)
    for role, result in roles.items():
        if result == "wrong":
            return "wrong_" + role
    return next((v for v in roles.values() if v != "correct"), "correct")


def reviewed_pair(folder, pair, review):
    """Verify the actual first observation bytes before applying an offline annotation."""
    with (folder / "decisions.jsonl").open("rb") as stream:
        first = next(e["payload"] for e in map(json.loads, stream) if e["type"] == "observation")
    hashes = {}
    for camera, ref in first["cameras"].items():
        path = (folder / ref["file"]).resolve()
        if not path.is_relative_to(folder.resolve()):
            raise ValueError("Observation outside episode")
        hashes[camera] = hashlib.sha256(path.read_bytes()).hexdigest()
        if hashes[camera] != ref["sha256"]:
            raise ValueError("Changed camera observation")
    return score_pair(pair, review, hashes)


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
        "selection_review": "unknown", "initial_pair": initial_pair(events),
    }
    if review and attempts:
        first = attempts[0]
        if [first["source"], first["destination"]] != review["pair"]:
            raise ValueError("Reviewed pair does not match this recording")
        result["selection_review"] = review["assessment"]
    return result
