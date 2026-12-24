"""Aggregate-only LIBERO-X preflight. No task names, scene IDs or goals in output."""

import ast
import contextlib
import json
import math
import os
import re
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path
from xml.etree import ElementTree

REVISION = "f528726421c7211d8eb05fe48e9e5e2535ccc813"


def validate_asset(path):
    allowed = {"mujoco", "asset", "texture", "material", "mesh", "worldbody", "body", "geom", "site"}
    if path.is_symlink() or b"<!" in path.read_bytes().replace(b"<!--", b""):
        raise ValueError("unsupported asset")
    for node in ElementTree.parse(path).iter():
        if node.tag not in allowed:
            raise ValueError("unsupported asset tag")
        if "file" in node.attrib:
            resource = (path.parent / node.attrib["file"]).resolve(strict=True)
            if (not resource.is_relative_to(path.parent.resolve())
                    or resource.suffix != {"mesh": ".msh", "texture": ".png"}.get(node.tag)):
                raise ValueError("invalid resource")


def register_assets(root, registry):
    """Read pinned object metadata as syntax. Never import third-party Python or saved states."""
    from robosuite.models.objects import MujocoXMLObject

    checkout = root.resolve().parents[2]
    git = ["git", "-C", str(checkout)]
    if (subprocess.check_output([*git, "rev-parse", "HEAD"], text=True).strip() != REVISION
            or subprocess.check_output([*git, "status", "--porcelain"])):
        raise ValueError("requires pristine pinned data")
    base = checkout / "libero/libero"
    classes = [(group, node) for group in ("libero_x_objects", "extension_objects")
               for node in ast.parse((base / "envs/objects" / (group + ".py")).read_text()).body
               if isinstance(node, ast.ClassDef) and node.decorator_list]

    def factory(category, path, rotation):
        class Asset(MujocoXMLObject):
            def __init__(self, name=category):
                super().__init__(str(path), name=name, obj_type="all", duplicate_collision_geoms=False,
                                 joints=[{"type": "free", "damping": "0.0005"}])
                self.category_name = category
                self.rotation = rotation.copy() if isinstance(rotation, dict) else rotation
                self.rotation_axis = None if isinstance(rotation, dict) else "x"
                self.object_properties = {"vis_site_names": {}}
        return Asset

    for group, node in classes:
        if node.bases[0].id not in ("LiberoXObjects", "ExtensionObjects"):
            continue
        init = node.body[0]
        category, folder = (ast.literal_eval(v) for v in init.args.defaults[:2])
        if group == "extension_objects" and (folder == "libero_mug"
                                              or ast.literal_eval(init.args.defaults[2]) != category):
            continue
        if not all(re.fullmatch(r"[a-z0-9_]+", v) for v in (folder, category)) or category in registry:
            raise ValueError("unexpected object metadata")
        path = base / "assets" / group / folder / (category + ".xml")
        validate_asset(path)
        value, = [a.value for a in init.body if isinstance(a, ast.Assign)
                  and getattr(a.targets[0], "attr", "") == "rotation"]
        if isinstance(value, ast.Dict):
            rotation = {"x": (-math.pi / 2,) * 2, "y": (-math.pi,) * 2, "z": (math.pi,) * 2}
        elif isinstance(value, ast.Tuple):
            rotation = (-math.pi / 2, -math.pi / 4)
        else:
            raise ValueError("unknown asset convention")
        registry[category] = factory(category, path, rotation)


def goal_key(text):
    section = text.lower().split(":goal")
    if len(section) != 2:
        raise ValueError("missing or ambiguous goal")
    atoms = re.findall(r"\(\s*([a-z]+)\s+([\w\s-]+)\)", section[1])
    if not atoms or len(atoms) != section[1].count("(") - len(re.findall(r"\(\s*and\b", section[1])):
        raise ValueError("unsupported goal expression")
    return tuple(sorted((verb, *(re.sub(r"_\d+(?=_|$)", "", a) for a in args.split()))
                        for verb, args in atoms))


def matching(edges):
    """At most one case per scene and per normalized goal, across all levels."""
    owner = {}

    def assign(scene, seen):
        for goal in sorted(edges[scene]):
            if goal in seen:
                continue
            seen.add(goal)
            if goal not in owner or assign(owner[goal], seen):
                owner[goal] = scene
                return True
        return False

    for scene in sorted(edges):
        assign(scene, set())
    return owner


def matching_size(edges):
    return len(matching(edges))


def numeric_yaw(token):
    """Restrict the installed parser's expression hook to finite numeric constants."""
    value = ast.literal_eval(token)
    if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > 7:
        raise ValueError("unsupported yaw")
    return value


def check_views(env, obs, profiles):
    import numpy as np

    cameras = {}
    for name, size in (("agentview", 512), ("birdview", 256)):
        image = obs.get(name + "_image")
        if (image is None or image.shape != (size, size, 3) or image.dtype != np.uint8
                or image.min() == image.max() or name + "_depth" in obs):
            return False
        idx = env.sim.model.camera_name2id(name)
        axes = env.sim.data.cam_xmat[idx].reshape(3, 3)
        cameras[name] = dict(pos=[round(float(a), 6) for a in env.sim.data.cam_xpos[idx]],
                             image_right_world=[round(float(a), 3) for a in axes[:, 0]],
                             image_up_world=[round(float(a), 3) for a in axes[:, 1]],
                             fovy_deg=round(float(env.sim.model.cam_fovy[idx]), 3), width=size, height=size)
    return any(all(all(profile[name].get(k) == v for k, v in view.items())
                   for name, view in cameras.items()) for profile in profiles)


def probe(path, profiles=None):
    """Reset only, using the installed simulator and fresh layouts. No external pickle or code."""
    import random
    from unittest.mock import patch

    import numpy as np
    from libero.libero.envs import bddl_utils
    from libero.libero.envs.env_wrapper import ControlEnv

    with (open(os.devnull, "w") as sink, contextlib.redirect_stdout(sink), contextlib.redirect_stderr(sink),
          patch.object(bddl_utils, "eval", numeric_yaw, create=True)):
        env = ControlEnv(str(path), use_camera_obs=bool(profiles), has_offscreen_renderer=bool(profiles),
                         camera_names=["agentview", "birdview"], camera_heights=[512, 256],
                         camera_widths=[512, 256], camera_depths=False, hard_reset=False)
        try:
            layouts = set()
            for seed in (9151, 9152, 9153):
                random.seed(seed)
                np.random.seed(seed)
                obs = env.env.reset()
                if profiles and not check_views(env, obs, profiles):
                    return "camera_mismatch"
                if env.check_success():
                    return "already_solved"
                q = env.sim.data.qpos
                starts = [int(a) for a, kind in zip(env.sim.model.jnt_qposadr, env.sim.model.jnt_type,
                                                   strict=True) if kind == 0]
                if not starts or not np.isfinite(q).all():
                    return "invalid_layout"
                layouts.add(tuple(round(float(q[a+i]), 3) for a in starts for i in (0, 1)))
            return "reset_ok" if len(layouts) == 3 else "duplicate_layout"
        finally:
            env.close()


def composition(text):
    return tuple(sorted(re.findall(r"\s-\s+(\w+)", text.lower())))


def scene_id(path):
    if len(path.stem.split("_")) < 4:
        raise ValueError("invalid scene prefix")
    return tuple(path.stem.lower().split("_")[:3])


def screen(root, baseline, objects, predicates, check=None, representatives=False):
    # Exclude the full original suite, including any previously sealed records.
    excluded = {goal_key(f.read_text()) for f in baseline.rglob("*.bddl")}
    prior = {composition(f.read_text()) for f in baseline.rglob("*.bddl")}
    families = defaultdict(set)
    for path in (root / "LEVEL1").glob("*.bddl"):
        families[scene_id(path)].add(composition(path.read_text()))
    if not excluded:
        raise ValueError("empty exclusion population")
    edges = defaultdict(set)
    counts = Counter()
    tested = defaultdict(set)
    paths = {}
    for path in sorted(root.glob("LEVEL*/*.bddl")):
        text = path.read_text().lower()
        group = families[scene_id(path)]
        if len(group) != 1 or group & prior or composition(text) in prior:
            counts["excluded_scene"] += 1
            continue
        # Merge scene aliases with identical original object and fixture categories.
        scene, = group
        if set(composition(text)) - objects:
            counts["asset_mismatch"] += 1
            continue
        try:
            key = goal_key(text)
        except ValueError:
            counts["unsupported_syntax"] += 1
            continue
        if any(atom[0] not in predicates for atom in key):
            counts["predicate_mismatch"] += 1
        elif key in excluded:
            counts["prior_goal"] += 1
        else:
            counts["provisional"] += 1
            edges[scene].add(key)
            paths.setdefault((scene, key), path)
            if check is not None and not representatives:
                try:
                    status = check(path)
                except Exception as exc:
                    status = type(exc).__name__
                counts["provisional"] -= 1
                counts[status] += 1
                if status == "reset_ok":
                    tested[scene].add(key)
    if representatives and check is not None:
        for key, scene in matching(edges).items():
            try:
                status = check(paths[scene, key])
            except Exception as exc:
                status = type(exc).__name__
            counts["provisional"] -= 1
            counts[status] += 1
            if status == "reset_ok":
                tested[scene].add(key)
    return dict(records=sum(counts.values()), counts=dict(counts), scenes=len(edges),
                matching_upper_bound=matching_size(edges), qualified=False,
                reset_matching=matching_size(tested) if check is not None else None)


if __name__ == "__main__":
    from functools import partial

    from libero.libero.envs.objects import get_object_dict
    from libero.libero.envs.predicates import get_predicate_fn_dict

    surfaces = {"table", "kitchen_table", "living_room_table", "study_table", "floor", "coffee_table"}
    if "--assets" in sys.argv[3:]:
        register_assets(Path(sys.argv[1]), get_object_dict())
    profiles = None
    if "--rgb" in sys.argv[3:]:
        protocol = Path(__file__).resolve().parents[2] / "docs/evidence/rgb-m0/protocol.json"
        profiles = [v for k, v in json.loads(protocol.read_bytes())["calibration"].items()
                    if k.startswith("libero")]
        if not profiles or "--reset" not in sys.argv:
            raise ValueError("RGB preflight requires reset checks and frozen calibration")
    print(json.dumps(screen(Path(sys.argv[1]), Path(sys.argv[2]),
                            set(get_object_dict()) | surfaces, set(get_predicate_fn_dict()),
                            partial(probe, profiles=profiles) if "--reset" in sys.argv[3:] else None,
                            "--representatives" in sys.argv[3:]), sort_keys=True))
