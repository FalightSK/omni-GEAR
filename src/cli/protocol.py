"""Offline protocol tools. Keep the task inventory outside all policy processes."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import zipfile
from importlib import metadata
from pathlib import Path

from recording.events import write_json_atomic

TOKEN = re.compile(rb"libero_(goal|spatial|object|90|10)[/\\_-]([0-9]+)(?![0-9])", re.I)
TEXT = {".py", ".sh", ".json", ".md", ".csv", ".yaml", ".yml", ".toml", ".txt"}


def ids(data):
    return {f"libero_{suite.decode().lower()}/{int(i)}" for suite, i in TOKEN.findall(data)}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def inventory(folder):
    """Inspect existing identifiers only. Do not decode images or print episodes."""
    seen = set()
    files = 0
    for base, dirs, names in os.walk(folder, followlinks=False):
        dirs[:] = [d for d in dirs if d not in {"observations", "frames", "__pycache__", ".git"}]
        for name in names:
            path = Path(base) / name
            if path.is_symlink():
                continue
            if path.name == "decisions.jsonl":
                with path.open("rb") as log:
                    seen.update(ids(log.readline()))
                files += 1
            elif path.suffix.lower() in TEXT:
                seen.update(ids(path.read_bytes()))
                files += 1
            elif path.suffix.lower() == ".zip":
                with zipfile.ZipFile(path) as archive:
                    for key in archive.namelist():
                        if Path(key).name == "decisions.jsonl":
                            with archive.open(key) as log:
                                seen.update(ids(log.readline()))
                            files += 1
                        elif Path(key).suffix.lower() in TEXT:
                            seen.update(ids(archive.read(key)))
                            files += 1
    return {"files": files, "ids": sorted(seen)}


def history():
    output = subprocess.check_output([
        "git", "log", "--all", "-p", "--no-color", "--no-ext-diff", "--no-textconv", "-U0",
        "--format=%H %s",
    ])
    return {"sha256": sha(output), "ids": sorted(ids(output))}


def files():
    listing = subprocess.check_output(["git", "ls-files", "-z", "--", "src", "configs", "pyproject.toml"])
    paths = [Path(name.decode()) for name in listing.split(b"\x00") if name]
    return {p.as_posix(): sha(p.read_bytes().replace(b"\r\n", b"\n")) for p in paths}


def runtime():
    packages = {}
    for package in ("mujoco", "robosuite", "libero", "torch", "mcp", "httpx", "numpy", "Pillow",
                    "pydantic", "PyYAML", "scipy"):
        try:
            packages[package] = metadata.version(package)
        except metadata.PackageNotFoundError:
            pass
    return {"python": sys.version.split()[0], "packages": packages}


def libero_inputs(keys):
    """Hash the raw files at the indices that the backend will use. No parsed language or state."""
    from contextlib import redirect_stdout
    from io import StringIO

    pools = {}
    results = {}
    with redirect_stdout(StringIO()):
        from libero.libero import benchmark, get_libero_path

        for key in keys:
            suite, n = key.split("/")
            i = int(n)
            if suite not in pools:
                pools[suite] = benchmark.get_benchmark_dict()[suite]()
            pool = pools[suite]
            if not 0 <= i < pool.get_num_tasks():
                raise ValueError(f"Invalid task index {key}")
            task = pool.tasks[i]
            states = Path(get_libero_path("init_states")) / task.problem_folder / task.init_states_file
            results[key] = {
                "bddl": sha(Path(pool.get_task_bddl_file_path(i)).read_bytes()),
                "initial_states": sha(states.read_bytes()),
            }
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("inventory", "libero", "t701", "freeze"))
    parser.add_argument("--tasks", nargs="+")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.out and args.out.exists():
        parser.error("Provide a new path")
    if args.mode == "inventory":
        result = {"history": history(), **{name: inventory(name) for name in (
            "outputs", "artifacts", "docs", "configs", "tests", "scripts", "src"
        )}}
    elif args.mode == "freeze":
        tracked = ["src", "configs", "pyproject.toml"]
        if subprocess.check_output(["git", "status", "--porcelain", "--", *tracked]):
            parser.error("Commit policy, simulator and configuration changes before freezing")
        result = {"revision": subprocess.check_output(["git", "rev-parse", "HEAD"]).decode().strip(),
                  "lf_sha256": files()}
    elif args.mode == "libero":
        if not args.tasks:
            parser.error("Specify reserved opaque identifiers")
        result = {"runtime": runtime(), "inputs": libero_inputs(args.tasks)}
    else:
        import yaml

        cfg = yaml.safe_load(Path("configs/environments/t701.yaml").read_bytes())
        mesh = Path(cfg["mesh_dir"]).expanduser()
        data = {p.relative_to(mesh).as_posix(): sha(p.read_bytes()) for p in sorted(mesh.rglob("*"))
                if p.is_file()}
        if not data:
            parser.error("Missing mesh files")
        result = {"runtime": runtime(), "meshes": len(data),
                  "mesh_manifest_sha256": sha(json.dumps(data, sort_keys=True).encode()),
                  "urdf_sha256": sha(Path(cfg["urdf_path"]).expanduser().read_bytes())}
    if args.out:
        write_json_atomic(args.out, result)
    else:
        print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
