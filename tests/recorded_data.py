"""Read only the historical inputs needed for offline regression tests."""
import json
import tempfile
import zipfile
from copy import deepcopy
from fnmatch import fnmatchcase
from functools import cache
from pathlib import Path, PurePosixPath

ROOT = PurePosixPath()


@cache
def _records(group):
    return json.loads((Path(__file__).parent / "fixtures" / f"{group}.json").read_bytes())


def recorded(key):
    name = PurePosixPath(key).as_posix()
    return deepcopy(_records("adaptive" if name.startswith("31") else "manipulation")[name])


def adaptive_cases(pattern):
    return sorted(PurePosixPath(k) for k in _records("adaptive")
                  if len(PurePosixPath(k).parts) == len(PurePosixPath(pattern).parts)
                  and fnmatchcase(k, pattern))


@cache
def _campaign_files():
    """Provide a temporary filesystem for replay tests that enumerate records."""
    from driver.receipts import RECORDS

    source = Path(__file__).resolve().parents[1] / "docs/evidence"
    temp = tempfile.TemporaryDirectory()
    for archive in sorted(source.glob(RECORDS)):
        with zipfile.ZipFile(archive) as bundle:
            for item in bundle.infolist():
                target = Path(temp.name) / item.filename
                if not target.resolve().is_relative_to(Path(temp.name).resolve()):
                    raise ValueError(item.filename)
                target.parent.mkdir(parents=True, exist_ok=True)
                with target.open("xb") as stream:
                    stream.write(bundle.read(item))
    for path in [source / "paid-episodes.csv", *source.rglob("*.json")]:
        target = Path(temp.name) / path.relative_to(source)
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("xb") as stream:
            stream.write(path.read_bytes())
    return temp


def campaigns():
    return Path(_campaign_files().name)
