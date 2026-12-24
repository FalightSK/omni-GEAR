import json

import pytest

from cli.rgb_pilot import ROOT, next_leg, read, schedule

pytestmark = pytest.mark.unit


def test_schedule_reserves_each_match_once():
    legs = list(schedule(read(ROOT / "protocol.json")))
    assert len({(c["task"], c["state"], m, p) for c, _, m, p in legs}) == len(legs) == 48
    assert [leg[1] for leg in legs] == list("BACD"*12)


def test_incomplete_or_unsafe_rollouts_block_further_starts(tmp_path):
    assert next_leg(tmp_path, "a", 48) == (1, 0)
    leg = tmp_path / "01"
    leg.mkdir()
    with pytest.raises(FileNotFoundError):
        next_leg(tmp_path, "a", 48)
    for ok in (False, True):
        (leg / "receipt.json").write_text(json.dumps({"signature": "a", "continue": ok, "tokens": 512}))
        if not ok:
            with pytest.raises(ValueError):
                next_leg(tmp_path, "a", 48)
    with pytest.raises(ValueError):
        next_leg(tmp_path, "b", 48)
    assert next_leg(tmp_path, "a", 48) == (2, 512)
