import numpy as np
import pytest

from thrustmix import allocate, wrench_from_dict
from thrustmix.presets import PRESETS, get


def test_heavy_has_full_authority():
    layout = get("bluerov2_heavy")
    assert len(layout.thrusters) == 8
    assert layout.rank() == 6
    assert layout.uncontrollable() == []


def test_standard_has_no_pitch():
    layout = get("bluerov2")
    assert len(layout.thrusters) == 6
    assert layout.rank() == 5
    assert layout.uncontrollable() == ["pitch"]


def test_heavy_roll_and_pitch_are_reachable():
    r = allocate(get("bluerov2_heavy"), wrench_from_dict({"roll": 0.1, "pitch": 0.1}))
    assert r.exact()


def test_standard_cannot_pitch():
    r = allocate(get("bluerov2"), wrench_from_dict({"pitch": 0.1}))
    assert not r.exact()
    assert r.thrust == pytest.approx(np.zeros(6), abs=1e-9)


@pytest.mark.parametrize("name", sorted(PRESETS))
def test_horizontal_surge_uses_four_equal_thrusters(name):
    r = allocate(get(name), wrench_from_dict({"surge": 1.0}))
    assert r.exact()
    horizontal = r.thrust[:4]
    assert np.allclose(horizontal, horizontal[0])
    assert np.allclose(r.thrust[4:], 0)


def test_unknown_preset():
    with pytest.raises(KeyError, match="unknown preset"):
        get("nope")
