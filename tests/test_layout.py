import json
import math

import numpy as np
import pytest

from thrustmix import LayoutError, from_dict, load


def two_thruster(**extra):
    d = {
        "name": "pair",
        "thrusters": [
            {"name": "left", "position": [0, 0.2, 0], "direction": [1, 0, 0]},
            {"name": "right", "position": [0, -0.2, 0], "direction": [1, 0, 0]},
        ],
    }
    d.update(extra)
    return d


def test_matrix_columns_are_force_and_torque():
    b = from_dict(two_thruster()).matrix()
    assert b.shape == (6, 2)
    # both push forward
    assert np.allclose(b[0], [1, 1])
    # r x d for r=(0, 0.2, 0), d=(1, 0, 0) is (0, 0, -0.2)
    assert np.allclose(b[5], [-0.2, 0.2])


def test_direction_is_normalised():
    layout = from_dict(
        {"thrusters": [{"position": [0, 0, 0], "direction": [3, 4, 0]}]}
    )
    d = layout.thrusters[0].direction
    assert math.isclose(math.hypot(*d), 1.0)
    assert math.isclose(d[0], 0.6)


def test_default_names_and_limits():
    layout = from_dict(
        {"thrusters": [{"position": [0, 0, 0], "direction": [1, 0, 0]}]}
    )
    t = layout.thrusters[0]
    assert t.name == "t1"
    assert (t.max_forward, t.max_reverse) == (1.0, 1.0)


def test_limit_defaults_and_overrides():
    data = two_thruster(max_forward=40, max_reverse=30)
    data["thrusters"][1]["max_reverse"] = 10
    lo, hi = from_dict(data).limits()
    assert list(hi) == [40, 40]
    assert list(lo) == [-30, -10]


def test_reverse_defaults_to_forward():
    lo, hi = from_dict(two_thruster(max_forward=25)).limits()
    assert list(lo) == [-25, -25]


def test_rank_and_uncontrollable_dofs():
    layout = from_dict(two_thruster())
    # two parallel thrusters: surge and yaw only
    assert layout.rank() == 2
    assert layout.uncontrollable() == ["sway", "heave", "roll", "pitch"]


@pytest.mark.parametrize(
    "mutate, message",
    [
        (lambda d: d.update(thrusters=[]), "non-empty"),
        (lambda d: d["thrusters"][0].update(direction=[0, 0, 0]), "must not be zero"),
        (lambda d: d["thrusters"][0].update(position=[1, 2]), "three"),
        (lambda d: d["thrusters"][0].update(position=["a", 0, 0]), "three"),
        (lambda d: d["thrusters"][1].update(name="left"), "duplicate"),
        (lambda d: d["thrusters"][0].update(max_forward=0), "greater than zero"),
        (lambda d: d["thrusters"][0].update(direction=[float("nan"), 0, 0]), "finite"),
    ],
)
def test_bad_layouts(mutate, message):
    data = two_thruster()
    mutate(data)
    with pytest.raises(LayoutError, match=message):
        from_dict(data)


def test_not_an_object():
    with pytest.raises(LayoutError):
        from_dict([1, 2, 3])


def test_load_roundtrip(tmp_path):
    p = tmp_path / "l.json"
    p.write_text(json.dumps(two_thruster()))
    assert load(p).names == ["left", "right"]


def test_load_invalid_json(tmp_path):
    p = tmp_path / "bad.json"
    p.write_text("{nope")
    with pytest.raises(LayoutError, match="invalid JSON"):
        load(p)
