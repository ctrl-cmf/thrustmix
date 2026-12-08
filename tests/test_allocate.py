import numpy as np
import pytest

from thrustmix import allocate, from_dict, wrench_from_dict

A = 0.15
B = 0.10


def x_layout(limit=1.0, reverse=None):
    """Four horizontal thrusters at 45 degrees (vectored), no vertical ones."""
    spec = [
        ("fr", (A, -B, 0), (1, 1, 0)),
        ("fl", (A, B, 0), (1, -1, 0)),
        ("br", (-A, -B, 0), (1, -1, 0)),
        ("bl", (-A, B, 0), (1, 1, 0)),
    ]
    data = {
        "max_forward": limit,
        "max_reverse": reverse or limit,
        "thrusters": [
            {"name": n, "position": list(p), "direction": list(d)} for n, p, d in spec
        ],
    }
    return from_dict(data)


def cube_layout(limit=1.0):
    """Six thrusters, one along each axis, offset so every DOF is reachable."""
    spec = [
        ("x1", (0, 0.1, 0), (1, 0, 0)),
        ("x2", (0, -0.1, 0), (1, 0, 0)),
        ("y1", (0.1, 0, 0), (0, 1, 0)),
        ("y2", (-0.1, 0, 0), (0, 1, 0)),
        ("z1", (0.1, 0.1, 0), (0, 0, 1)),
        ("z2", (-0.1, -0.1, 0), (0, 0, 1)),
        ("z3", (0.1, -0.1, 0), (0, 0, 1)),
        ("z4", (-0.1, 0.1, 0), (0, 0, 1)),
    ]
    return from_dict(
        {
            "max_forward": limit,
            "thrusters": [
                {"name": n, "position": list(p), "direction": list(d)}
                for n, p, d in spec
            ],
        }
    )


def test_wrench_from_dict():
    w = wrench_from_dict({"surge": 2, "yaw": -1})
    assert list(w) == [2, 0, 0, 0, 0, -1]


def test_wrench_from_dict_rejects_unknown_name():
    with pytest.raises(ValueError, match="unknown"):
        wrench_from_dict({"spin": 1})


def test_pure_surge_splits_evenly():
    r = allocate(x_layout(), wrench_from_dict({"surge": 2.0}))
    assert r.exact()
    assert np.allclose(r.thrust, r.thrust[0])
    assert r.saturated == []


def test_yaw_signs_follow_geometry():
    r = allocate(x_layout(), wrench_from_dict({"yaw": 0.5}))
    assert r.exact()
    fr, fl, br, bl = r.thrust
    assert fr > 0 and br > 0
    assert fl < 0 and bl < 0


@pytest.mark.parametrize("mode", ["scale", "clamp"])
def test_reachable_wrench_is_exact_in_both_modes(mode):
    layout = cube_layout()
    w = np.array([0.5, -0.3, 0.8, 0.02, -0.03, 0.04])
    r = allocate(layout, w, mode)
    assert r.exact()
    assert np.allclose(layout.matrix() @ r.thrust, w)


def test_zero_wrench_gives_zero_thrust():
    r = allocate(cube_layout(), np.zeros(6))
    assert np.allclose(r.thrust, 0)
    assert r.saturated == []


def test_scale_mode_keeps_direction():
    layout = x_layout(limit=1.0)
    w = wrench_from_dict({"surge": 10.0, "yaw": 1.0})
    r = allocate(layout, w, "scale")
    assert r.scale < 1.0
    assert np.all(r.thrust <= 1.0 + 1e-12) and np.all(r.thrust >= -1.0 - 1e-12)
    assert r.saturated
    # same direction as the request, just smaller
    assert np.allclose(r.wrench, r.scale * w)


def test_clamp_mode_stays_inside_limits():
    layout = cube_layout(limit=1.0)
    w = wrench_from_dict({"surge": 5.0, "heave": 1.0, "yaw": 0.3})
    r = allocate(layout, w, "clamp")
    assert np.all(r.thrust <= 1.0 + 1e-12) and np.all(r.thrust >= -1.0 - 1e-12)
    assert "x1" in r.saturated and "x2" in r.saturated


def test_clamp_beats_scale_when_one_axis_is_over():
    layout = cube_layout(limit=1.0)
    # surge is far past what the two x thrusters can do, heave is easy
    w = wrench_from_dict({"surge": 5.0, "heave": 1.0})
    scaled = allocate(layout, w, "scale")
    clamped = allocate(layout, w, "clamp")
    # clamp keeps the full heave request, scale shrinks it along with surge
    assert clamped.wrench[2] == pytest.approx(1.0)
    assert scaled.wrench[2] < 1.0
    assert clamped.wrench[0] == pytest.approx(2.0)


def test_asymmetric_limits():
    layout = x_layout(limit=1.0, reverse=0.5)
    r = allocate(layout, wrench_from_dict({"yaw": 5.0}), "scale")
    assert np.all(r.thrust >= -0.5 - 1e-12)
    assert np.all(r.thrust <= 1.0 + 1e-12)
    # the reverse side is the one that binds
    assert r.thrust.min() == pytest.approx(-0.5)


def test_unreachable_dof_shows_up_as_error():
    r = allocate(x_layout(), wrench_from_dict({"heave": 1.0}))
    assert not r.exact()
    assert r.error[2] == pytest.approx(-1.0)


def test_bad_inputs():
    with pytest.raises(ValueError, match="mode"):
        allocate(x_layout(), np.zeros(6), "fancy")
    with pytest.raises(ValueError, match="six"):
        allocate(x_layout(), np.zeros(5))
    with pytest.raises(ValueError, match="six"):
        allocate(x_layout(), np.array([np.nan, 0, 0, 0, 0, 0]))
