"""Built-in layouts.

Geometry is approximate and in metres, x forward, y left, z up, origin at the
centre of mass. Limits are normalised to +/-1. Measure your own vehicle and
write a layout file if the numbers matter.
"""

from .layout import from_dict

# Vectored horizontal thrusters: each axis is at 45 degrees and perpendicular
# to the line from the centre to the thruster, so they can make surge, sway
# and yaw together.
_HX, _HY = 0.156, 0.111
# Vertical thrusters at the corners of a rectangle.
_VX, _VY = 0.12, 0.218


def _horizontal():
    return [
        {"name": "h_front_right", "position": [_HX, -_HY, 0], "direction": [1, 1, 0]},
        {"name": "h_front_left", "position": [_HX, _HY, 0], "direction": [1, -1, 0]},
        {"name": "h_back_right", "position": [-_HX, -_HY, 0], "direction": [1, -1, 0]},
        {"name": "h_back_left", "position": [-_HX, _HY, 0], "direction": [1, 1, 0]},
    ]


def _build(name, thrusters):
    return from_dict({"name": name, "thrusters": thrusters})


def bluerov2():
    """Six thrusters: four vectored horizontal, two vertical. No pitch authority."""
    vertical = [
        {"name": "v_right", "position": [0, -_VY, 0], "direction": [0, 0, 1]},
        {"name": "v_left", "position": [0, _VY, 0], "direction": [0, 0, 1]},
    ]
    return _build("bluerov2", _horizontal() + vertical)


def bluerov2_heavy():
    """Eight thrusters: four vectored horizontal, four vertical. All six DOF."""
    vertical = [
        {"name": "v_front_right", "position": [_VX, -_VY, 0], "direction": [0, 0, 1]},
        {"name": "v_front_left", "position": [_VX, _VY, 0], "direction": [0, 0, 1]},
        {"name": "v_back_right", "position": [-_VX, -_VY, 0], "direction": [0, 0, 1]},
        {"name": "v_back_left", "position": [-_VX, _VY, 0], "direction": [0, 0, 1]},
    ]
    return _build("bluerov2_heavy", _horizontal() + vertical)


PRESETS = {
    "bluerov2": bluerov2,
    "bluerov2_heavy": bluerov2_heavy,
}


def get(name):
    try:
        return PRESETS[name]()
    except KeyError:
        raise KeyError(f"unknown preset '{name}' (have: {', '.join(sorted(PRESETS))})")
