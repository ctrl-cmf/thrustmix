# thrustmix

Thruster allocation for ROV and AUV thruster layouts. Give it where your
thrusters are and which way they point, and it works out what each one should
do to produce a requested force and torque on the vehicle.

I wrote it while working on a small modular underwater robot, where the thruster
layout changes whenever modules are docked together.

## Install

```
pip install .
```

Needs Python 3.10+ and numpy.

## Quick example

```
$ thrustmix solve bluerov2_heavy -w surge=0.5,yaw=0.1
thruster           command
h_front_right       0.3092
h_front_left        0.0444
h_back_right        0.3092
h_back_left         0.0444
v_front_right       0.0000
v_front_left        0.0000
v_back_right        0.0000
v_back_left         0.0000

dof        requested    achieved
surge         0.5000      0.5000
sway          0.0000      0.0000
heave         0.0000      0.0000
roll          0.0000      0.0000
pitch         0.0000      0.0000
yaw           0.1000      0.1000
```

From Python:

```python
from thrustmix import allocate, wrench_from_dict
from thrustmix.presets import get

layout = get("bluerov2_heavy")
result = allocate(layout, wrench_from_dict({"surge": 0.5, "yaw": 0.1}))
print(result.thrust, result.saturated)
```

Other commands:

```
thrustmix presets              # list built-in layouts
thrustmix show bluerov2        # thrusters, and which axes the layout can't push on
thrustmix solve LAYOUT -w ... --json
```

`solve` exits with 3 if the thrusters can't produce the requested wrench
(unreachable axis, or the request was scaled down because of limits).

## Conventions

- Axes: x forward, y left, z up, origin at the centre of mass, metres.
- Wrench order: surge, sway, heave, roll, pitch, yaw (forces, then torques).
- A thruster's `direction` is the direction of the force it puts on the vehicle
  at positive thrust.
- The allocation matrix `B` is 6 x N with column `i` equal to `[d_i, p_i x d_i]`,
  so `wrench = B @ thrust`.

## Layout file format

JSON. `position` and `direction` are required for every thruster; `direction`
is normalised on load. Limits are optional and can be set for the whole layout
or per thruster; `max_reverse` defaults to `max_forward`, which defaults to 1.

```json
{
  "name": "my-rov",
  "max_forward": 40,
  "max_reverse": 30,
  "thrusters": [
    {"name": "front_left",  "position": [0.15, 0.11, 0], "direction": [1, -1, 0]},
    {"name": "front_right", "position": [0.15, -0.11, 0], "direction": [1, 1, 0]},
    {"name": "vertical",    "position": [0, 0, 0], "direction": [0, 0, 1],
     "max_forward": 35, "max_reverse": 25}
  ]
}
```

Pass the path instead of a preset name: `thrustmix solve my-rov.json -w surge=10`.

## Saturation

When a request needs more than a thruster can give, `-m` picks what happens:

- `scale` (default): the whole request is scaled down so the direction of the
  wrench is kept.
- `clamp`: the thruster that is furthest over its limit is pinned to it, and the
  rest are re-solved for what remains. This keeps more of the wrench on axes
  that are not the problem, but the direction can change.

## Presets

`bluerov2` (six thrusters) and `bluerov2_heavy` (eight). The shape follows the
usual vectored layout, but the dimensions are approximate and the limits are
normalised to +/-1, so measure your own vehicle before relying on them.

## Limitations

- Linear allocation only. It ignores thruster dynamics, the dead band, and the
  fact that thrust is not linear in PWM. Convert thrust to PWM yourself.
- Minimum-norm solution, no weighting between thrusters.
- `clamp` is a simple greedy pass, not an optimal constrained solve, so it can
  leave more error than a proper QP would.
- `show` only reports an axis as having no authority when no thruster touches
  it at all. Use the rank figure for the general case.

## Tests

```
pip install -e ".[test]"
pytest
```

## License

MIT
