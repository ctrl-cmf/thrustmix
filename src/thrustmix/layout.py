"""Thruster layouts and the allocation matrix."""

import json
import math
from dataclasses import dataclass, field

import numpy as np

# Wrench order used everywhere: forces first, then torques.
DOF_NAMES = ("surge", "sway", "heave", "roll", "pitch", "yaw")


class LayoutError(ValueError):
    """Raised when a layout description is not usable."""


@dataclass(frozen=True)
class Thruster:
    name: str
    position: tuple      # metres, relative to the centre of mass
    direction: tuple     # unit vector, direction of force on the vehicle at positive thrust
    max_forward: float = 1.0
    max_reverse: float = 1.0


@dataclass
class Layout:
    name: str
    thrusters: list = field(default_factory=list)

    @property
    def names(self):
        return [t.name for t in self.thrusters]

    def matrix(self):
        """6 x N allocation matrix B so that wrench = B @ thrust.

        Column i is [d_i, p_i x d_i]: the force the thruster applies and the
        torque of that force about the centre of mass.
        """
        cols = []
        for t in self.thrusters:
            d = np.array(t.direction, dtype=float)
            p = np.array(t.position, dtype=float)
            cols.append(np.concatenate([d, np.cross(p, d)]))
        return np.array(cols).T

    def limits(self):
        """Return (lower, upper) arrays of per-thruster thrust limits."""
        lo = np.array([-t.max_reverse for t in self.thrusters])
        hi = np.array([t.max_forward for t in self.thrusters])
        return lo, hi

    def rank(self, tol=1e-9):
        """Number of independent wrench directions the layout can produce."""
        return int(np.linalg.matrix_rank(self.matrix(), tol=tol))

    def uncontrollable(self, tol=1e-9):
        """Names of degrees of freedom the layout cannot push on at all."""
        b = self.matrix()
        return [n for n, row in zip(DOF_NAMES, b) if np.max(np.abs(row)) <= tol]


def _vec3(value, what):
    try:
        v = [float(x) for x in value]
    except (TypeError, ValueError):
        raise LayoutError(f"{what} must be a list of three numbers")
    if len(v) != 3 or not all(math.isfinite(x) for x in v):
        raise LayoutError(f"{what} must be a list of three finite numbers")
    return v


def _limit(value, what):
    try:
        x = float(value)
    except (TypeError, ValueError):
        raise LayoutError(f"{what} must be a number")
    if not math.isfinite(x) or x <= 0:
        raise LayoutError(f"{what} must be greater than zero")
    return x


def from_dict(data):
    """Build a Layout from a parsed JSON object."""
    if not isinstance(data, dict):
        raise LayoutError("layout must be a JSON object")
    raw = data.get("thrusters")
    if not isinstance(raw, list) or not raw:
        raise LayoutError("layout needs a non-empty 'thrusters' list")

    default_fwd = _limit(data.get("max_forward", 1.0), "max_forward")
    default_rev = _limit(data.get("max_reverse", default_fwd), "max_reverse")

    thrusters = []
    seen = set()
    for i, item in enumerate(raw):
        if not isinstance(item, dict):
            raise LayoutError(f"thruster {i} must be an object")
        name = str(item.get("name", f"t{i + 1}"))
        if name in seen:
            raise LayoutError(f"duplicate thruster name '{name}'")
        seen.add(name)

        pos = _vec3(item.get("position"), f"{name}: position")
        d = _vec3(item.get("direction"), f"{name}: direction")
        norm = math.sqrt(sum(x * x for x in d))
        if norm == 0:
            raise LayoutError(f"{name}: direction must not be zero")
        d = [x / norm for x in d]

        fwd = _limit(item.get("max_forward", default_fwd), f"{name}: max_forward")
        rev = _limit(item.get("max_reverse", default_rev), f"{name}: max_reverse")
        thrusters.append(Thruster(name, tuple(pos), tuple(d), fwd, rev))

    return Layout(str(data.get("name", "unnamed")), thrusters)


def load(path):
    """Read a layout from a JSON file."""
    try:
        with open(path) as f:
            data = json.load(f)
    except json.JSONDecodeError as e:
        raise LayoutError(f"{path}: invalid JSON ({e})")
    return from_dict(data)
