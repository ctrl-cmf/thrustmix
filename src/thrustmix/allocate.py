"""Solve for thruster commands given a desired wrench."""

from dataclasses import dataclass

import numpy as np

from .layout import DOF_NAMES

MODES = ("scale", "clamp")


@dataclass
class Result:
    thrust: np.ndarray      # per-thruster command, same order as the layout
    wrench: np.ndarray      # wrench the thrusters actually produce
    requested: np.ndarray   # wrench that was asked for
    saturated: list         # names of thrusters sitting on a limit
    scale: float = 1.0      # factor applied to the request ("scale" mode)

    @property
    def error(self):
        return self.wrench - self.requested

    def exact(self, tol=1e-6):
        return bool(np.max(np.abs(self.error)) <= tol)


def wrench_from_dict(values):
    """Turn {"surge": 10, "yaw": 2} into a length-6 vector."""
    w = np.zeros(6)
    for key, val in values.items():
        if key not in DOF_NAMES:
            raise ValueError(f"unknown degree of freedom '{key}'")
        w[DOF_NAMES.index(key)] = float(val)
    return w


def _scale_into_limits(u, lo, hi):
    """Largest s in (0, 1] so that s * u fits inside the limits."""
    s = 1.0
    for ui, l, h in zip(u, lo, hi):
        if ui > h:
            s = min(s, h / ui)
        elif ui < l:
            s = min(s, l / ui)
    return s


def _solve_clamped(b, w, lo, hi):
    """Pin the worst offender to its limit, re-solve the rest, repeat."""
    n = b.shape[1]
    free = list(range(n))
    fixed = {}
    u = np.zeros(n)
    while True:
        rest = w.copy()
        for i, v in fixed.items():
            rest -= b[:, i] * v
        if free:
            sol = np.linalg.pinv(b[:, free]) @ rest
            for k, i in enumerate(free):
                u[i] = sol[k]
        for i, v in fixed.items():
            u[i] = v

        if not free:
            return u
        over = {i: max(u[i] - hi[i], lo[i] - u[i]) for i in free}
        worst = max(over, key=over.get)
        if over[worst] <= 1e-9:
            return u
        fixed[worst] = hi[worst] if u[worst] > hi[worst] else lo[worst]
        free.remove(worst)


def allocate(layout, wrench, mode="scale"):
    """Find thruster commands for a wrench (surge, sway, heave, roll, pitch, yaw).

    mode "scale": minimum-norm solution; if any thruster is past its limit the
    whole request is scaled down so the direction of the wrench is kept.

    mode "clamp": thrusters past their limit are pinned to it and the rest are
    re-solved for what is left, which keeps as much of the wrench as the
    hardware allows but can distort its direction.
    """
    if mode not in MODES:
        raise ValueError(f"mode must be one of {MODES}")
    w = np.asarray(wrench, dtype=float)
    if w.shape != (6,) or not np.all(np.isfinite(w)):
        raise ValueError("wrench must be six finite numbers")

    b = layout.matrix()
    lo, hi = layout.limits()
    scale = 1.0

    if mode == "scale":
        u = np.linalg.pinv(b) @ w
        scale = _scale_into_limits(u, lo, hi)
        u = u * scale
    else:
        u = _solve_clamped(b, w, lo, hi)

    u = np.clip(u, lo, hi)
    tol = 1e-9
    saturated = [
        t.name
        for t, ui, l, h in zip(layout.thrusters, u, lo, hi)
        if ui >= h - tol or ui <= l + tol
    ]
    return Result(u, b @ u, w, saturated, scale)
