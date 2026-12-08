"""Command line interface."""

import argparse
import json
import os
import sys

from . import __version__
from .allocate import MODES, allocate, wrench_from_dict
from .layout import DOF_NAMES, LayoutError, load
from .presets import PRESETS, get


def _layout(arg):
    if arg in PRESETS:
        return get(arg)
    if os.path.exists(arg):
        return load(arg)
    raise LayoutError(
        f"'{arg}' is neither a preset ({', '.join(sorted(PRESETS))}) nor a file"
    )


def _parse_wrench(text):
    values = {}
    for part in text.split(","):
        if not part.strip():
            continue
        key, sep, val = part.partition("=")
        if not sep:
            raise ValueError(f"expected name=value, got '{part}'")
        try:
            values[key.strip()] = float(val)
        except ValueError:
            raise ValueError(f"'{val}' is not a number")
    return wrench_from_dict(values)


def _cmd_presets(args):
    for name in sorted(PRESETS):
        layout = get(name)
        print(f"{name}  ({len(layout.thrusters)} thrusters)")
    return 0


def _cmd_show(args):
    layout = _layout(args.layout)
    print(f"{layout.name}: {len(layout.thrusters)} thrusters, rank {layout.rank()}/6")
    missing = layout.uncontrollable()
    if missing:
        print("no authority in: " + ", ".join(missing))
    print()
    print(f"{'thruster':<16}{'x':>8}{'y':>8}{'z':>8}   {'dx':>6}{'dy':>6}{'dz':>6}")
    for t in layout.thrusters:
        print(
            f"{t.name:<16}{t.position[0]:>8.3f}{t.position[1]:>8.3f}{t.position[2]:>8.3f}"
            f"   {t.direction[0]:>6.2f}{t.direction[1]:>6.2f}{t.direction[2]:>6.2f}"
        )
    return 0


def _cmd_solve(args):
    layout = _layout(args.layout)
    w = _parse_wrench(args.wrench)
    r = allocate(layout, w, args.mode)

    if args.json:
        out = {
            "layout": layout.name,
            "mode": args.mode,
            "thrust": dict(zip(layout.names, (float(x) for x in r.thrust))),
            "requested": dict(zip(DOF_NAMES, (float(x) for x in r.requested))),
            "achieved": dict(zip(DOF_NAMES, (float(x) for x in r.wrench))),
            "saturated": r.saturated,
            "scale": r.scale,
        }
        print(json.dumps(out, indent=2))
    else:
        print(f"{'thruster':<16}{'command':>10}")
        for name, u in zip(layout.names, r.thrust):
            flag = "  (limit)" if name in r.saturated else ""
            print(f"{name:<16}{u:>10.4f}{flag}")
        print()
        print(f"{'dof':<8}{'requested':>12}{'achieved':>12}")
        for name, a, b in zip(DOF_NAMES, r.requested, r.wrench):
            print(f"{name:<8}{a:>12.4f}{b:>12.4f}")

    if not r.exact():
        print("warning: achieved wrench differs from the request", file=sys.stderr)
        return 3
    return 0


def build_parser():
    p = argparse.ArgumentParser(
        prog="thrustmix", description="Thruster allocation for ROV and AUV layouts."
    )
    p.add_argument("--version", action="version", version=f"thrustmix {__version__}")
    sub = p.add_subparsers(dest="command", required=True)

    sub.add_parser("presets", help="list built-in layouts").set_defaults(func=_cmd_presets)

    s = sub.add_parser("show", help="print a layout and its rank")
    s.add_argument("layout", help="preset name or path to a JSON file")
    s.set_defaults(func=_cmd_show)

    s = sub.add_parser("solve", help="thruster commands for a wrench")
    s.add_argument("layout", help="preset name or path to a JSON file")
    s.add_argument(
        "-w",
        "--wrench",
        required=True,
        help="e.g. surge=10,yaw=2 (names: " + ", ".join(DOF_NAMES) + ")",
    )
    s.add_argument("-m", "--mode", choices=MODES, default="scale")
    s.add_argument("--json", action="store_true", help="machine readable output")
    s.set_defaults(func=_cmd_solve)
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        return args.func(args)
    except (LayoutError, ValueError) as e:
        print(f"thrustmix: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
