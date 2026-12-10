#!/usr/bin/env python3
"""Build an explicitly selected runtime product target."""

import argparse
import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

PRODUCT_LABEL = re.compile(r"//[A-Za-z0-9_./+-]*:[A-Za-z0-9_.+-]+")


def product_label(value):
    if (
        not PRODUCT_LABEL.fullmatch(value)
        or any(part in (".", "..") for part in value[2:].split(":", 1)[0].split("/"))
        or value.rsplit(":", 1)[-1] in (".", "..")
    ):
        raise argparse.ArgumentTypeError(
            "use an explicit local product label, e.g. //products/demo:runtime"
        )
    return value


def command(arguments):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("action", choices=["build"])
    parser.add_argument(
        "--product",
        help="runtime product label (//package:name)",
    )
    parser.add_argument("--compute", choices=["cpu", "gpu"], default="cpu")
    parser.add_argument("--mode", choices=["opt", "dbg"], default="opt")
    parser.add_argument("--config", action="append", default=[])
    parser.add_argument("--jobs", type=int)
    parser.add_argument("--show", action="store_true", help="analyze a build only")
    args = parser.parse_args(arguments)
    if not args.product:
        parser.error("select an explicit runtime product with --product=//package:target")
    try:
        product_label(args.product)
    except argparse.ArgumentTypeError as error:
        parser.error(str(error))
    if args.jobs is not None and args.jobs < 1:
        parser.error("--jobs must be positive")
    options = [f"--config={args.compute}", f"--config={args.mode}"]
    options.extend(f"--config={config}" for config in args.config)
    if args.jobs is not None:
        options.append(f"--jobs={args.jobs}")
    action = "cquery" if args.show else "build"
    argv = [
        sys.executable,
        str(ROOT / "scripts/bzlmod.py"),
        "dev",
        action,
        *options,
        args.product,
    ]
    return argv


def main():
    argv = command(sys.argv[1:])
    os.chdir(ROOT)
    os.execv(sys.executable, argv)


if __name__ == "__main__":
    main()
