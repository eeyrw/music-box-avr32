#!/usr/bin/env python3
"""Flash the AVR32 firmware, preserving or replacing the WaveTableBank.

Modes:
  app  (default)  write music-box-avr32-app.hex -- application only; the
                  WaveTableBank body and its CDC metadata stay untouched
  full            write music-box-avr32.hex -- application + compiled-in bank;
                  this restores the factory image

Run with the project venv, e.g.:
    .venv-linux/bin/python tools/flash_fw.py --mode app
    .venv-linux/bin/python tools/flash_fw.py --mode full
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEPS = [str(ROOT / "pyedbglib-fork"), str(ROOT / "pymcuprog-fork")]


def _env() -> dict:
    env = os.environ.copy()
    old = env.get("PYTHONPATH")
    env["PYTHONPATH"] = os.pathsep.join(DEPS + ([old] if old else []))
    return env


def _pymcuprog(args: list[str]) -> None:
    cmd = [
        sys.executable,
        "-c",
        "import sys; from pymcuprog.pymcuprog import main; sys.exit(main())",
        *args,
    ]
    subprocess.run(cmd, env=_env(), check=True)


def _reset() -> None:
    cmd = [
        sys.executable,
        "-m",
        "pymcuprog.avr32debug",
        "-t",
        "jtagice3",
        "-d",
        "at32uc3b0512",
        "-c",
        "1M",
        "-e",
        "halt; reset; run",
    ]
    subprocess.run(cmd, env=_env(), check=False)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Flash app-only or full firmware.")
    ap.add_argument("--mode", choices=["app", "full"], default="app",
                    help="app = preserve WaveTableBank (default); full = write bank")
    ap.add_argument("--build-dir", type=Path, default=None,
                    help="build directory (default: build_linux_cmake or build_cmake)")
    ap.add_argument("--hex", type=Path, default=None,
                    help="override the hex path")
    ap.add_argument("--no-reset", action="store_true",
                    help="do not run the halt/reset/run sequence after writing")
    args = ap.parse_args(argv)

    build = args.build_dir
    if build is None:
        build = ROOT / ("build_linux_cmake" if (ROOT / "build_linux_cmake").is_dir()
                        else "build_cmake")
    name = "music-box-avr32-app.hex" if args.mode == "app" else "music-box-avr32.hex"
    hex_path = args.hex or (build / name)
    if not hex_path.is_file():
        sys.exit(f"hex not found: {hex_path}\nbuild first, then retry")

    print(f"Mode: {args.mode} ({'preserve WTB' if args.mode == 'app' else 'factory bank'})")
    print(f"Hex:  {hex_path}")
    _pymcuprog([
        "write", "-t", "jtagice3", "-d", "at32uc3b0512",
        "-f", str(hex_path), "--verify",
    ])
    if not args.no_reset:
        _reset()
    return 0


if __name__ == "__main__":
    sys.exit(main())
