"""Dump the B3 condition matrix to WAV, then analyze it with MOSQITO.

Drives ``cargo run --release -p app --bin psychoacoustics_test`` once per
(source, condition) cell, writing a WAV + JSON manifest into an output
directory, and then hands the directory to :mod:`mosqito_analyze`.

The matrix is the one specified in
``docs/investigations/noise-graininess-target-values.md`` §6:

    source    = engine / road / wind / mix
    condition = idle / 60 km/h / 80 km/h / 100 km/h cruise / WOT

Usage (Windows — ``python`` is not on PATH, ``py`` is)::

    tools\\psychoacoustics\\.venv\\Scripts\\python.exe \\
        tools/psychoacoustics/run_matrix.py --out tmp/psychoacoustics-wav

Any extra flag after ``--`` is forwarded verbatim to every
``psychoacoustics_test`` invocation, which is how A/B legs are run::

    ... run_matrix.py --out tmp/ab-white -- --noise-mode white
    ... run_matrix.py --out tmp/ab-lfn   -- --noise-mode lfn

Note that A/B legs must share the same
``psychoacoustics::calibration::FULL_SCALE_DB_SPL``; re-deriving the
calibration between legs makes the two directories incomparable.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class Condition:
    """One column of the matrix: a steady-state operating point.

    The rpm/load values are plausible top-gear cruise points for a
    compact car, not measurements. They matter only for the `engine`
    and `mix` rows — `road` and `wind` read `speed` alone.
    """

    label: str
    rpm: float
    load: float
    speed_mps: float


CONDITIONS = [
    # Stationary, engine idling: no road, no wind.
    Condition("idle", rpm=800.0, load=0.05, speed_mps=0.0),
    Condition("cruise60", rpm=1500.0, load=0.18, speed_mps=16.7),
    Condition("cruise80", rpm=1800.0, load=0.22, speed_mps=22.2),
    # The calibration reference condition (see FULL_SCALE_DB_SPL).
    Condition("cruise100", rpm=2000.0, load=0.25, speed_mps=27.8),
    # Wide-open throttle, high in the rev range, still moving.
    Condition("wot", rpm=6000.0, load=1.0, speed_mps=30.0),
]

SOURCES = ["engine", "road", "wind", "mix"]

# 5 s is long enough for `roughness_dw` to yield ~50 overlapping 200 ms
# windows (so the mean is stable and the R05 percentile is meaningful)
# without making the MOSQITO pass unbearably slow across 20 cells.
DEFAULT_SECONDS = 5.0


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--out",
        type=Path,
        default=REPO_ROOT / "tmp" / "psychoacoustics-wav",
        help="output directory for the WAV + manifest pairs",
    )
    parser.add_argument("--seconds", type=float, default=DEFAULT_SECONDS)
    parser.add_argument(
        "--skip-build",
        action="store_true",
        help="assume target/release/psychoacoustics_test is already current",
    )
    parser.add_argument(
        "--skip-analysis",
        action="store_true",
        help="only dump WAVs; do not run the MOSQITO pass",
    )
    parser.add_argument("--csv", type=Path, default=None)
    parser.add_argument(
        "extra",
        nargs="*",
        help="flags forwarded verbatim to every psychoacoustics_test run "
        "(put them after a bare `--`)",
    )
    args = parser.parse_args(argv)

    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    if not args.skip_build:
        print("building psychoacoustics_test (release)...", file=sys.stderr)
        subprocess.run(
            ["cargo", "build", "--release", "-p", "app", "--bin", "psychoacoustics_test"],
            cwd=REPO_ROOT,
            check=True,
        )

    exe = REPO_ROOT / "target" / "release" / "psychoacoustics_test.exe"
    if not exe.is_file():
        exe = REPO_ROOT / "target" / "release" / "psychoacoustics_test"
    if not exe.is_file():
        print(f"psychoacoustics_test binary not found under {exe.parent}", file=sys.stderr)
        return 1

    total = len(SOURCES) * len(CONDITIONS)
    done = 0
    for source in SOURCES:
        for cond in CONDITIONS:
            done += 1
            print(f"[{done}/{total}] {source} / {cond.label}", file=sys.stderr)
            cmd = [
                str(exe),
                "--source",
                source,
                "--label",
                cond.label,
                "--rpm",
                str(cond.rpm),
                "--load",
                str(cond.load),
                "--speed",
                str(cond.speed_mps),
                "--seconds",
                str(args.seconds),
                "--wav-dir",
                str(out_dir),
                *args.extra,
            ]
            subprocess.run(cmd, cwd=REPO_ROOT, check=True)

    if args.skip_analysis:
        return 0

    analyze = Path(__file__).with_name("mosqito_analyze.py")
    cmd = [sys.executable, str(analyze), str(out_dir)]
    if args.csv:
        cmd += ["--csv", str(args.csv)]
    return subprocess.run(cmd, cwd=REPO_ROOT, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
