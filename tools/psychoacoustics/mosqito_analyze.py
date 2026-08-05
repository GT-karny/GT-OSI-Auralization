"""MOSQITO analysis of the synthesizer's WAV dumps (work item B3).

Reads the 32-bit-float WAVs written by
``cargo run -p app --bin psychoacoustics_test -- --wav-dir DIR``, converts
them to pascals using the project's ``FULL_SCALE_DB_SPL`` calibration
constant, and computes the three *standard-compliant* psychoacoustic
metrics that MOSQITO implements:

===================  ==========================  ========
metric               standard                    unit
===================  ==========================  ========
``loudness_zwst``    ISO 532-1 (Zwicker, stat.)  sone
``sharpness_din_st`` DIN 45692                   acum
``roughness_dw``     Daniel & Weber              asper
===================  ==========================  ========

Fluctuation strength is **not** in MOSQITO, so F keeps coming from the
Rust proxy in ``crates/psychoacoustics``; see
``docs/investigations/noise-graininess-target-values.md`` §3.1.

Why this exists
---------------
The Rust proxies (Hilbert-envelope roughness, spectral-centroid
sharpness) are dimensionless and only comparable to themselves. They
cannot be checked against published measurements. These MOSQITO numbers
are in the same units as the literature, so they act as the **absolute
anchor**; the proxies stay as the fast, in-test relative measure. §7 of
the target-values doc records the correspondence between the two.

Usage
-----
Windows (``python`` is not on PATH, ``py`` is)::

    py -m venv tools/psychoacoustics/.venv
    tools\\psychoacoustics\\.venv\\Scripts\\python.exe -m pip install \\
        -r tools/psychoacoustics/requirements.txt

    tools\\psychoacoustics\\.venv\\Scripts\\python.exe \\
        tools/psychoacoustics/mosqito_analyze.py tmp/psychoacoustics-wav \\
        --csv tmp/psychoacoustics-wav/results.csv

    # validate the pipeline against the textbook definitions of
    # 1 asper / 1 acum before trusting any of the numbers:
    tools\\psychoacoustics\\.venv\\Scripts\\python.exe \\
        tools/psychoacoustics/mosqito_analyze.py --selftest
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np
from scipy.io import wavfile

from mosqito.sq_metrics import loudness_zwst, roughness_dw, sharpness_din_st

# ---------------------------------------------------------------------------
# Calibration
# ---------------------------------------------------------------------------

# Fallback only. The authoritative definition of this constant lives in
# Rust, at `psychoacoustics::calibration::FULL_SCALE_DB_SPL`, and is
# propagated to this script through the `.json` sidecar manifest that
# `psychoacoustics_test --wav-dir` writes next to each WAV. This literal
# is used only when a WAV has no manifest (e.g. an externally supplied
# recording), and must be kept in sync by hand if so.
#
# It is an ASSUMED value, not a measurement: the 100 km/h `mix`
# reference condition is *declared* to be 68 dB(A), which is itself an
# estimate off a secondary report of UNECE WP.29/GRB-61-01e. See the
# Rust doc comment and §3.3 / §7 of the target-values doc.
FALLBACK_FULL_SCALE_DB_SPL = 88.03

P_REF_PA = 20e-6


def full_scale_to_pascals(full_scale_db_spl: float) -> float:
    """``p[Pa] = x * 20e-6 * 10^(FULL_SCALE_DB_SPL / 20)`` — the scalar."""
    return P_REF_PA * 10.0 ** (full_scale_db_spl / 20.0)


# ---------------------------------------------------------------------------
# Representative-value policy for the time-varying metric
# ---------------------------------------------------------------------------
#
# `loudness_zwst` and `sharpness_din_st` are *stationary* methods: each
# returns a single scalar for the whole buffer. `roughness_dw` is not —
# it slides a 200 ms window (50% overlap by default) and returns one
# asper value per window, i.e. an array.
#
# Policy, and why:
#
#   * The headline number reported as "R" is the **arithmetic mean over
#     windows**. Reason: the literature anchor this project compares
#     against — Rimskaya-Korsakova et al. (2022), "The mean values for
#     roughness R are small, not exceeding ~0.2 aspers" — is explicitly
#     a mean. Using a percentile here would compare unlike quantities.
#   * R05 (the level exceeded 5% of the time, i.e. `percentile(R, 95)`)
#     is reported alongside it. Percentile statistics are the usual
#     convention in sound-quality work (N5, PA uses N5), and for these
#     steady-state synthetic buffers a large R05/R gap is a red flag
#     that the "steady state" is not actually steady.
#   * The first and last windows are DISCARDED when there are at least
#     five of them. MOSQITO's blocking pads the signal at both ends, so
#     the edge windows see an artificial amplitude ramp that shows up as
#     spurious envelope modulation — exactly the quantity being
#     measured. Interior windows only.
EDGE_WINDOWS_DROPPED = 1
MIN_WINDOWS_TO_DROP_EDGES = 5


def summarize_roughness(r_per_window: np.ndarray) -> tuple[float, float, int]:
    """Return ``(mean, R05, n_windows_used)`` per the policy above."""
    r = np.asarray(r_per_window, dtype=float).ravel()
    r = r[np.isfinite(r)]
    if r.size == 0:
        return (float("nan"), float("nan"), 0)
    if r.size >= MIN_WINDOWS_TO_DROP_EDGES:
        r = r[EDGE_WINDOWS_DROPPED : r.size - EDGE_WINDOWS_DROPPED]
    return (float(np.mean(r)), float(np.percentile(r, 95)), int(r.size))


# ---------------------------------------------------------------------------
# WAV loading
# ---------------------------------------------------------------------------


def load_wav_mono(path: Path) -> tuple[np.ndarray, float]:
    """Load a WAV as a float64 mono array in normalized (±1.0) units."""
    fs, data = wavfile.read(path)
    data = np.asarray(data)
    if data.dtype.kind == "i":
        # Not produced by our pipeline (we always write f32), but keep
        # the door open for externally supplied reference recordings.
        data = data.astype(np.float64) / float(np.iinfo(data.dtype).max)
    else:
        data = data.astype(np.float64)
    if data.ndim == 2:
        # Match the Rust side's mono sum exactly: (L + R) / 2.
        data = data.mean(axis=1)
    return data, float(fs)


def load_manifest(wav_path: Path) -> dict:
    """Load the sidecar `.json` written next to the WAV, if present."""
    manifest_path = wav_path.with_suffix(".json")
    if not manifest_path.is_file():
        return {}
    with manifest_path.open(encoding="utf-8") as f:
        return json.load(f)


# ---------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------


@dataclass
class Row:
    """One WAV's worth of results, MOSQITO alongside the Rust proxies."""

    name: str
    label: str = ""
    source: str = ""
    rpm: float = float("nan")
    load: float = float("nan")
    speed_mps: float = float("nan")
    noise_mode: str = ""
    wind_lpf_mode: str = ""
    seconds: float = float("nan")
    full_scale_db_spl: float = float("nan")
    # Absolute level actually presented to MOSQITO.
    spl_db: float = float("nan")
    dba: float = float("nan")
    # MOSQITO (standard-compliant, absolute units).
    loudness_sone: float = float("nan")
    sharpness_acum: float = float("nan")
    roughness_asper: float = float("nan")
    roughness_asper_r05: float = float("nan")
    roughness_windows: int = 0
    # Rust W1 proxies (dimensionless), copied from the manifest.
    proxy_roughness: float = float("nan")
    proxy_sharpness: float = float("nan")
    proxy_fluctuation: float = field(default=float("nan"))
    proxy_loudness_a_rms: float = float("nan")
    proxy_annoyance: float = float("nan")


def spl_db(p_pa: np.ndarray) -> float:
    rms = float(np.sqrt(np.mean(np.square(p_pa))))
    if rms <= 0.0:
        return float("-inf")
    return 20.0 * math.log10(rms / P_REF_PA)


def analyze_wav(
    path: Path,
    override_full_scale: float | None,
    normalize_dba: float | None = None,
) -> Row:
    """Analyze one WAV.

    ``normalize_dba`` rescales the buffer to a fixed A-weighted level
    before analysis. This exists to answer the §A question "is wind's
    roughness genuinely small, or is the proxy under-reading it?" —
    which cannot be settled from the as-mixed buffers, because wind sits
    ~15 dB below road there and *both* metrics are level-dependent.

    Scaling by a gain ``g`` transforms the Rust proxies exactly, because
    each is a homogeneous function of the signal amplitude:

    * proxy R = RMS of a bandpassed envelope → degree 1 → ``* g``
    * proxy F = variance of a lowpassed envelope → degree 2 → ``* g**2``
    * proxy N = A-weighted RMS → degree 1 → ``* g``
    * proxy S = spectral centroid → degree 0 → unchanged

    so the proxy columns can be level-matched analytically without
    re-running the synthesizer. (That degree-1 dependence is itself the
    finding: the proxy R scales with loudness, whereas Daniel–Weber
    roughness only rises by ~3x per 40 dB.)
    """
    x, fs = load_wav_mono(path)
    manifest = load_manifest(path)

    full_scale = (
        override_full_scale
        if override_full_scale is not None
        else float(manifest.get("full_scale_db_spl", FALLBACK_FULL_SCALE_DB_SPL))
    )
    p = x * full_scale_to_pascals(full_scale)

    row = Row(name=path.stem, full_scale_db_spl=full_scale)
    row.label = manifest.get("label") or ""
    row.source = manifest.get("source", "")
    row.rpm = float(manifest.get("rpm", float("nan")))
    row.load = float(manifest.get("load", float("nan")))
    row.speed_mps = float(manifest.get("speed_mps", float("nan")))
    row.noise_mode = manifest.get("noise_mode", "")
    row.wind_lpf_mode = manifest.get("wind_lpf_mode", "")
    row.seconds = float(manifest.get("seconds", len(x) / fs if fs else float("nan")))
    proxy = manifest.get("proxy", {})
    row.proxy_roughness = float(proxy.get("roughness", float("nan")))
    row.proxy_sharpness = float(proxy.get("sharpness", float("nan")))
    row.proxy_fluctuation = float(proxy.get("fluctuation", float("nan")))
    row.proxy_loudness_a_rms = float(proxy.get("loudness_a_weighted_rms", float("nan")))
    row.proxy_annoyance = float(proxy.get("annoyance", float("nan")))
    dbfs_a = proxy.get("a_weighted_dbfs")
    if dbfs_a is not None:
        row.dba = float(dbfs_a) + full_scale

    if normalize_dba is not None and math.isfinite(row.dba):
        gain = 10.0 ** ((normalize_dba - row.dba) / 20.0)
        p = p * gain
        row.dba = normalize_dba
        row.proxy_roughness *= gain
        row.proxy_fluctuation *= gain**2
        row.proxy_loudness_a_rms *= gain
        # proxy_sharpness is scale-invariant; proxy_annoyance mixes
        # degrees, so it is dropped rather than reported wrong.
        row.proxy_annoyance = float("nan")

    row.spl_db = spl_db(p)

    # A pure-silence buffer (e.g. `--source wind --speed 0`) has no
    # defined sharpness — DIN 45692 divides by total loudness. Skip
    # rather than let MOSQITO emit a divide-by-zero warning and a NaN.
    if not np.any(p):
        return row

    n, _n_spec, _bark = loudness_zwst(p, fs)
    row.loudness_sone = float(np.mean(np.atleast_1d(n)))

    s = sharpness_din_st(p, fs)
    row.sharpness_acum = float(np.mean(np.atleast_1d(s)))

    r_windows, _r_spec, _bark, _time = roughness_dw(p, fs, overlap=0.5)
    mean_r, r05, n_used = summarize_roughness(r_windows)
    row.roughness_asper = mean_r
    row.roughness_asper_r05 = r05
    row.roughness_windows = n_used

    return row


# ---------------------------------------------------------------------------
# Self-test: validate the pipeline against the *definitions* of the units
# ---------------------------------------------------------------------------


def selftest() -> int:
    """Reproduce the textbook reference stimuli for 1 asper and 1 acum.

    If the Pa conversion or the argument order were wrong, these would
    come out badly off. Run this before believing any absolute number
    the pipeline reports.

    * **1 asper** — 1 kHz carrier, 70 Hz modulation, 100% modulation
      depth, 60 dB SPL. (Zwicker & Fastl; quoted in §2.3 of the
      target-values doc.)
    * **1 acum** — narrowband noise centred on 1 kHz with a bandwidth
      below 150 Hz, at 60 dB SPL. (DIN 45692 reference, quoted from the
      HEAD acoustics application note in §1 of the doc.)
    """
    fs = 48_000.0
    rng = np.random.default_rng(0xB1B2B3)
    ok = True

    def at_60_db(sig: np.ndarray) -> np.ndarray:
        rms = float(np.sqrt(np.mean(np.square(sig))))
        return sig * (P_REF_PA * 10.0 ** (60.0 / 20.0) / rms)

    # --- 1 asper reference -------------------------------------------------
    t = np.arange(0, 2.0, 1.0 / fs)
    am = (1.0 + 1.0 * np.sin(2 * np.pi * 70.0 * t)) * np.sin(2 * np.pi * 1000.0 * t)
    am = at_60_db(am)
    r_windows, _, _, _ = roughness_dw(am, fs, overlap=0.5)
    r_mean, r05, n_used = summarize_roughness(r_windows)
    print(
        f"1-asper reference (1 kHz / 70 Hz AM / m=1 / 60 dB): "
        f"R = {r_mean:.3f} asper (R05 {r05:.3f}, {n_used} windows)"
    )
    if not (0.7 <= r_mean <= 1.4):
        print("  !! expected ~1.0 asper — pipeline calibration is suspect")
        ok = False

    # --- 1 acum reference --------------------------------------------------
    # 1 kHz-centred narrowband noise, 100 Hz wide (< 150 Hz per the
    # standard's reference stimulus), built by masking a white-noise
    # spectrum.
    n = int(fs * 2.0)
    white = rng.standard_normal(n)
    spectrum = np.fft.rfft(white)
    freqs = np.fft.rfftfreq(n, 1.0 / fs)
    spectrum[(freqs < 950.0) | (freqs > 1050.0)] = 0.0
    narrowband = at_60_db(np.fft.irfft(spectrum, n))
    s = float(np.mean(np.atleast_1d(sharpness_din_st(narrowband, fs))))
    print(f"1-acum reference (1 kHz narrowband noise, 100 Hz BW, 60 dB): S = {s:.3f} acum")
    if not (0.7 <= s <= 1.3):
        print("  !! expected ~1.0 acum — pipeline calibration is suspect")
        ok = False

    # --- loudness sanity ---------------------------------------------------
    # A 1 kHz tone at 40 dB SPL is 1 sone by definition.
    tone = at_60_db(np.sin(2 * np.pi * 1000.0 * t)) * 10.0 ** (-20.0 / 20.0)
    n_sone, _, _ = loudness_zwst(tone, fs)
    n_sone = float(np.mean(np.atleast_1d(n_sone)))
    print(f"1-sone reference (1 kHz tone @ 40 dB SPL): N = {n_sone:.3f} sone")
    if not (0.7 <= n_sone <= 1.4):
        print("  !! expected ~1.0 sone — pipeline calibration is suspect")
        ok = False

    print("selftest:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

# (column title, Row attribute, per-cell format spec, column width)
TABLE_COLUMNS = [
    ("label", "label", "{}", 11),
    ("source", "source", "{}", 6),
    ("m/s", "speed_mps", "{:.1f}", 5),
    ("rpm", "rpm", "{:.0f}", 5),
    ("dB(A)", "dba", "{:.1f}", 6),
    ("N sone", "loudness_sone", "{:.2f}", 7),
    ("S acum", "sharpness_acum", "{:.3f}", 7),
    ("R asper", "roughness_asper", "{:.4f}", 8),
    ("R05", "roughness_asper_r05", "{:.4f}", 7),
    ("proxyR", "proxy_roughness", "{:.4f}", 8),
    ("proxyS", "proxy_sharpness", "{:.3f}", 7),
    ("proxyF", "proxy_fluctuation", "{:.6f}", 9),
]


def print_table(rows: list[Row]) -> None:
    header = " ".join(title.rjust(w) for title, _, _, w in TABLE_COLUMNS)
    print(header)
    print("-" * len(header))
    for row in rows:
        cells = []
        for _title, attr, fmt, width in TABLE_COLUMNS:
            value = getattr(row, attr)
            try:
                cell = fmt.format(value)
            except (TypeError, ValueError):
                cell = str(value)
            cells.append(cell.rjust(width))
        print(" ".join(cells))


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "wav_dir",
        nargs="?",
        type=Path,
        help="directory of WAVs written by `psychoacoustics_test --wav-dir`",
    )
    parser.add_argument("--csv", type=Path, help="also write the full result table here")
    parser.add_argument(
        "--pattern",
        default="*.wav",
        help="glob selecting which WAVs in the directory to analyze "
        "(the run is slow — roughness_dw dominates — so narrow it when "
        "you only care about a few cells)",
    )
    parser.add_argument(
        "--full-scale-db-spl",
        type=float,
        default=None,
        help="override the calibration from the sidecar manifests (dB SPL). "
        "Do NOT use this mid-A/B — it rescales every metric at once.",
    )
    parser.add_argument(
        "--normalize-dba",
        type=float,
        default=None,
        help="rescale every buffer to this A-weighted level before analysis, so "
        "sources can be compared at matched loudness (see B4 / §A)",
    )
    parser.add_argument(
        "--selftest",
        action="store_true",
        help="validate the pipeline against the definitions of 1 asper / 1 acum / 1 sone",
    )
    args = parser.parse_args(argv)

    if args.selftest:
        return selftest()

    if args.wav_dir is None:
        parser.error("wav_dir is required unless --selftest is given")

    wavs = sorted(args.wav_dir.glob(args.pattern))
    if not wavs:
        print(f"no WAVs matching {args.pattern!r} in {args.wav_dir}", file=sys.stderr)
        return 1

    rows: list[Row] = []
    for i, path in enumerate(wavs, 1):
        print(f"[{i}/{len(wavs)}] {path.name}", file=sys.stderr)
        rows.append(analyze_wav(path, args.full_scale_db_spl, args.normalize_dba))

    # Stable, readable ordering: by source, then by speed.
    source_order = {"engine": 0, "road": 1, "wind": 2, "mix": 3}
    rows.sort(key=lambda r: (source_order.get(r.source, 99), r.speed_mps, r.rpm))

    print_table(rows)

    if args.csv:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(asdict(rows[0]).keys()))
            writer.writeheader()
            for row in rows:
                writer.writerow(asdict(row))
        print(f"\nwrote {args.csv}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
