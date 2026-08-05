# MOSQITO psychoacoustic analysis pipeline (B1–B4)

Standard-compliant psychoacoustic measurement of the synthesizer output,
in **absolute units** (sone / acum / asper) so the numbers can be
compared against published literature values.

Deliberately kept **outside the Rust workspace**: this is Python, it is
offline analysis, and it must never become a build dependency of the
audio path.

Background and results: [`docs/investigations/noise-graininess-target-values.md`](../../docs/investigations/noise-graininess-target-values.md)
(§3 for the rationale, §7 for the measured target table).

## What it measures

| metric | via | standard | unit |
|---|---|---|---|
| loudness N | `loudness_zwst` | ISO 532-1 (Zwicker, stationary) | sone |
| sharpness S | `sharpness_din_st` | DIN 45692 | acum |
| roughness R | `roughness_dw` | Daniel & Weber | asper |

**Fluctuation strength is not available** — MOSQITO does not implement
it. F continues to come from the Rust proxy in
[`crates/psychoacoustics`](../../crates/psychoacoustics/src/lib.rs), and
stays dimensionless.

## Setup (Windows)

`python` is not on PATH here; `py` is.

```powershell
py -m venv tools\psychoacoustics\.venv
tools\psychoacoustics\.venv\Scripts\python.exe -m pip install -r tools\psychoacoustics\requirements.txt
```

`requirements.txt` is fully pinned on purpose — see the comment at the
top of that file.

## Validate before trusting anything

```powershell
tools\psychoacoustics\.venv\Scripts\python.exe tools\psychoacoustics\mosqito_analyze.py --selftest
```

This reproduces the textbook reference stimuli that *define* the units
(1 kHz/70 Hz/m=1/60 dB → 1 asper; 1 kHz narrowband noise at 60 dB →
1 acum; 1 kHz tone at 40 dB → 1 sone). If the pascal conversion or the
calibration constant were wrong, these would come out visibly off.

## Run the condition matrix

```powershell
tools\psychoacoustics\.venv\Scripts\python.exe tools\psychoacoustics\run_matrix.py `
    --out tmp\psychoacoustics-wav --csv tmp\psychoacoustics-wav\results.csv
```

That builds `psychoacoustics_test` in release mode, dumps 20 WAVs
(4 sources × 5 conditions) with sidecar JSON manifests, and prints a
table with the MOSQITO values and the Rust W1 proxies side by side.

To run an A/B leg, forward flags after a bare `--`:

```powershell
... run_matrix.py --out tmp\ab-white --skip-build -- --noise-mode white
... run_matrix.py --out tmp\ab-lfn   --skip-build -- --noise-mode lfn
```

## Calibration

Every metric here is **level-dependent**, so the pipeline needs to know
what SPL a full-scale sample represents. That declaration lives in Rust,
at [`psychoacoustics::calibration::FULL_SCALE_DB_SPL`](../../crates/psychoacoustics/src/calibration.rs),
and reaches this script through each WAV's `.json` manifest.

It is an **assumed** value (the 100 km/h `mix` condition is *declared* to
be 68 dB(A), estimated from a secondary report of UNECE WP.29/GRB-61-01e
— not measured). Treat the absolute values as an order-of-magnitude
anchor.

**Do not re-derive it in the middle of an A/B comparison** — it rescales
every metric for every condition at once.

To re-derive it deliberately:

```powershell
.\target\release\psychoacoustics_test.exe --source mix --speed 27.8 --rpm 2000 --load 0.25 --seconds 5 --calibrate
```

and paste the printed `implied_full_scale_db_spl` into the Rust
constant (a unit test in `calibration.rs` will fail until the recorded
reference measurement in it is updated to match).
