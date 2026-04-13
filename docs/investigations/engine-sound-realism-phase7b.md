# Phase 7b — Pressure-release pulse primitive

Follow-up to `engine-sound-realism-phase7a.md`. Phase 7a split the synth
into per-cylinder state but kept Phase 6a's envelope mechanism
(`firing_env_peak → firing_env_floor` with a decay IIR) and Phase 6a's
brightness tilt (`brightness_floor^(k-1)` blended to flat with load).
Phase 7b replaces both with a single closed-form pulse shape adapted
from Dörfler et al.'s Pulse-Train-Resonator
([arXiv 2603.09391](https://arxiv.org/abs/2603.09391)).

## The primitive

At every sample the within-cycle phase `φ ∈ [0, 2π)` (still `firing_phase`
from Phase 7a) drives:

```text
E(φ)     = (1 − exp(−α·φ)) · exp(−β·φ)
φ_mod    = 2π · (φ/2π)^ν
q        = exp(−½·λ)
pulse    = E(φ) · pulse_norm · Σₖ aₖ · q^k · sin(k · φ_mod)
```

- `α` controls the attack rate. Bigger α → sharper rise near `φ = 0`.
- `β` controls the tail decay. Smaller β → longer post-peak ring.
- `ν` is a thermodynamic phase-bend. `ν < 1` compresses the early part
  of the cycle so the sine arguments effectively run faster near TDC,
  matching the "hot leading edge" pressure history of a real combustion.
- `λ` is a per-harmonic spectral tilt. Smaller λ → brighter spectrum.
- `pulse_norm` is a precomputed constant chosen so the idle-preset
  envelope peaks at exactly `2.0`, matching Phase 7a's `firing_env_peak`
  anchor so the pre-`tanh` amplitude budget of the whole synth stays
  unchanged across the refactor. At WOT the `(α, β)` pair gives a
  larger raw peak, which naturally lifts the output on throttle
  without any extra scaling step.

All four parameters are linearly interpolated between `*_idle` and
`*_wot` anchors by `load ∈ [0, 1]`. Higher load always means sharper
attack, longer tail, harder onset, brighter spectrum — each one
separately physically motivated.

## Preset anchors (i4_na)

| Parameter | Idle | WOT |
|---|---|---|
| `pulse_alpha` | 4.0 | 7.0 |
| `pulse_beta`  | 2.0 | 1.2 |
| `pulse_nu`    | 0.70 | 0.55 |
| `pulse_lambda`| 0.25 | 0.15 |

At `(α, β) = (4, 2)` the raw envelope peaks at `φ ≈ 0.275` rad with
`E_peak ≈ 0.385`. At `(7, 1.2)` the peak is at `φ ≈ 0.274` rad with
`E_peak ≈ 0.614` — a 1.6× natural lift from load alone, before the
existing `harmonic_level_floor → 1.0` level ramp runs on top.

## Removed config fields

Obsoleted by the pulse primitive and deleted from `IceConfig`:

- `brightness_floor` — replaced by `pulse_lambda_*`. The old
  `brightness_floor^(k-1)` geometric is exactly the `q^k` damping in
  the new formula, except that Phase 6a blended it with a flat tilt
  via load, while Phase 7b varies `λ` with load directly. Cleaner.
- `firing_env_peak`, `firing_env_floor`, `firing_env_tau_s` — replaced
  by the closed-form `E(φ)`. The old per-cylinder decay IIR state
  (`cyl_firing_env`) also goes away.

`harmonic_level_floor` is kept because the pulse primitive alone is
too flat in overall level across load — the existing off-throttle →
WOT level interpolation still provides useful dynamic range.

## Why this is a realism win

Phase 6/7a's `firing_env_peak = 2.0 → firing_env_floor = 0.55` decay
never dropped below 0.55 — even the quietest part of the cycle was at
27% of peak. Real cylinders radiate essentially nothing once the
exhaust valve blowdown is over; the floor should be near zero.
Phase 7b's `E(φ)` goes to a near-zero value by `φ ≈ π`, so the cycle
has a clean dead-time that the old envelope couldn't express.

Second, the old `sin(k · phase)` basis was phase-symmetric: every
harmonic started at zero and rose uniformly. The thermodynamic
phase-bend `φ → 2π · (φ/2π)^ν` breaks that symmetry — higher-order
harmonics get compressed into the early part of the cycle in a
load-dependent way that mimics a real pressure-rise-rate increase
under load. This is what gives the "hard leading edge" perceptual cue
that made the old synth sound "synthetic".

Third, the brightness tilt is now `q^k = exp(−½·k·λ)` with `λ`
load-dependent — a physically motivated exponential spectral roll-off
in place of Phase 6a's `brightness_floor^(k-1)`. Numerically similar
at idle (`0.25` vs `0.32` for `q` vs `brightness_floor`) but the
`λ → 0.15` WOT value lifts the upper harmonics more cleanly than the
old brightness blend.

## What Phase 7b does *not* change

- The per-cylinder jitter, amplitude bias, and pulse-burst state from
  Phase 7a are untouched. The pulse primitive inherits all of them:
  `cyl_amp_mult[firing_cyl]` and `cyl_bias[firing_cyl]` still multiply
  the harmonic sum, so the 4-firing loping pattern from Phase 7a is
  still present on top of the new pulse shape.
- The half-order bank is unchanged structurally, but it is now gated
  by the same `E(φ)` envelope as the integer stack so half-order
  content lives and dies with each firing. Its per-harmonic damping
  uses the *half-order* `k` (i.e. 0.5, 1.5, 2.5, 3.5) so the tilt
  tracks the actual sub-integer frequency rather than the index.
- The pulse burst, exhaust comb + formants, pink intake, mechanical
  and combustion-noise voices are all untouched.
- The asymmetric `tanh` clipper is kept at `waveshaper_asymmetry =
  0.15`. It is possible that Phase 7b's pulse-shape asymmetry makes
  some of that redundant; a tuning pass once Phase 7c is in could
  reduce it to `~0.10`.

## Tests

Two new tests pin the Phase 7b behaviour:

- `pressure_release_pulse_starts_at_zero_and_decays_by_end_of_cycle`
  isolates a single integer harmonic, asserts the sample-0 value is
  within 5% of the cycle's peak (covers the `dp`-advance at the top of
  `tick`), asserts the peak lands in the first 40% of the firing
  cycle, and asserts the last 10% of the cycle is below 20% of peak.
- `load_increases_pulse_energy_via_shape_alone` isolates a single
  integer harmonic, sets `harmonic_level_floor = 1.0` to remove the
  level-floor interpolation, and asserts WOT RMS over one firing
  period is at least 1.3× idle RMS. The analytical prediction from
  `∫E² dφ` is ~1.78×; the 1.3× threshold leaves headroom for sine /
  harmonic-damping interaction.

Two tests had to be updated for the new envelope mechanism:

- `default_preset_has_audible_pulse_impulsiveness_at_idle` (renamed
  from `*_firing_*`) and `pulse_envelope_creates_impulsive_body_at_idle`
  (also renamed): both needed a flat-envelope reference for the "off"
  synth. The old technique of setting `firing_env_peak = firing_env_floor
  = 1.0` is gone; Phase 7b introduces a `flatten_pulse_envelope`
  helper that sets `α = 200, β = 0.001, ν = 1.0` so `E(φ) ≈ 1` across
  the entire cycle and there is no phase bend.

Two tests (`half_order_content_appears_in_body_spectrum` and
`pulse_burst_fires_impulse_at_each_firing_boundary`) use the same
helper to kill the pulse envelope when isolating other effects.

## Known open items

- **Audio comparison has not been run.** The literature predicts this
  is the single largest "stop sounding synthetic" change; a user A/B
  comparison with the previous commit is still pending.
- **Asymmetric clipper tuning.** As noted above, some of the `0.15`
  asymmetry may now be redundant. Defer until Phase 7c is in and we
  have the overrun cue to compare against.
- **Phase 7c** will add DFCO / overrun "pops" on a separate branch.
  Scope and literature refs already in
  `engine-sound-realism-phase7a.md`.

## References

- Dörfler et al., *Physics-Informed Neural Engine Sound Modeling with
  Differentiable Pulse-Train Synthesis*, arXiv.
  <https://arxiv.org/abs/2603.09391>
- ScienceDirect overview, *Wiebe Function*.
  <https://www.sciencedirect.com/topics/engineering/wiebe-function>
- Phase 7a notes: `engine-sound-realism-phase7a.md` (same directory).
