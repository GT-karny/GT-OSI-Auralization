# Engine-sound realism — Phase 7 investigation and Phase 7a notes

## Problem statement

After Phase 6c the in-cabin ICE synth still sounded synthetic. Characteristic
user feedback: *「ガソリンが燃えている感がない / it doesn't sound like fuel is
actually burning」*. The phases 4–6 additive-plus-noise pipeline models the
*result* of combustion (integer firing harmonics, pink intake, load-tracked
broadband roar) but not the *mechanism* — there is no notion of an individual
cylinder firing, no per-cylinder state, and the pulse-shape driving the
harmonic stack is a unipolar decay-to-floor envelope multiplying a sum of
sines. The only per-cycle variability is a single shared `(freq_mult,
amp_mult)` pair that gets re-rolled on every firing wrap, which means
successive firings within the same engine cycle share one perturbation and the
pattern is strictly N-periodic in every other dimension.

This doc captures the literature search that produced the Phase 7 plan and
the rationale for why Phase 7a focuses on per-cylinder independence first.

## Literature pass (2022–2026)

The most actionable recent reference is Dörfler et al., *Physics-Informed
Neural Engine Sound Modeling with Differentiable Pulse-Train Synthesis*
([arXiv 2603.09391](https://arxiv.org/abs/2603.09391)). Its ablation shows
that per-cylinder independent impulse trains with learned ±40°CA timing per
cylinder is the single largest reconstruction-loss improvement over a pure
harmonic-plus-noise baseline. The PTR model also uses a bipolar pressure-
release pulse shape `E(φ)·Σₖ aₖ sin(k·φ_mod)` rather than a unipolar
envelope × sine, and a pair of Karplus–Strong waveguides in place of a
single feedback comb — but the per-cylinder impulse train is what moved the
error metric most.

For listening-test evidence: Dupré, Denjean, Aramaki, Kronland-Martinet,
*Analysis by synthesis of engine sounds for the design of dynamic auditory
feedback of electric vehicles*, Acta Acustica 7 (2023) — 129-participant
study. The single most important transformation for perceived realism was
the formant / transfer-function layer. A related but less-perceptually-
relevant finding: narrow-band stationary random modulations alone did
*not* move the MOS metric, so the "jitter one parameter and call it done"
approach is a dead end.

For cycle-to-cycle and cylinder-to-cylinder variability magnitude: production
gasoline engines show 1–3% COV of IMEP under normal operation and cylinder-
to-cylinder dispersion that is almost as large as cycle-to-cycle dispersion
(ScienceDirect *Cyclic Variability* overview; Duan et al. 2024,
<https://scijournals.onlinelibrary.wiley.com/doi/10.1002/ese3.1879>). Phase
6a's CCV anchor of ±1.2% frequency and ±6% amplitude sits inside the normal
band. Phase 7a adds a persistent ±3% cylinder-to-cylinder amplitude bias
(`cyl_bias_depth = 0.03`) which matches typical injector-flow, compression-
ratio and ring-seal tolerances.

For the exhaust model: Boccon et al., *Physically informed car engine sound
synthesis for virtual and augmented environments*
(<https://www.researchgate.net/publication/280086598>) confirm that a
waveguide network beats a single comb for "cupped" exhaust character; Julius
Smith's *Physical Modeling Using Digital Waveguides*
(<https://ccrma.stanford.edu/~jos/pmudw/pmudw.pdf>) is the canonical
reference. Dörfler's Karplus–Strong loop per cylinder bank is a direct
application of this. **However**, no cited paper runs a perceptual A/B test
isolating "single comb vs waveguide" as the independent variable, so the
expected realism gain is speculative. This is deferred to a later phase.

## Phase 7 plan (three PRs)

Ranked by expected perceptual ROI vs. implementation effort, grounded in the
literature above:

### Phase 7a — Per-cylinder independence (this PR)

Every cylinder carries its own:

- Firing envelope state (`cyl_firing_env[i]`) with independent decay
- Pulse-burst envelope state (`cyl_pulse_env[i]`)
- Cycle-to-cycle frequency and amplitude jitter multipliers
  (`cyl_freq_mult[i]`, `cyl_amp_mult[i]`) drawn from an **independent**
  RNG stream (`cyl_rng[i]`)
- Persistent amplitude bias (`cyl_bias[i]`, drawn once in `new()` from
  a seeded bias RNG)

The single integer-harmonic phase accumulator is kept so that harmonics
still land at `k × f_fire`, but it is now gated by the *currently firing*
cylinder's envelope and amp-mult. Adjacent firings in the same engine
cycle pull their perturbation from four independent streams, and the
persistent bias gives a stable "loping" pattern at the engine-cycle rate
`f_fire / N_cyl` (≈6.7 Hz at 800 rpm idle for an I4) that the pre-7a
single-state scheme could not produce because its firings were strictly
4-periodic.

Why this first: it is the highest-impact structural change in Dörfler's
ablation, it is a pure state-split refactor with no new DSP primitives,
and it unlocks Phase 7b (per-cylinder pulse-shape) by making each cylinder
a first-class object that Phase 7b can then mutate independently.

**Scope rules:**

- Keep the integer harmonic stack (no new pulse primitive yet).
- Keep the half-order bank and the asymmetric tanh clip.
- No new exhaust topology.
- No transition period — `cyl_bias_depth = 0.03` goes straight into the
  `i4_na` preset, changing the default timbre immediately. The user has
  confirmed they want this.

**RT contract:** per-cylinder arrays are `[T; MAX_CYLINDERS]` (stack-
allocated, `MAX_CYLINDERS = 12`) with `n_cyl` caching the active count.
No allocation in `tick`. All iteration is bounded by `n_cyl`.

### Phase 7b — Dörfler-style pressure-release pulse primitive (next PR)

Replace `firing_env × Σ harmonic · sin(k·phase)` with a bipolar pulse
shape per firing:

```
E(φ) = (1 - exp(-α·φ)) · exp(-β·φ)          // attack then decay
φ_mod = 2π · (φ / 2π).powf(ν)                // thermodynamic phase bend
pulse = E(φ) · Σₖ aₖ · exp(-0.5·k·λ) · sin(k · φ_mod)
```

Load modulates `(α, β, ν, λ)`:

- Idle: `α=4.0, β=2.0, ν=0.70, λ=0.25` — softer, rounder burn
- WOT: `α=7.0, β=1.2, ν=0.55, λ=0.15` — sharper onset, longer tail,
  brighter spectrum

This folds the Phase 6a brightness-tilt, the Phase 6b firing envelope, and
most of the Phase 6c asymmetric clipper into one physically-grounded
primitive. The per-cylinder state from Phase 7a lets each cylinder have
its own `(α_i, β_i)` jitter on top, which is the sense in which Phase 7a
"enables" 7b.

Keeping the existing half-order bank as an additive layer (user
confirmed): it is orthogonal to the pulse primitive and still fills the
30–350 Hz "engine body" region between integer firing harmonics.

### Phase 7c — DFCO / overrun state + crackle pulses (third PR)

Add a `load_prev: f32` and derive a deceleration fuel cutoff state:

```
load_delta = load_prev - load
in_dfco = load_delta > 0.15 && rpm > 0.45 * redline_rpm
```

Then (a) cut the harmonic stack level to ~0.2 while in DFCO, (b) open a
Poisson trigger (~8–15 Hz) for short `α=12, β=6` "crackle" pulses routed
through a separate narrow BP at ~2.5 kHz. This is the "burble on lift"
cue that is completely absent from Phase 6c. Dörfler's PTR has an
explicit `g_DFCO` gate for the same purpose.

## Phase 8 candidates (deferred, measure first)

- Karplus–Strong waveguide pair replacing the single feedback comb
- Combustion-chamber cavity resonator (~6 kHz, Q~15, τ~3 ms per firing)
  for "crack" character near redline
- Separate intake / block / tailpipe EQ paths matching the Dupré et al.
  Acta Acustica 2023 finding that formants dominate perceived realism

## Key references (all verified via WebFetch during the Phase 7 research
pass)

- Dörfler et al., *Physics-Informed Neural Engine Sound Modeling with
  Differentiable Pulse-Train Synthesis*, arXiv.
  <https://arxiv.org/abs/2603.09391>
- Dupré, Denjean, Aramaki, Kronland-Martinet, *Analysis by synthesis of
  engine sounds for the design of dynamic auditory feedback of electric
  vehicles*, Acta Acustica 7 (2023).
  <https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus220112/aacus220112.html>
- Maunder et al., *Real-time sound synthesis of pass-by noise: comparison
  of spherical harmonics and time-varying filters*, Acta Acustica 7 (2023).
  <https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus230062/aacus230062.html>
- Boccon et al., *Physically informed car engine sound synthesis for virtual
  and augmented environments*, SIVE 2015 and follow-ups.
  <https://www.researchgate.net/publication/280086598_Physically_informed_car_engine_sound_synthesis_for_virtual_and_augmented_environments>
- Smith, J.O. III, *Physical Modeling Using Digital Waveguides*, CCRMA.
  <https://ccrma.stanford.edu/~jos/pmudw/pmudw.pdf>
- ScienceDirect overview, *Wiebe Function*.
  <https://www.sciencedirect.com/topics/engineering/wiebe-function>
- ScienceDirect overview, *Cyclic Variability*.
  <https://www.sciencedirect.com/topics/engineering/cyclic-variability>
- Duan et al. (2024), *The mechanism and effect factors of the combustion
  cycle-to-cycle variations in the spark ignition engine*, Wiley.
  <https://scijournals.onlinelibrary.wiley.com/doi/10.1002/ese3.1879>
