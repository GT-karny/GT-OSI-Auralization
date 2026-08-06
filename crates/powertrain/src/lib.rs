//! Powertrain sound source models.
//!
//! Phase 4 — pulse-train based ICE additive synthesis built around a
//! harmonic stack over the firing frequency
//! `f_fire = cylinders × rpm / 120`.
//!
//! Phase 5 — add an exhaust processing chain (feedback comb that models
//! a 1D standing-wave pipe, plus a parallel bank of RBJ bandpass
//! formants) and two broadband noise voices (low-passed intake whoosh
//! and high-passed mechanical/valvetrain tick), both modulated by
//! normalized engine speed. Everything passes through `tanh()` for
//! natural soft-clipping before the preset's output gain.
//!
//! Phase 6a (realism pass) — load/throttle-dependent spectral tilt of
//! the harmonic stack, per-firing cycle-to-cycle variability (frequency
//! and amplitude jitter), a Voss-McCartney pink-noise intake backbone,
//! and a new load-tracked combustion-noise voice (band-passed noise
//! with an independent attack/release envelope follower). Rationale is
//! documented in `docs/investigations/engine-sound-realism.md`; the
//! short version is that real engines at the same RPM but different
//! load sound nothing alike, that integer-harmonic sine stacks sound
//! organ-like without per-cycle jitter, and that intake/combustion
//! turbulence is 1/f, not white.
//!
//! Phase 7a (per-cylinder independence) — every cylinder carries its
//! own firing envelope, pulse-burst envelope, cycle-to-cycle jitter
//! RNG, and a persistent amplitude bias (manufacturing / injector /
//! compression-ratio tolerance). The harmonic stack is still driven by
//! a single firing phase so that its integer harmonics stay at
//! `k × f_fire`, but it is gated by the *currently firing* cylinder's
//! envelope and amp-mult — which means adjacent firings pull from
//! independent jitter streams instead of sharing a single per-cycle
//! perturbation. The pulse-burst layer is the sum of per-cylinder
//! envelopes so adjacent bursts can overlap physically instead of
//! stomping on each other. Together these break strict N-cylinder
//! periodicity and introduce natural content at the engine-cycle rate
//! (f_fire / N_cyl), which is what you hear in real idle recordings
//! as the "loping" sub-harmonic. Rationale and literature refs in
//! `docs/investigations/engine-sound-realism-phase7a.md`.
//!
//! Phase 7b (pressure-release pulse primitive) — the per-firing
//! decay-IIR envelope and the load-blended brightness tilt are
//! replaced by a single closed-form pulse shape inspired by Dörfler
//! et al.'s Pulse-Train-Resonator (arXiv:2603.09391):
//!
//! ```text
//! E(φ)     = (1 − exp(−α·φ)) · exp(−β·φ)
//! φ_mod    = 2π · (φ/2π)^ν
//! pulse    = E(φ) · Σₖ aₖ · q^k · sin(k · φ_mod)       where q = exp(−½·λ)
//! ```
//!
//! `φ` is the within-firing-cycle phase in `[0, 2π)`, identical to
//! Phase 7a's `firing_phase`. `α` controls attack sharpness, `β`
//! controls tail length, `ν` is a thermodynamic phase-bend that
//! compresses the attack (hot leading edge) and stretches the tail,
//! and `λ` is a per-harmonic spectral-tilt coefficient that takes the
//! place of Phase 6a's `brightness_floor`. All four parameters are
//! linearly interpolated between an *idle* and a *WOT* set by `load`,
//! which replaces the old per-cycle decay-time-constant machinery
//! with a physically-grounded mapping: higher load → sharper attack,
//! longer tail, harder onset, brighter spectrum. The harmonic
//! amplitudes `aₖ` are the existing `harmonic_amplitudes` slots; the
//! existing half-order bank is kept as an additive layer and also
//! gated by `E(φ)`, so both pulse and half-order content live or die
//! with each firing. Rationale and literature pointers are in
//! `docs/investigations/engine-sound-realism-phase7b.md`.
//!
//! Phase 7c (DFCO / overrun crackle) — detects throttle-lift at high
//! RPM via a one-pole smoothed-load follower (`smooth_load > 0.35 &&
//! current load < 0.08 && rpm > dfco_rpm_threshold_norm × redline`)
//! and enters a deceleration fuel-cutoff state. While in DFCO the
//! pulse-primitive harmonic stack and the combustion pulse-burst
//! voice are attenuated by a smoothed `dfco_harmonic_scale` gain
//! (~0.20) representing the near-absence of combustion; meanwhile a
//! parallel "crackle" voice fires Poisson-distributed short
//! band-passed noise pops (~12 Hz average, ~1.5 ms each, band-passed
//! at ~2.5 kHz) that reproduce the "burble on lift" cue that lean
//! unburned fuel makes as it hits the hot exhaust. Intake,
//! mechanical and road-noise voices are left untouched because they
//! are independent of combustion. Rationale and literature refs in
//! `docs/investigations/engine-sound-realism-phase7c.md`.
//!
//! Phase 7d (displacement-perception fix) — user feedback on the
//! Phase 7c preset was "it doesn't feel like there's any displacement
//! — it sounds like a motorcycle". Literature pass in
//! `docs/investigations/engine-sound-displacement-perception.md`
//! mapped the complaint to concrete psycho-acoustic findings:
//!
//!   - bike sound is dominated by 800–2000 Hz (Ming et al. 2014);
//!   - passenger-car sound peaks at 100–400 Hz with structural
//!     booming 25–63 Hz (Braasch & Fels 2022, SAE 2019-26-0171);
//!   - psycho-acoustic sportiness = f(roughness, sharpness, tonality)
//!     — higher sharpness / upper-mid content directly reads as
//!     "motorcycle" (Kim et al. 2018, Lee & Lee 2020);
//!   - the Phase 7c preset was loudest in exactly the motorcycle
//!     support band (combustion-roar centre 1200 Hz, pulse-burst
//!     centre 1500 Hz, 3 dB/harmonic roll-off) and had no DSP
//!     element producing energy below ~100 Hz.
//!
//! Phase 7d therefore:
//!
//!   1. lowers the exhaust-comb fundamental 117 → 50 Hz so its peak
//!      row lands in the car-characteristic 100–400 Hz band and
//!      reinforces the 25–63 Hz booming band;
//!   2. moves the combustion-roar voice 1200 → 700 Hz and the
//!      pulse-burst voice 1500 → 900 Hz, and reduces their mixes
//!      (0.22 → 0.18, 0.35 → 0.22) to pull energy out of the
//!      motorcycle support band;
//!   3. steepens the harmonic-stack roll-off from ~3 dB/harmonic to
//!      ~6 dB/harmonic so upper orders do not bleed into 1–2 kHz
//!      at high rpm, and boosts `pulse_lambda_wot` 0.15 → 0.20 so
//!      the WOT brightness tilt is less aggressive;
//!   4. softens `pulse_alpha_wot` 7.0 → 5.5 to reduce the sharp
//!      leading-edge transient that inflates Zwicker sharpness;
//!   5. rebalances the half-order bank toward the 0.5 / 1.5 orders
//!      so the sub-integer firing content lands in the booming
//!      band at low rpm;
//!   6. adds a new **body resonator** — a Q = 7 bandpass at 55 Hz
//!      excited by the Phase 7b pressure-release envelope. This is
//!      the only DSP element in the whole synth that puts energy
//!      directly in the 25–63 Hz booming band, and it is what makes
//!      the preset sound structurally "big" rather than tonally
//!      "sporty". Mix = 0.55.
//!
//! Rationale, literature pointers, and per-parameter reasoning in
//! `docs/investigations/engine-sound-displacement-perception.md`.
//!
//! Phase 7e (2 L heft pass) — user feedback after Phase 7d was
//! "it's much better, but it still feels light — I want it to weigh
//! about as much as a 2 L engine". Phase 7d had pushed the spectrum
//! out of the motorcycle band and added a single narrow 55 Hz
//! booming resonator, but the residual "lightness" came from three
//! effects that a single high-Q peak cannot produce:
//!
//!   - Real cabins have *multi-modal* structural resonance in the
//!     40–200 Hz region (Dupré et al., Acta Acustica 2023;
//!     Genuit, S&V 2009). A single Q = 7 peak at 55 Hz sounds
//!     "tonal" and covers a single narrow band; three overlapping
//!     Q ≈ 3–4 peaks at 45 / 80 / 140 Hz cover the whole booming +
//!     mid-bass region.
//!   - A narrow resonator only rings *at firings* — between firings
//!     it decays, which reads as "tapping" instead of "sustained
//!     weight". Adding a small pink-noise "ground" bed to the body
//!     bank gives the resonators continuous steady-state energy,
//!     turning the ring-after-kick response into a continuous
//!     filtered-noise floor that the firings modulate on top of.
//!   - Even-order distortion adds "body"/"warmth" (Sound on Sound
//!     psychoacoustic enhancers primer). Phase 7d had
//!     `waveshaper_asymmetry = 0.15` which is subtle; bumping to
//!     0.25 adds audible chest without going overtly growly.
//!
//! Phase 7e therefore:
//!
//!   1. replaces the single-mode `body_resonance_*` scalar fields
//!      with a `body_resonances: Vec<(f, q, mix)>` bank and puts
//!      3 modes at 45 Hz Q=3.5, 80 Hz Q=3.5, 140 Hz Q=3.0 in the
//!      i4_na preset;
//!   2. adds `body_pink_excite_mix` and feeds a small pink-noise
//!      bed (default 0.06) into the body bank alongside the
//!      per-firing envelope;
//!   3. raises `exhaust_feedback` 0.50 → 0.62 so the 50 Hz comb
//!      peaks have ≈50 ms ring time (muffler cavity depth);
//!   4. raises `waveshaper_asymmetry` 0.15 → 0.25.
//!
//! Rationale and literature pass in
//! `docs/investigations/engine-sound-2l-heft.md`.
//!
//! Phase 7f (modern direct-injection character pass) — user feedback
//! after Phase 7e landed the 2 L heft was "it sounds like an OLD
//! 2 L NA I4". Phase 7e's `pulse_alpha_wot = 5.5` and 1.5 ms pulse
//! burst tail gave a soft, port-injected-era combustion feel; modern
//! gasoline direct-injection (GDI) engines of the same displacement
//! (Mazda Skyactiv-G, Toyota Dynamic Force, VW FSI) radiate a
//! perceptibly different character: sharper combustion onset from
//! higher compression ratio + stratified-ish fuel distribution,
//! tighter per-firing articulation as blowdown gradient steepens,
//! and a characteristic high-frequency "tick" at each firing from
//! the solenoid / piezo injector body + valve seat resonance.
//!
//! Phase 7f therefore:
//!
//!   1. raises `pulse_alpha_wot` 5.5 → 6.5 so the WOT leading-edge
//!      rise time shortens from ~0.78 ms to ~0.66 ms at redline —
//!      sharper than Phase 7e, still softer than the pre-7d 0.61 ms
//!      that had triggered the "motorcycle" complaint;
//!   2. tightens `pulse_burst_tau_s` 1.5 ms → 0.8 ms so each
//!      per-firing blowdown pop is clearly distinct rather than
//!      smearing into its successor at mid / high rpm;
//!   3. adds a new **injector click** voice — a short (0.5 ms)
//!      per-firing band-passed noise blip at 3500 Hz Q = 4.5,
//!      load-scaled and DFCO-gated, that reproduces the
//!      solenoid-click cue which most clearly distinguishes a
//!      modern GDI from an older PFI engine of the same size.
//!
//! Phase 7e's body resonator bank, exhaust cavity Q, pink ground
//! bed, and waveshaper asymmetry are **all retained unchanged** —
//! Phase 7f adds modernity on top of the heft rather than trading
//! it away. Rationale and per-knob reasoning in
//! `docs/investigations/engine-sound-modern-di-character.md`.
//!
//! # Real-time contract
//!
//! All allocation happens in [`IceAdditiveSynth::new`]. `tick` is a pure
//! RT hot path: no `Vec` growth, no locking, no syscalls, no tracing.
//! Per-cylinder state is kept on stack-allocated fixed-size arrays
//! sized by [`MAX_CYLINDERS`], with `n_cyl` caching the active count.
//! The Phase 7b pulse primitive costs two `exp()`, one `powf()`, and
//! `K` `sin()` calls per sample (`K` = harmonic count), which at
//! 48 kHz is well inside a typical RT budget.

mod config;
mod dsp;
mod synth;

#[cfg(test)]
mod tests;

pub use config::{HarmonicPhaseMode, IceConfig, PowertrainKind, MAX_CYLINDERS};
pub use dsp::PeakLimiter;
pub use dsp::{StereoPeakLimiter, DEFAULT_LIMITER_ATTACK_S};
pub use synth::IceAdditiveSynth;
