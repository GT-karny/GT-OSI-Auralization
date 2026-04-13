# Phase 7c — DFCO / overrun detection and crackle voice

Follow-up to `engine-sound-realism-phase7b.md`. Phase 7b gave the pulse
primitive a load-dependent sharpening that nails the on-throttle
character, but it left the throttle-lift transition ("burble on lift")
completely unmodelled: a real car makes a distinctive crackly sound for
several seconds after a lift at high RPM, and the pulse primitive alone
cannot produce it because it still fires a clean combustion pulse every
cycle regardless of what the load signal does.

This phase adds two mechanisms:

1. A DFCO (deceleration fuel cutoff) detector with a sticky state
   machine, a smoothed gain that attenuates the combustion-driven
   voices while in DFCO, and hysteresis against pedal noise.
2. A parallel *crackle* voice that fires Poisson-distributed short
   band-passed noise pops while in DFCO.

## The DFCO detector

Inspired by Dörfler et al.'s `g_DFCO` gate
([arXiv 2603.09391](https://arxiv.org/abs/2603.09391)) but implemented
as an explicit state machine rather than a torque-polarity gate, since
the synth receives `(rpm, load)` and not a torque signal.

State is two f32 fields plus a bool:

```rust
load_smooth: f32,      // slow-IIR recent-load follower
dfco_gain_smooth: f32, // smoothed harmonic-stack gain
in_dfco: bool,         // rising-edge state machine
```

Each sample:

```text
load_smooth += load_smooth_alpha * (load - load_smooth)
if in_dfco:
    exit if (load > DFCO_LOAD_RESUME_THRESHOLD) or (rpm_frac < enter_thresh)
else:
    enter if (load_smooth > 0.35) and (load < 0.08) and (rpm_frac > enter_thresh)
dfco_gain_target = if in_dfco { dfco_harmonic_scale } else { 1.0 }
dfco_gain_smooth += dfco_gain_smooth_alpha * (target - dfco_gain_smooth)
```

Key design choices:

- **Sticky.** Entry is a rising-edge test (all three conditions must hold
  when `in_dfco == false`), exit is a throttle-resume test (either the
  driver re-applies meaningful throttle *or* rpm drops out of the
  window). This matches real ECU DFCO behaviour and — more practically
  for us — avoids the "DFCO disengages mid-lift because `load_smooth`
  decayed under 0.35" bug that the original combinatorial formulation
  produced when tested.

- **Hysteresis.** `DFCO_LOAD_ENTER_THRESHOLD = 0.08` for entry,
  `DFCO_LOAD_RESUME_THRESHOLD = 0.15` for exit. A 0.07 hysteresis band
  is enough to ignore pedal wobble without being audibly delayed on
  a real throttle re-application.

- **Smoothed gain.** A naive `dfco_gain = if in_dfco { 0.20 } else { 1.0 }`
  click-bombs on every transition. A 40 ms one-pole smoother makes the
  transition fast-but-clickless — well below human fade-in/out
  detection thresholds but well above the 1 sample that would snap.

- **Separate internal constants from per-preset config.** The detector
  thresholds (`load_smooth` tau, enter/exit levels, gain smoother tau)
  are not per-engine tunable — they characterise the *detector*, not
  the engine. They live as module-level `const`s. The per-engine
  knobs are `dfco_rpm_threshold_norm` and `dfco_harmonic_scale`.

## The crackle voice

Exponential-decay noise burst gated by a Poisson trigger that is
itself gated by `in_dfco`:

```rust
if in_dfco && crackle_rng.next_u32() % crackle_divisor == 0 {
    crackle_env = 1.0;
}
let noise = crackle_rng.next_white();
let bp_out = crackle_bp.process(noise);
body += bp_out * crackle_env * cfg.crackle_level;
crackle_env *= crackle_decay_coef;
```

- **Poisson trigger.** `crackle_divisor = sample_rate / crackle_rate_hz`.
  Each sample draws a 32-bit word; triggers on `word % divisor == 0`.
  Not strictly Poisson (the events are constrained to divisor-spacing)
  but audibly indistinguishable from Poisson at 48 kHz / 12 Hz.
- **Bandpass centre 2500 Hz, Q 2.5.** Matches the lean-unburned-fuel
  deflagration spectrum reported in small-engine knock / pop literature
  (see ScienceDirect *Cylinder Pressure Resonant Frequency* references
  cited in phase 7a doc, §"Knock").
- **τ = 2 ms.** Longer than the per-firing pulse burst (1.5 ms) so
  individual pops are audibly distinct rather than blurring into a
  continuous noise tail.
- **Shared RNG.** The Poisson trigger and the BP input noise share one
  RNG (`crackle_rng`). The modulo test for the trigger consumes a word,
  then `next_white` consumes the next word — they are naturally
  decorrelated by the xorshift dynamics. Using two RNGs would have been
  wasteful for zero audible benefit.

## What is gated by DFCO

- **Pulse primitive harmonic stack** (integer + half-orders) — via
  `harmonic_sum *= ... * dfco_gain`. Combustion is gone, so the
  pulse-train energy drops to 20% of its on-throttle level.
- **Combustion pulse burst** — same reason, same multiplier. No
  combustion → no per-firing "pop".

What is *not* gated:

- **Intake pink noise.** The air column is still moving; intake flow
  may even increase under a closed throttle as the engine pumps
  vacuum.
- **Mechanical / valvetrain noise.** Still turning, still clattering.
- **Combustion roar voice.** Already gated by `load` in its own
  envelope follower, so it naturally fades to zero as `load → 0`.
- **Exhaust comb and formants.** Still passing whatever harmonic
  content remains through the resonator — the exhaust doesn't know
  it's in DFCO.

This selective gating is what lets the overrun sound *different* from
silence: intake whoosh and valvetrain clatter stay audible, crackle
pops over the top, and the combustion thump is gone.

## Preset anchors (i4_na)

| Parameter | Value | Rationale |
|---|---|---|
| `dfco_rpm_threshold_norm` | 0.45 | DFCO engages above ~3150 rpm for this preset — below that the driver is usually parking or gentle cruising, so the cue is suppressed. |
| `dfco_harmonic_scale`     | 0.20 | Residual 20% is audible pumping + some unburned-mix contribution without overwhelming the crackle layer. |
| `crackle_center_hz`       | 2500 | 2–3 kHz is where lean unburned-fuel deflagration peaks. |
| `crackle_q`               | 2.5  | Tonal "pock" rather than broad whoosh. |
| `crackle_tau_s`           | 0.002 | Individual pops stay distinct; at 2.5 kHz that's ~5 cycles before decay. |
| `crackle_rate_hz`         | 12.0 | Dense enough to feel burbly but sparse enough to track individual events. |
| `crackle_level`           | 0.35 | Same amplitude ballpark as `pulse_burst_mix`. |

## Tests

Three new tests pin Phase 7c behaviour:

- `dfco_suppresses_harmonic_stack_after_throttle_lift_at_high_rpm`:
  drive at 5000 rpm WOT for 1.25 s, lift to zero, wait 0.3 s for the
  gain smoother to settle, assert the harmonic-stack RMS drops by at
  least 3× and that `in_dfco` is true.
- `dfco_does_not_trigger_below_rpm_threshold`: same throttle sequence
  at 1500 rpm (below threshold), assert `in_dfco` never becomes true.
- `crackle_adds_upper_band_energy_during_dfco`: compare two DFCO runs
  at identical rpm and identical throttle sequence, one with
  `crackle_level = 0.5` and one with `crackle_level = 0.0`. The 2.5 kHz
  band-energy difference is the pure crackle contribution; assert it
  is at least 50% higher than the no-crackle baseline.

The third test was originally written as "DFCO vs on-throttle" and
failed because the Phase 7b pulse primitive at WOT already has
substantial 2.5 kHz energy — DFCO attenuates the pulse and the pulse
residue dominates whatever the crackle adds. Comparing DFCO-with-crackle
vs DFCO-without-crackle isolates the crackle contribution cleanly
because both runs have identical pulse attenuation.

## Known open items

- **No sticky crackle between lifts.** Each re-entry to DFCO starts
  with `crackle_env = 0`, so there is a short silence at the start of
  each overrun. Real backfires sometimes happen right at the lift
  transition before the first Poisson trigger; that "opening crack"
  is not modelled yet.
- **Catalyst warm-up model missing.** Real decel pops depend on the
  catalyst being hot. Cold-start DFCO is quieter. We do not have a
  temperature model, so this is out of scope.
- **Listening comparison still pending.** Phase 7a → 7c lands
  together in three PRs on the user's machine — the before/after
  A/B hasn't been done yet.

## References

- Dörfler et al. (2026), *Physics-Informed Neural Engine Sound Modeling
  with Differentiable Pulse-Train Synthesis* — source of the DFCO
  gate concept. <https://arxiv.org/abs/2603.09391>
- Phase 7a investigation doc: `engine-sound-realism-phase7a.md`
  (same directory) — includes the original Phase 7c scope bullet and
  the HPA overrun-tuning forum reference.
- Phase 7b investigation doc: `engine-sound-realism-phase7b.md`
  (same directory) — explains why the pulse primitive at WOT already
  has broadband 2.5 kHz content, which drove the rewrite of the
  crackle test.
