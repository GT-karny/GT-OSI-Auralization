# Phase 7e — 2 L heft pass

Follow-up to `engine-sound-displacement-perception.md` (Phase 7d).
Phase 7d removed the "motorcycle" cue by lowering the exhaust comb
fundamental, trimming the 1 kHz mid voices, steepening the harmonic
roll-off, and adding a single 55 Hz / Q=7 body resonator. User
feedback on the resulting preset was:

> だいぶマシになったけど、それでもまだ音が軽いな。
> 2L のエンジンくらいの重みにしてほしいなぁ。

Translation: "much better, but the sound is still light; I want it to
weigh about as much as a 2 L engine". Phase 7e targets the residual
"lightness" specifically.

## 1. Why Phase 7d still felt light

Phase 7d successfully moved SPL out of the 800–2000 Hz motorcycle
support band and put some back in the 25–63 Hz booming band via a
single resonator. But "weight / heft" in automotive sound is not the
same as "low-frequency peak present" — it is a continuous, dense,
broadband low-end *floor* that the higher-frequency content rides on
top of. Three structural reasons Phase 7d could not deliver that:

### 1.1 A single narrow bandpass sounds tonal, not "full"

Q = 7 at 55 Hz gives a ring time of Q/(πf) ≈ 40 ms and a bandwidth
of f/Q ≈ 7.9 Hz. In the frequency domain this is essentially a
tone. Real passenger-car cabins exhibit multiple overlapping
structural modes in the 40–200 Hz region — Dupré, Denjean, Aramaki
and Kronland-Martinet (*Analysis by synthesis of engine sounds for
the design of dynamic auditory feedback of electric vehicles*, Acta
Acustica 7, 2023) report "static resonances at 40 Hz, around 200 Hz
and 400 Hz, at 550 Hz and 750 Hz" and describe them as *speech-like
formants* whose interplay carries most of the perceived timbre.
Genuit (*Vehicle Interior Noise – Combination of Sound, Vibration
and Interior Acoustics*, Sound & Vibration 2009) gives similar
numbers. A bank of three moderately-damped (Q ≈ 3–4) peaks covers
the whole booming / mid-bass band and perceptually reads as
"cabin full of bass", while the Phase 7d single peak reads as "one
bass note".

### 1.2 Impulsive excitation dies between firings

In Phase 7d the body resonator is fed by the Phase 7b pulse envelope
`E(φ)`, which is a decaying spike at each firing. Between firings
the spike is zero, so the resonator's input is silent and its output
decays at rate `exp(-πf/Q · Δt)`. At idle 800 rpm with a 37 ms
inter-firing interval and a 40 ms ring time, the resonator decays to
roughly `e^(-1) ≈ 37 %` between firings — a 10 dB sag every cycle,
which is perceptually heard as "tapping" rather than "continuous
weight".

Heavy engines do not actually emit a continuous 45 Hz tone between
firings either — but real cabins do, because:

- Engine mount rubber has reactive mass + damping that stores energy
  and releases it slowly over tens of ms;
- Exhaust pipe column resonance has its own long decay (~100 ms);
- Road input continuously excites the same body modes;
- Block / crankcase vibration at the 1/2-order (crank speed) is
  continuous.

The simplest way to synthesise this "continuous ground" without
modelling each physical path separately is to feed a small pink-noise
bed through the same body resonator bank. Pink noise has strong
low-frequency content (~-3 dB/oct) that, after narrow bandpass
filtering, produces a steady-state ringing at each resonance. The
amplitude is set so the pink contribution is below the per-firing
impulse ring but is *never zero* — which is exactly what "heft"
requires.

### 1.3 Even-harmonic distortion was subtle

`waveshaper_asymmetry = 0.15` was justified in Phase 6c as "mildly
asymmetric clipper". It adds 2f / 4f / 6f content that is
psychoacoustically "warm" — the same mechanism tube amplifiers
exploit to sound "euphonic" and the same reason a bass guitar plugged
into a tube preamp sounds "fatter" than the same note through a
clean solid-state DI. Sound on Sound's psychoacoustic enhancers
primer notes that "even-order distortion products harmonise
consonantly with the fundamental and are perceived as adding body /
richness / warmth" (vs odd-order products which are dissonant and
read as "harshness"). 0.15 is a subtle amount of this effect; 0.25
pushes it into clearly audible "adds chest" territory without going
into overt "growl" (which starts above ~0.35 where the clipper
becomes strongly rectifying on one half).

## 2. Literature additions since Phase 7d

- Dupré, Denjean, Aramaki, Kronland-Martinet, *Analysis by synthesis
  of engine sounds for the design of dynamic auditory feedback of
  electric vehicles*, Acta Acustica 7 (2023).
  <https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus220112/aacus220112.html>
  — Multi-modal structural resonances treated as speech-like formants.
- Genuit K., *Vehicle Interior Noise – Combination of Sound,
  Vibration and Interior Acoustics*, S&V 2009.
  <http://www.sandv.com/downloads/0912genu.pdf>
  — 40 / 200 / 400 / 550 / 750 Hz modal structure of a typical
  passenger-car cabin.
- MDPI Biomimetics 2024, *Vehicle Aerodynamic Noise: A Systematic
  Review of Mechanisms, Simulation Methods, and Bio-Inspired
  Mitigation Strategies*, <https://www.mdpi.com/2313-7673/11/2/99>
  — "Complex underbody geometry amplifies separation, causing strong
  100–300 Hz pressure pulsations near floor panels" — motivates the
  140 Hz body-bank mode.
- Sound On Sound, *Psychoacoustic Enhancers*,
  <https://www.soundonsound.com/techniques/psychoacoustic-enhancers>
  — Even-order distortion is consonant / "adds body"; odd-order is
  dissonant / "adds harshness". Justifies bumping
  `waveshaper_asymmetry` instead of raising gain.
- Braasch & Fels, *Rumbling, humming, booming — Perception of vehicle
  interior noise at low engine speeds*, Applied Acoustics 2022 —
  re-read to confirm: **booming is explicitly defined as a
  low-frequency tone PLUS modulated higher-frequency components**,
  which means the resonator bank needs to overlap with the pulse
  train for the interaction to generate the sensation. A narrow
  resonator covering only a tiny band of the pulse train fails this
  criterion; broader / multi-modal coverage succeeds.

## 3. Changes in the i4_na preset

| Field | Before (Phase 7d) | After (Phase 7e) | Reason |
|---|---|---|---|
| `body_resonance_freq_hz` | 55.0 | removed | replaced by bank |
| `body_resonance_q`       | 7.0  | removed | replaced by bank |
| `body_resonance_mix`     | 0.55 | removed | replaced by bank |
| `body_resonances` (new)  | —    | `[(45, 3.5, 0.40), (80, 3.5, 0.30), (140, 3.0, 0.22)]` | 3-mode structural bank |
| `body_pink_excite_mix` (new) | — | 0.06 | sustained low-frequency ground bed |
| `exhaust_feedback` | 0.50 | 0.62 | deeper muffler cavity Q (~2.6 vs 2.0) |
| `waveshaper_asymmetry` | 0.15 | 0.25 | more even-harmonic chest |

All other Phase 7d values retained.

## 4. Pre-tanh amplitude budget check

The three body bandpasses at 0 dB peak gain each contribute at most
their `mix` times the input amplitude near resonance. Pulse-train
Fourier components at integer multiples of f_fire land on specific
modes at specific rpm; pink bed contribution is RMS-bounded by
`body_pink_excite_mix × effective_level ≈ 0.06`. Rough peak-budget
estimate:

- Harmonic stack peak: ~0.46 × 2.0 (pulse_norm × E_peak) × 1.0 ≈ 0.92
- Body bank peak: ~(0.40 + 0.30 + 0.22) × 0.8 (typical resonance
  response to impulse + pink) ≈ 0.74
- Exhaust comb (with new 0.62 feedback): ~0.5 × 1/(1-0.62) ≈ 1.3 at
  peak, mixed at 0.65 wet → ~0.85
- Combustion / intake / mech noise voices: ≈ 0.50 combined
- Pulse burst: ~0.22
- Total internal peak estimate: ~2.5–3.2

This is comfortably inside the strongly-saturating region of `tanh`
so the output will stay bounded to `output_gain = 0.55`, but it is
also where the asymmetric clipper produces most of its even-harmonic
content — which is exactly where we want to operate the clipper for
the "chest" effect.

If RMS floor tests fail after the retune, the knob to pull is
`output_gain` upward slightly (the overall signal is more compressed
now, so effective loudness can drop).

## 5. Open items

- **Audio A/B not yet run.** All Phase 7e changes are predictions
  from the literature model; user confirmation whether the result
  now lands at "2 L heft" is the next feedback loop.
- **Mix balance between body bank modes.** The 0.40 / 0.30 / 0.22
  split is a reasonable first guess; individual modes may need to
  be rebalanced after listening.
- **Pink bed may become audible as hiss** if `body_pink_excite_mix`
  is pushed above ~0.15. The bandpass bank should attenuate it
  heavily outside the 40–200 Hz region but leakage through the
  exhaust chain is possible — monitor.
- **Other presets.** A V8 preset would need a different body bank
  (V8 cabin modes are not identical to I4) and a different harmonic
  roll-off. Out of scope for this pass; deferred until the user
  asks for a second preset.
