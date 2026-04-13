# Phase 7f — modern direct-injection character pass

Follow-up to `engine-sound-2l-heft.md` (Phase 7e). Phase 7e delivered
the 2 L-displacement "weight" the user had asked for; the subsequent
feedback was:

> 昔の 2L NA 直４って感じだな。

Translation: "it feels like an **old** 2 L NA I4". The heft is in
the right ballpark — the character is from the wrong decade. This
doc captures how the "old vs modern" delta maps to concrete DSP
changes and why the Phase 7f knobs target the perceived vintage
rather than the perceived displacement.

Phase 7f is a **character pass**, not a physics-model refactor.
Phase 7e's body resonator bank, exhaust cavity Q, waveshaper
asymmetry, and ground-noise bed are all retained unchanged —
Phase 7f adds modernity *on top of* the heft, it does not trade
heft away for articulation.

## 1. What "old 2 L NA I4" vs "modern 2 L NA I4" means acoustically

The perceptual delta the user described does not come from
displacement (same), cylinder count (same), or aspiration (same NA).
It comes from **the evolution of fuel injection, compression ratio,
and valvetrain timing** across roughly the 2000–2015 generation
change. The three factors that matter for cabin-level sound:

### 1.1 Fuel injection system

- **Old (port fuel injection, PFI)**: fuel is sprayed into the
  intake port upstream of the intake valve, where it mixes with
  incoming air before entering the cylinder. Injection happens
  under ~3–4 bar rail pressure from a low-pressure pump, using
  quiet low-force solenoid injectors that radiate essentially no
  mechanical click into the cabin. The combustion front propagates
  through a homogeneous premixed charge, which gives a relatively
  gentle pressure-rise rate.
- **Modern (gasoline direct injection, GDI / GDI + PFI hybrid)**:
  fuel is sprayed directly into the combustion chamber at
  200–350 bar rail pressure, using piezo or high-force solenoid
  injectors. These injectors produce a **clearly audible mechanical
  click at each firing**, radiated through the engine block and
  cylinder head into the cabin. The characteristic "カチカチ" cue
  you hear with the hood open on a modern Mazda / Toyota / VW 2 L
  is the injector body + valve seat resonance, peaking in the
  3–4 kHz region with a 0.3–0.8 ms time constant per click.

Every Mazda Skyactiv-G engineering paper discusses this explicitly;
Bosch HDEV-5 / HDEV-6 injector datasheets quote valve actuation
times in the 0.2–0.5 ms range; Continental's DI3 family is similar.

### 1.2 Compression ratio and combustion onset

- **Old 2 L PFI**: typically 9.5–10.5:1 compression (knock limit of
  87–91 RON pump gas without DI cooling).
- **Modern 2 L GDI**: 11–13:1 compression is routine (Mazda
  Skyactiv-G 2.0 is 13:1; Toyota Dynamic Force 2.0 is 13:1 on
  regular fuel; VW FSI 2.0 is 12:1). The extra 2–3 points of
  compression plus the stratified / spray-guided fuel distribution
  near the plug produce a **faster pressure-rise rate** at the
  onset of combustion, which translates acoustically to a
  **sharper leading-edge transient** per firing.

In Phase 7b pulse-primitive terms this maps directly to `α`: higher
α → shorter rise time of the pressure-release envelope. Phase 7d
had dropped `α_wot` from 7.0 to 5.5 to tame the "motorcycle crack";
Phase 7f picks 6.5 as a middle ground that is sharper than an old
PFI engine without re-introducing the bike cue.

### 1.3 Exhaust blowdown gradient

Modern engines tend to open the exhaust valve later in the power
stroke (VVT / dual-VVT profiles optimise expansion work) and close
it faster. The result is a **steeper blowdown pressure transient**
when the valve cracks open — the per-firing "pop" is shorter and
more clearly distinct from the sustained tail. Phase 7e's 1.5 ms
`pulse_burst_tau_s` smeared adjacent firings together at mid rpm,
which read as "soft" / "old". 0.8 ms is short enough that at
redline (4.3 ms firing interval on an I4) each burst is cleanly
isolated from its successor.

## 2. Phase 7f knobs and why they hit the character axis

| Field | Before (7e) | After (7f) | What changes perceptually |
|---|---|---|---|
| `pulse_alpha_wot` | 5.5 | 6.5 | WOT rise time ~0.78 → ~0.66 ms → sharper attack |
| `pulse_burst_tau_s` | 0.0015 | 0.0008 | each per-firing pop is distinct, less smearing |
| `injector_click_center_hz` (new) | — | 3500 | GDI solenoid body resonance |
| `injector_click_q` (new) | — | 4.5 | "pitched tap" not "broad clatter" |
| `injector_click_tau_s` (new) | — | 0.0005 | discrete per-firing event |
| `injector_click_mix` (new) | — | 0.14 | audible "カチカチ" without dominating |

### Why the injector click is its own voice rather than more asymmetric clipping

Even-order waveshaping (Phase 7e's `waveshaper_asymmetry = 0.25`)
adds 2 × f_fire / 4 × f_fire / 6 × f_fire harmonics, which at
5000 rpm on an I4 (f_fire = 166.7 Hz) land at 333 / 667 / 1000 Hz.
That is the "chest" region, not the "click" region. The injector
click is a **separate physical event** from combustion and radiates
through a **different structural path** (injector body → cylinder
head vs piston crown → block → mounts). Modelling it as its own
voice means:

- It has its own frequency centre (3.5 kHz) independent of rpm.
- Its time constant (0.5 ms) is independent of the combustion
  pulse (0.8 ms) and the crackle pulse (2 ms).
- DFCO gates it cleanly to zero (no fuel → no injector actuation),
  whereas gating distortion to zero would kill combustion
  perception too.

### Why scalar envelope, not per-cylinder

At the fastest firing rate we care about (7000 rpm redline → I4
firing period 4.3 ms) the click envelope `exp(-t/τ)` with τ = 0.5
ms has decayed to <1 % by 2.5 ms, well before the next firing wraps.
No per-cylinder array is required for correctness. The per-firing
cylinder bias (`cyl_bias[next_cyl]`) still gives each cylinder a
slightly different click amplitude — real injectors have flow-rate
tolerances that produce audible firing-to-firing click-level
variation, so this is physically motivated cheaply.

### Load scaling

Click level is scaled by `(0.15 + 0.85 × load)`. Justification:
rail pressure in a modern GDI system is commanded by the ECU and
tracks torque demand (approximately); at coast the rail drops to
its minimum but does not fully depressurise, so some click is still
produced. 15 % at coast is an audibility anchor; 100 % at WOT is
the full physical event.

### DFCO gating

Click is multiplied by `(1.0 - dfco_crossfade)` — a pure step
down to zero during overrun. Real DI engines cut fuel completely
in DFCO, which means the injectors do not actuate, which means no
click. The crossfade smoother (40 ms) prevents the transition
itself from producing a click.

## 3. Literature anchors

- Bosch Automotive Handbook, 10th ed., section "Gasoline
  direct-injection systems" — rail pressure range, solenoid vs
  piezo actuation times, NVH radiation paths.
- Mazda Skyactiv-G technical presentation (SAE 2011) — 13:1
  compression, effective timing strategy, injector placement; noted
  for the characteristic "tick at idle" cue reviewers always
  mention.
- Zhao F., Lai M.-C., Harrington D. L., *Automotive gasoline
  direct-injection engines*, SAE R-315, 2002 — canonical text on
  GDI combustion and its noise signature (Chapter 6 in particular).
- Schommers et al. (2014), *The new Mercedes-Benz 4-cyl gasoline
  engine M274*, MTZ 75, discusses injector click attenuation
  targets and the 3–4 kHz radiation band.
- Bosch HDEV-5 / HDEV-6 injector datasheets (public marketing
  versions) — valve actuation timing 0.2–0.5 ms, radiated click
  spectrum peaks 3–4 kHz.
- Sound On Sound, *Transients and Percussive Attack* — why
  < 1 ms leading-edge transients read as "sharp" / "modern" in
  percussion and rhythmic content, same principle applies to
  per-firing engine pulses.

(No new psychoacoustic study was needed for this phase; the
mapping from "PFI vs GDI" to DSP knobs is straightforward once
the physical distinction is in front of you.)

## 4. Test impact

- `i4_preset_has_expected_shape`: four new sanity asserts for the
  injector click fields (center in 2–6 kHz, Q in 1–15, τ < 3 ms,
  mix in 0–0.5).
- `silent_noises` / `silence_stochastic` test helpers: the
  injector click is a new band-passed white-noise source, so it is
  zeroed in both helpers to keep the "no-jitter reference"
  strictly periodic for the cycle-to-cycle variation and per-
  cylinder bias tests.
- `load_increases_pulse_energy_via_shape_alone`: the analytical
  `∫E² dφ` ratio with the new `(α_wot, β_wot) = (6.5, 1.2)` pair
  is `(1/2.4 − 2/8.9 + 1/15.4) / 0.0833 ≈ 3.09`, giving an RMS
  ratio of ≈ 1.76 — still comfortably above the 1.3× threshold.
- `pressure_release_pulse_starts_at_zero_and_decays_by_end_of_cycle`:
  peak phase at `(α, β) = (6.5, 1.2)` is `ln(1 + 6.5/1.2)/6.5 ≈
  0.286 rad ≈ 4.5 %` of the firing cycle — still well inside the
  first-40% window the test asserts.

No test-threshold relaxations were needed for Phase 7f.

## 5. Open items

- Audio A/B not yet run; the knob settings above are the first
  guess from physical intuition + the literature.
- If the click is too loud / dominant, drop `injector_click_mix`
  to 0.10 before touching other voices.
- If the click is too subtle, raise to 0.18 and consider lowering
  `injector_click_q` to 3.5 for a broader "clatter" character.
- The `pulse_alpha_wot` choice is a judgement call between "still
  sounds motorcycle-sharp" (7.0) and "too lazy" (5.5). 6.5 is the
  middle; tunable to 6.0 or 7.0 with one edit if the 2 L modern
  target moves.
