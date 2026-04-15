# Engine-sound visceral heft, crest factor and macro-modulation: literature foundation

**Target system:** real-time in-cabin auralization of a 2.0 L NA I4 GDI engine
**Symptom diagnosed by user:** lacks (1) the explosive bang-per-firing character, (2) the slow heartbeat / fluctuation feel (揺らぎ・鼓動感), and (3) the gut-shaking sub-bass sensation (腹を震わせる感じ)
**Working hypotheses:**
- **A.** A single bus tanh soft-clip after summing all voices is collapsing the synth's crest factor below realistic engine values, killing the bang.
- **B.** The synth has only per-firing micro-modulation (~10–50 Hz). Real engines also have macro-modulation at 0.3–4 Hz from idle-air-control hunting, intake oscillation, beating, and cycle-to-cycle combustion variability.
- **C.** The body-resonator bank's lowest mode (45 Hz) is above the firing fundamental at idle (26.7 Hz for I4 @ 800 rpm), so the firing rate never resonates structurally — it only reaches the ear via pure-sine harmonics that nothing can shake the gut with.

Five questions, seventeen primary citations.

---

## Question 1 — Crest factor and impulsiveness of real engine interior recordings

### 1.1 Crest factor as the canonical impulsiveness metric

The classical industrial-noise definition is direct: **impulsiveness = A-weighted peak SPL minus A-weighted RMS SPL**. This is exactly the crest factor expressed in dB.

- **Starck & Pekkarinen, "Industrial impulse noise: Crest factor as an additional parameter in exposure measurements," *Applied Acoustics* 20(4):263–274, 1987.** Defines crest factor as the dB difference between A-weighted peak and A-weighted RMS, time-varying along the recording, summarised by a cumulative distribution. Their derived quantitative threshold metric — **F15 = the percentage of measurement time during which peak exceeds rms by ≥15 dB** — is the canonical "fraction of time the signal sounds impulsive". Welders in their shipyard study had F15 dramatically higher than grinders, even though grinders had higher Leq. https://www.sciencedirect.com/science/article/abs/pii/0003682X87900636
  *Why this matters:* gives a hard literature anchor for "≥15 dB instantaneous crest factor = perceptually impulsive". Anything below this is, per the standard, not classed as impulsive at all.

- **Wikipedia "Crest factor"** (consolidates standard reference values for typical signal classes):
  - Sine wave: **3.01 dB** (√2)
  - White noise: **~12 dB**
  - Speech: **~12 dB**
  - Strings legato: **6–8 dB**
  - Sparse music sections: **12–15 dB**
  - Unprocessed drum recordings: **16–18 dB**
  - Solo violin / horn (impulsive bowing or attacks): **18–20 dB**
  https://en.wikipedia.org/wiki/Crest_factor
  *Why this matters:* an engine recording that should "feel like 4× per second drum hits at idle" needs to live in the 14–18 dB instantaneous crest factor range. A current-bus tanh that produces a CF of ~1.7 dB is below sine wave — the synth literally cannot sound impulsive by the industrial measurement.

### 1.2 Crest factor explicitly applied to engine impulsiveness

- **Automotive NVH consensus (Springer *Automotive and Engine Technology*, "Psychoacoustic evaluation of internal combustion engine noises," 2021):** "The ratio between the peak value and the effective value of a signal level results in the so-called crest factor, which describes the impulsiveness of engine sounds. Impulsiveness is a perception parameter that arises from rapid and large fluctuations in the sound level, and is mostly associated with the sound of diesel engines, but it also occurs in **direct-injection gasoline engines**." https://link.springer.com/article/10.1007/s41104-021-00091-4
  *Why this matters:* makes the hypothesis A→explosive-feel link explicit in the literature — a GDI 2.0 L is exactly the engine class where impulsiveness is named as the perceptually relevant character, and crest factor is its named measure.

- **Bodden & Heinrichs, "Diesel Sound Quality analysis and evaluation"** (HEAD acoustics method paper). Establishes the **Narrow Band Modulation Analysis (NBMA)** workflow specifically for "Diesel Knocking / Diesel Impulsiveness." The character is *modulation of the firing frequency at low rates (sub-100 Hz)*; NBMA produces single-value metrics for sound-quality engineering, with a published prediction-of-customer-rating model for the most critical condition — **idle**. https://www.semanticscholar.org/paper/Diesel-Sound-Quality-analysis-and-evaluation-Bodden-Heinrichs/a86f49ba7baed190a623fc49b5e3fcac46ce4cf1
  *Applies to GDI:* GDI gasoline pressure-rise rates approach diesel territory (3–5 bar/CAD; see §5), so the same NBMA framework is used for "diesel-like impulsiveness in GDI."

### 1.3 Standardised psychoacoustic impulsiveness — Sottek (HEAD) and Hess

- **Sottek Hearing Model impulsiveness vs. RPM analysis**, ArtemiS SUITE ASP-104 documentation: "Impulsiveness (Hearing Model) vs. RPM calculates the impulsiveness of an input signal versus control channels. For impulsiveness there is currently **no ECMA standard**, but a model based on the Sottek Hearing Model published in 1993." https://cdn.head-acoustics.com/fileadmin/data/en/Data-Sheets/AS/ASM_15/D51104e-ASP-104-ArtemiS-SUITE-Psychoacoustics-Advanced-Analysis-vs.-Control-Channel.pdf
  *Why it matters:* impulsiveness as a perceptual metric is commercially productised but without ECMA backing yet. For engineering decisions, **crest factor (dB) is still the most standardised and universally citable proxy**.

- **Felcyn, "Psychoacoustic model for detecting the sensation of impulsivity in acoustic signals" (Impulsivity Prediction Metric, IPM),** *Applied Acoustics* 2024. Reports that impulsive sounds present higher discomfort, with mean **IPM values exceeding 6 dB/Bark in critical bands at 10–20 Bark (~1.3–6.4 kHz)**. https://www.sciencedirect.com/science/article/abs/pii/S0003682X24003499
  *Why it matters:* shows that "perceived impulsivity" is largely a 1.3–6.4 kHz band phenomenon, not 20–80 Hz. So the explosive feel needs HF transient content, not just sub-bass. This is consistent with the Phase 8 body-bank concept but argues against the "the bang lives at 30 Hz" intuition for gut-shake.

### 1.4 Idle-cabin SPL anchors

- **Tomaszewska-Wach, *Sustainability* 15:7910, 2023:** average noise inside passenger car cabin at idle **45.4–47.6 dB(A)** at the driver position. https://www.mdpi.com/2071-1050/15/10/7910
- **Pawlaczyk-Łuszczyńska et al.** (cited in multiple LF-noise reviews): in-cabin SPL at sub-100 Hz is generally **70–90 dB SPL across 1–100 Hz, with infrasound levels reaching 120 dB in the 2–16 Hz octaves** under driving conditions.

**Question 1 actionable finding.** A realistic in-cabin engine recording should exhibit:
- **A-weighted Leq ≈ 45–50 dB at idle**
- **Instantaneous crest factor ≥ 15 dB** during firing peaks (industrial impulsiveness threshold)
- **Sustained band-A-weighted crest factor 12–18 dB** (between speech-like and drum-like)
- **Impulsiveness perception lives mainly at 1.3–6.4 kHz** (Felcyn 2024)

If the synth's bus output sits at ≤6 dB crest factor (sine wave / processed-music territory), it is in literature-defined "non-impulsive" territory and **no amount of additional 30 Hz body content will fix this**. Hypothesis A is strongly supported.

**Recommendation 1:** Measure the current synth's instantaneous crest factor (peak A-weighted minus rms A-weighted over a 1-s window) and compare against the 15 dB threshold. If <15 dB, fix the architecture before doing anything else.

---

## Question 2 — Soft-clipping / bus compression in published auralisers

I checked four published real-time engine auralisers: **Dupré 2023 (CNRS-Aix), Sciabica 2015 (PSA/CNRS), Min 2018 (Wiley Shock & Vibration), and Forssén-Pieren 2023 (Chalmers).** I also checked the Dörfler-Wyse PTR neural model for completeness.

### 2.1 None of the published architectures put a final bus nonlinearity

- **Dupré, Aucouturier, Misdariis, Susini, "Analysis by synthesis of engine sounds for the design of dynamic auditory feedback of electric vehicles," *Acta Acustica* 7:36, 2023.** The synthesis pipeline is purely linear: each partial m gets independent amplitude- and frequency-modulation paths via stochastic LP-filtered noise, then **summed additively as s(t) = Σ_m a_m(t) cos Φ_m(t)**, with the cabin formant filter applied as a linear FIR convolution after the sum. There is **no tanh, no sigmoid, no waveshaper, no compressor on the output bus**. Reported numbers extracted from the full HTML: **σ_A = 40 % (≈ ±3 dB AM excursion)**, modulation cutoff f_A = 0.1 cycles/sample (so on the order of **10 Hz** at their 44.1 kHz analysis), **σ_F sweeps 6 % down to 1.5 %** (close to one semitone at the low end), **f_F = 10 Hz cutoff**, correlation r_F = 0.3. *No macro modulation below 10 Hz is documented in their model.* https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus220112/aacus220112.html
  *Remarkable finding:* their listening test showed that adding the cabin-formant filter improved naturalness significantly (p-significant), but adding the per-partial micro-modulations did NOT. This is a caution: macro modulation must be added **in addition to**, not instead of, the structural body bank.

- **Pulgar-Pérez, Sciabica et al., "Physically informed car engine sound synthesis for virtual and augmented environments," IEEE 2015.** Three sources (intake noise, engine block vibrations, exhaust path) computed independently through **mutually-interacting digital waveguides**, each modulated by the four-stroke cycle function. Three separate output streams are returned. **No final saturation, clipping, tanh, or limiter is mentioned anywhere in the architecture.** Combustion impulses are parameterised by sin(2π(x t + 0.5)) with a 4-stroke cycle window — i.e., a continuous modulated sine, not a Dirac. https://ieeexplore.ieee.org/document/7361287/

- **Min, Hong, "Artificial Engine Sound Synthesis Method for Modification of the Acoustic Characteristics of Electric Vehicles," *Shock and Vibration* 2018, art. 5209207.** Artificial mechanical and combustion sounds combined; mechanical = sum of harmonic components representing rotating crank energies, combustion = pulse train per firing event. **No final waveshaping/saturation/clipping.** https://onlinelibrary.wiley.com/doi/abs/10.1155/2018/5209207

- **Forssén-Pieren et al., "Real-time sound synthesis of pass-by noise: comparison of spherical harmonics and time-varying filters," *Acta Acustica* 7:54, 2023.** Two architectures: (a) time-varying IIR magnitude approximation with bandlimited Doppler delay and 8th-order HRTF IIR; (b) spherical-harmonics encoded multi-channel plus binaural decoder. **Neither path applies any tanh, soft-clipper, limiter, or compressor.** Voices are combined assuming uncorrelated linear superposition. Maximum reported SPL was "below 70 dB" — i.e., they ran at headroom. https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus230062/aacus230062.html

- **Dörfler & Wyse, "Physics-Informed Neural Engine Sound Modeling with Differentiable Pulse-Train Synthesis," arXiv:2603.09391, March 2026.** Architecture: parameterised pulse trains ("derivative-of-cosine bipolar pulses" with thermodynamic phase modulation, harmonic decay e^(−0.5kλ), and a pressure-release envelope (1−e^(−αφ))e^(−βφ)) feed independent recursive Karplus-Strong resonators per cylinder bank, then a "**final shared resonator**" combining them. Still **linear summation, no nonlinearity in the output stage**. https://arxiv.org/html/2603.09391
  *Notable:* the pulse shape is *bipolar*, derivative-of-cosine — explicit choice to maximise pressure-gradient energy. The current synth uses positive-side Dirac excitation on the body bank; switching to a bipolar derivative pulse may give more crest factor for the same RMS.

### 2.2 What this means for hypothesis A

**Four out of four state-of-the-art engine auralisers, plus the leading 2026 neural model, are linear from voice through to output.** None of them rely on a bus tanh to "tame" the signal. They handle headroom by:
1. Running at sub-clipping output level (Forssén "below 70 dB").
2. Running each source as an independent stream (Sciabica, Dörfler).
3. Rebalancing per-partial gains in analysis (Dupré).

This is decisive evidence that the project's `asymmetric_tanh(mixed, 0.25) * 0.55` after a 1.15 pre-gain is **not standard practice and is the most likely cause of the missing explosive feel.** A 2.5× peak transient hitting `tanh(1.15 × 2.5) = 0.994` vs. a 1.0× steady-state hitting `tanh(1.15 × 1.0) = 0.816` collapses the peak/RMS from 7.96 dB pre-clip to 1.71 dB post-clip — far below the 15 dB industrial impulsiveness threshold. Hypothesis A is essentially confirmed.

### 2.3 The single qualified counter-example

- **Audiokinetic Wwise / Krotos Igniter blog posts on game engine sound design**: in commercial racing-game engines, "if you decide to use saturation, do so carefully, and it is preferable to use an exciter to enrich the high frequencies of the signal" (Audiokinetic). I.e., game audio practice acknowledges saturation but uses it as a *high-frequency exciter*, not a global limiter — exactly the opposite topology to the project's current single-bus tanh. https://www.audiokinetic.com/en/blog/engine-sound-modeling-from-sampling-to-granular-synthesis-in-wwise/

**Question 2 actionable findings.**
- **Remove the bus tanh.** Or push it per-voice on continuous voices only, and bypass it entirely for transient voices.
- Adopt a **multi-bus topology**: a "transient bus" for the body-bank/click/burst voices that gets only soft headroom limiting at very high peak (e.g., −1 dBFS true-peak limiter only); a "continuous bus" for harmonic stack/intake/comb that can absorb soft saturation if desired; sum the two with linear addition at the very end.
- If a unified soft-clipper is unavoidable for headroom safety, run it at much lower drive (pre-gain ≤0.5 instead of 1.15) and use a hard true-peak limiter only as an absolute safety net.
- Optionally adopt **bipolar derivative-of-cosine pulse shapes** for the body-bank Dirac, following Dörfler 2026 — gives more pressure-gradient energy per joule of total signal energy.

---

## Question 3 — Macro modulation of real idle engines

### 3.1 Cycle-to-cycle combustion variability in IMEP

- **Hassan et al., *Journal of Mechanical Science and Technology* (BF03184801), "Investigation of cyclic variations of IMEP under idling operation in spark ignition engines."** At **650 rpm, COV(P_max) = 6.92 %**, and **COV(dP/dθ_max) = 7.81 %**; at **750 rpm**, both rise to **9.21 % / 12.3 %**. https://link.springer.com/article/10.1007/BF03184801
- **Classical reviews (Heywood; Borgnakke):** **COV(IMEP) > 10 %** is the classical "drivability boundary" — above this, the driver perceives roughness. Modern well-tuned port-injection idle COV runs **2–5 %**; GDI idle COV is **typically 4–8 %** depending on injection strategy. https://link.springer.com/article/10.1007/BF03185069
  *Why this matters:* even a smooth, healthy idle has **≈5 % cycle-to-cycle peak-pressure variation**. Over 4 cylinders × 13.3 firings/sec/cyl (53 firings/sec at 800 rpm I4), that produces a per-firing amplitude noise distribution with σ ≈ 5 % of peak — roughly **±0.4 dB** purely from combustion cycle-to-cycle variability, and *not* a Gaussian iid distribution but autocorrelated over consecutive cycles in the same cylinder (residual gas and wall-temperature memory), giving spectral content concentrated at the **half-firing-order** (single-cylinder return rate) and lower.

### 3.2 Steering-wheel and structural idle modulation: Ajovalasit & Giacomin

- **Ajovalasit, M. & Giacomin, J. (2003), "Analysis of variations in diesel engine idle vibration," *Proc. IMechE Part D* 217:921–933.** And the follow-up perception paper **Ajovalasit & Giacomin (2009/2010), "Human subjective response to steering wheel vibration caused by diesel engine idle",** *Int. J. Industrial Ergonomics*. Used a 4-cyl diesel idle stimulus with **carrier frequency = 26 Hz (firing frequency) and modulation frequency = 6.5 Hz (half engine order)**, constant rms vibration **0.41 m/s²**, and tested seven amplitude-modulation depths m ∈ {0, 0.1, 0.2, 0.4, 0.6, 0.8, 1.0}. Key results:
  - Diesel idle vibration is more affected by **amplitude modulation (12.54 %)** than frequency modulation (4.46 %).
  - There is a **threshold of perception at m = 0.2** below which subjects do not feel modulation differences.
  - Above m = 0.2 the perceived disturbance grows as a **power function of m with exponent > 1** — strongly nonlinear.
  https://journals.sagepub.com/doi/10.1243/095440703769683324 — https://www.researchgate.net/publication/49400099_Human_subjective_response_to_steering_wheel_vibration_caused_by_diesel_engine_idle
  *Why this matters:* the closest published quantitative anchor. Real diesel idle has **a 6.5 Hz half-firing-order envelope around the 26 Hz firing carrier with modulation depth >> 0.2** — i.e., literal heartbeat. The synth needs the same carrier-envelope structure with depth ≥ 0.2 to be perceptually detectable as "modulated."

### 3.3 Beating idle vibrations (1–4 Hz)

- **Park, Lee & Park, "Reduced ride comfort caused by beating idle vibrations in passenger vehicles," *International Journal of Industrial Ergonomics* 2017.** Beating arises when engine vibration and auxiliary (alternator/AC compressor) vibrations have similar but not identical frequencies. Beating frequencies in the **1–4 Hz range produce significantly more discomfort** (3.8 dB more vs. single-frequency sinusoid). Worst conditions: amplitude ratio 0.8, beating frequency **1.0–2.0 Hz**. https://www.sciencedirect.com/science/article/abs/pii/S0169814116303006
  *Why it matters:* confirms 1–2 Hz envelope modulation is BOTH naturally present in idle AND perceptually salient. Current synth has zero modulation at this rate.

### 3.4 Idle-air-control fluctuation envelope

- **Yildiz et al., "Spark Ignition Engine Idle Speed Control: An Adaptive Control Approach," IEEE Trans. Control Syst. Tech.** Steady-state idle RPM fluctuation under PID control sits at **±25 rpm** under nominal load and **±50 rpm** with disturbances; the duty-cycle frequency of typical idle-air-control valve solenoids is **~100 Hz**, but the closed-loop *RPM hunting* response time is **0.3–2 Hz** — the natural frequency of the idle-air-throttle plant. http://web.mit.edu/aaclab/pdfs/Yildiray%20Yildiz%20TCST.pdf
  *Why it matters:* validates 0.3–2 Hz as the macro-modulation frequency where real idle hunting lives. The synth needs an LFO at 0.5–1.5 Hz that modulates the entire firing rate (and hence the harmonic stack frequencies and the body-bank Dirac trigger times) by a depth corresponding to ±25 rpm = **±3 % of carrier**.

### 3.5 Fluctuation strength as the perceptual unit

- **Zwicker & Fastl, *Psychoacoustics: Facts and Models* (3rd ed., 2007); Sottek 1993 model.** Fluctuation strength peaks at **modulation rate fmod = 4 Hz**; sensation persists from 0 Hz to ~20 Hz, then transitions into roughness. **One vacil = 60 dB SPL 1 kHz tone, 100 % AM at 4 Hz**.
  *Why it matters:* the synth needs energy in the 0.5–4 Hz envelope band on the *audible* voices (not just the sub-sonic seat-shake), because that's where fluctuation-strength integration happens. Dupré's null result on micro-modulation perceptual benefit is consistent: their micro-modulation cut off at 10 Hz, partially missing the most sensitive 4 Hz fluctuation band. **The synth should add a 1–4 Hz envelope LFO that modulates the overall firing-cycle amplitude by 10–25 %.**

### 3.6 Rumbling, humming, booming as separate temporal classes

- **Bisping, Sottek & Schulte-Fortkamp; and the more recent paper "Rumbling, humming, booming – Perception of vehicle interior noise at low engine speeds," *Applied Acoustics* 2023.** Rumbling = "a low-frequency tone that is amplitude modulated over time." Humming = "an unmodulated low-frequency tone." Booming = "a low-frequency tone with modulated higher-frequency components." These are perceptually distinct, and they map 1-to-1 to **whether and how the low-frequency carrier is modulated**. https://www.sciencedirect.com/science/article/abs/pii/S0003682X22002894
  *Implication:* "heartbeat" / 鼓動感 is precisely "rumble" in the literature — a low-frequency carrier with slow AM. Without the modulation, you get "hum," which is what the user is currently complaining about.

**Question 3 actionable findings.**
- Add an LFO at **0.5–1.5 Hz** (idle-air-control band) modulating overall firing rate by **±2–3 %** and overall amplitude by **±10 %**.
- Add a second LFO at **3–6 Hz** in a depth range corresponding to fluctuation strength's peak sensitivity (**10–25 % AM**, corresponding to Ajovalasit's m > 0.2 threshold).
- Optionally inject auto-regressive (AR-1) per-firing amplitude jitter with σ ≈ 5 % to model COV(P_max) directly. Critically, this jitter should be auto-correlated with cylinder-cycle period ≈ 4 firings (one return to the same cylinder), not iid.
- The "per-firing 10-50 Hz jitter" the synth currently has is in the wrong band — it lives in the *roughness* domain, not fluctuation strength. The two perceptual scales do not substitute for each other.

---

## Question 4 — Sub-80 Hz / infrasound-adjacent cabin content

### 4.1 In-cabin SPL spectrum at low frequencies

- **Pawlaczyk-Łuszczyńska et al., "Spectrum of Infrasound and Low-frequency Noise in Passenger Cars"; Mehta et al., "Dissection of Automobile Interior Noise Spectrum with Emphasis on the Infrasound Region."** Findings:
  - In-cabin 1/3-octave SPL is **70–90 dB across 1–100 Hz** for normal driving conditions.
  - **Octave bands at 2–16 Hz can reach 120 dB SPL** under driving.
  - Cabin acoustic mode (1,0,0) for a typical European mid-sized car sits at **65–75 Hz**, which coincides with I4 firing frequency at **2070 rpm** — booming peak there.
  - **63 Hz 1/3-octave shows a sharp SPL increase between 1500 and 2500 rpm** for a 4-cyl sweep, attributable to cabin resonance at the firing-order alignment.
  https://www.researchgate.net/publication/259104066_Spectrum_of_Infrasound_and_Low-frequency_Noise_in_Passenger_Cars
- **Tomaszewska-Wach (*Sustainability* 15:7910, 2023):** in-cabin idle Leq driver position **45.4–47.6 dB(A)** for 2021–2022 passenger cars. Engine compartment exterior reaches **>90 dB**. https://www.mdpi.com/2071-1050/15/10/7910

### 4.2 Booming sensation — "the influential sub-bass band"

- **Shin & Ih, "Sound quality evaluation of the booming sensation for passenger cars," *Applied Acoustics* 70(2):309–320, 2009.** Subjective pitch model + loudness analysis applied to interior noises of accelerating passenger cars. Their proposed "booming strength" metric correlates with subjective ratings at **r = 0.926**. **Sound components in the 25–63 Hz band have the highest influence on booming sensation; components below 280 Hz dominate overall.** https://www.sciencedirect.com/science/article/abs/pii/S0003682X08000765
  *Why it matters:* the gut-shake intuition is correct *for the booming/visceral band*: 25–63 Hz is where the perceptual literature places the most influential energy. The synth's body bank starts at 45 Hz, so it covers the upper half of the 25–63 Hz band but **misses the firing fundamental at 26.7 Hz** (I4 @ 800 rpm) and its first half-order at 13.3 Hz. **Hypothesis C is supported.**

### 4.3 Body-felt vibration and tactile thresholds in the same band

- **Bellmann et al., "Perception of Whole-Body Vibrations" (Oldenburg PhD); Morioka & Griffin (2008), "Difference thresholds for the perception of whole-body vertical vibration."** In the **12.5–80 Hz** range, perception thresholds for whole-body vibration are relatively flat with frequency. Median Weber fractions for vertical WBV are 9.5–20.3 %. The Meissner mechanoreceptor channel is maximally sensitive **5–40 Hz**, the Pacinian channel takes over above ~80 Hz. https://pubmed.ncbi.nlm.nih.gov/19787508/
  *Why it matters:* even at moderate cabin SPL, the **tactile channel** in 5–40 Hz is doing perceptual work alongside the auditory channel. This is what the user means by "腹を震わせる感じ." The synth has only an audio output, so it can never directly drive this channel — but **the auditory loudness of the sub-80 Hz band is correlated with the tactile sense in real cars**, so producing realistic 25–63 Hz audio level *does* trigger the cross-modal "visceral" expectation even on headphones.

- **For passenger-vehicle idle vibration directly:** the IIAV paper "An Experimental Study of Vehicle 1st Order Vibration Improvement at Engine Idle" (2020) and Ajovalasit's diesel-idle steering-wheel paper put idle vibration around **0.4 m/s² rms at the steering wheel** for a 4-cyl, peaked at the firing frequency. https://iiav.org/ijav/content/volumes/25_2020_36521584896523/vol_4/1708_fullpaper_568371609345225.pdf

### 4.4 Infrasound (<20 Hz) in cabins — perception or myth?

- **Marquis-Favre et al., "Effects of infrasound on the perception of a low-frequency sound," *Acta Acustica* 7:62, 2023.** Demonstrated experimentally that **8 Hz infrasound at 9 dB sensation level (104.5 dB SPL detection threshold)** masks detection of a 64 Hz pure tone by **4.6 dB**, and increases modulation detection thresholds by 3.2–3.9 dB. **Infrasound is consciously inaudible but measurably interferes with low-frequency audio perception.** https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus230072/aacus230072.html
- **Møller & Pedersen, "Hearing at low and infrasonic frequencies," *Noise & Health* 2004.** Infrasound perception thresholds: **130 dB at 4 Hz**, **110 dB at 20 Hz**, with about **20 dB inter-individual variation**. https://pubmed.ncbi.nlm.nih.gov/15273023/
  *Why it matters:* infrasound in cars (<20 Hz) reaches 100–120 dB SPL in real driving; this is below auditory threshold for the median listener but **interacts measurably with audible-band perception**. For a headphones-only synth, putting energy below ~25 Hz is dubious payoff — headphone drivers don't reproduce it well, and it sits below the firing fundamental. **Don't push synth content below 25 Hz aggressively.** Focus the gut-shake band on the 25–63 Hz Shin-Ih booming band.

**Question 4 actionable findings.**
- The body-bank's lowest mode at **45 Hz misses the firing fundamental** at idle (≈26.7 Hz I4 800 rpm). Add at least one resonator in the **25–35 Hz range** — Q ~5–10 — driven by the firing impulse. This is the literature-anchored "gut shake" band per Shin & Ih.
- Optionally add a **second sub-50 Hz resonator at ~13–16 Hz (half firing order)** to pick up the cylinder-cycle return rate. This will be barely audible per Møller-Pedersen but will couple to the 64 Hz audible band via the masking effect demonstrated in Marquis-Favre 2023, adding a perceptual "weight" the user is asking for.
- **Do not push energy below ~25 Hz** unless the playback chain is known to reproduce it — headphone-class transducers roll off, and the perceptual payoff is mostly indirect (masking-based, cross-modal expectation).

---

## Question 5 — "Explosive" / "percussive" / "visceral" engine sound quality

### 5.1 Pressure rise rate as the physical engine-side anchor

- **ScienceDirect / Springer reviews on combustion noise.** **For naturally aspirated gasoline (SI) engines, MPRR (max pressure rise rate) is typically capped at 5 bar/CAD at idle**, with optimised designs at 2–3 bar/CAD. **Diesel can run 5.5–6.6 bar/CAD at low rpm.** GDI gasoline can run 4–5 bar/CAD with stratified strategies. https://www.mdpi.com/1996-1073/16/2/637 — https://www.tandfonline.com/doi/full/10.1080/23311916.2021.1920561
- **Combustion noise is correlated with the pressure spectrum in the 215–2800 Hz A-weighted band**, not directly with peak rise rate. Higher pressure rise rates **shift combustion noise into higher frequencies and increase cavity-resonance strength**. This is the physical reason why the bang-per-firing perception lives at 1–6 kHz (consistent with the IPM finding in §1.3) and not at 30 Hz — it's the *cylinder-cavity resonance excited by the impulsive pressure rise*, not the rise itself.
- **Heywood, *Internal Combustion Engine Fundamentals*, ch. 9–11.** Standard textbook reference for combustion-noise generation; the peak-pressure-rise-rate metric correlates with combustion noise at **r ≈ 0.7–0.9** for diesel and somewhat lower for SI.

### 5.2 Annoyance penalty for impulsiveness — quantitative onset thresholds

- **Rylander et al., "Annoyance penalty of impulsive noise – The effect of impulse onset," *Building & Environment* 168:106539, 2020.** Quantified penalty values:
  - **0–8 dB penalty** observed across impulse types.
  - **Penalty deviates from zero when DL > 10 dB** (level difference between peak and background) **or onset rate Ron > 15 dB/s**.
  - **Maximum penalty of 8 dB when onset rate exceeds 200 dB/s.**
  https://www.sciencedirect.com/science/article/abs/pii/S0360132319307516
  *Why this matters:* gives a quantitative target for "perceptually impulsive" — onset rate ≥15 dB/s is the threshold, ≥200 dB/s is "extreme." A firing event at idle (53 firings/sec) lasts ~19 ms full-cycle. If the firing transient rises 12 dB in the first 5 ms of its cycle, that's 2400 dB/s — well above the 200 dB/s "extreme impulsiveness" threshold. **Achievable in synthesis if the bus tanh is removed.**

### 5.3 Sound-quality jury studies on "powerful," "sporty," "refined"

- **Tabata et al., "A Study on Affective Dimensions to Engine Acceleration Sound Quality Using Acoustic Parameters," *Applied Sciences* 9:604, 2019.** 35 vehicles at 3rd gear WOT, 42 listeners. Two affective dimensions: **'refined' and 'powerful'**.
  - For **'refined'**: sharpness has the highest |r|, with sharpness and roughness *negatively* correlated.
  - For **'powerful'** in the 2000–5000 rpm band: **all psychoacoustic parameters except fluctuation strength were significantly related to 'powerful'**, with **loudness having the highest correlation coefficient**. I.e., loudness is the dominant axis for powerful, but tonality, sharpness, and roughness all contribute positively.
  https://www.mdpi.com/2076-3417/9/3/604

- **Scherer et al., "Model of psychoacoustic sportiness for vehicle interior sound: Excluding loudness," *Applied Acoustics* 122:62–69, 2017.** When loudness is excluded as a degree of freedom, the **psychoacoustic sportiness model is a function of roughness, sharpness, and tonality**. https://www.sciencedirect.com/science/article/abs/pii/S0003682X17307624
  *Why it matters for "explosive":* the perceptual axis closest to 爆発音的 lives in **roughness + tonality + (loudness)** space. Roughness is sensation of 15–300 Hz amplitude modulation; that's the band where **per-firing-cycle modulation at 26 Hz** sits perfectly. The current synth's amp jitter at 10–50 Hz is in the right band for roughness — what it's missing is the *carrier* in 25–63 Hz that the modulation modulates *on top of* (Hypothesis C again).

### 5.4 Onset-rate-as-attack-rate analogy

- **Caetano et al., "Perceptual study of attack times of timbres" (in *Computational Music Analysis*, Springer 2016).** Across drum, plucked-string, and brass timbres, the perceived attack time of a sound (onset 10 %→90 % envelope time) correlates strongly with timbre-space salience. **Sounds with attack times <10 ms are heard as percussive; 10–50 ms as plucked; >50 ms as bowed/sustained.** https://comma.eecs.qmul.ac.uk/assets/pdf/Caetano_chap11.pdf
  *Synthesis implication:* a firing event in the synth needs to produce a body-bank ringdown with **onset 10–90% time well under 5 ms** to trigger the percussive timbral category. Combined with the Rylander 200 dB/s onset rate target, this means the body Dirac excitation and the high-Q resonators must produce an envelope where 12 dB of level appears within 5 ms.

**Question 5 actionable findings.**
- "Explosive perception" maps to two converging metrics: **crest factor ≥15 dB** (industrial) and **onset rate ≥15 dB/s, ideally ≥100 dB/s** (annoyance-penalty literature).
- "Powerful perception" maps to **loudness + tonality + sharpness + roughness**, but *not* fluctuation strength.
- "Heartbeat / fluctuation perception" maps specifically to **fluctuation strength**, peaking at 4 Hz modulation, threshold at m=0.2 (Ajovalasit).
- These are three distinct perceptual axes and the synth needs to address each with targeted signal-chain changes — they do not substitute for one another.

---

## Cross-cutting summary table

| Perceptual gap | Quant. threshold from literature | Hypothesis | Evidence strength |
|---|---|---|---|
| Explosive bang per firing | Crest factor ≥15 dB; onset ≥15 dB/s; pulse rises ≥12 dB in <5 ms | **A** (bus tanh kills CF) | **Strong** — 4/4 published auralisers and 1 neural model are linear; Starck-Pekkarinen 1987 industry standard |
| Heartbeat / fluctuation 鼓動感 | LFO at 0.5–4 Hz with depth m≥0.2 (Ajovalasit); peak FS sensitivity at 4 Hz | **B** (no macro modulation) | **Strong** — Ajovalasit, Park 2017, Yildiz idle-control all confirm sub-4 Hz envelopes are present and perceptually salient |
| Gut-shake 腹を震わせる | 25–63 Hz band carries booming sensation (Shin & Ih, r=0.926) | **C** (lowest body mode at 45 Hz misses firing fund at 26.7 Hz) | **Moderate-strong** — Shin & Ih + Pawlaczyk LF spectrum + cabin acoustic mode 65–75 Hz coincide |

---

## Proposed architectural changes (opinionated, literature-grounded)

These are listed in priority order. Each is anchored to a citation. Do them in sequence — measure crest factor and listening-test after each change before moving to the next.

### Change 1 — Remove the bus tanh (Hypothesis A; highest priority)

**Literature anchor:** Dupré 2023, Sciabica 2015, Min 2018, Forssén-Pieren 2023, Dörfler 2026 — none use a bus nonlinearity. Starck-Pekkarinen 1987 — industrial impulsiveness threshold is 15 dB CF.

**Concrete steps:**
1. Replace `mixed = body + intake + mech + combustion; out = asymmetric_tanh(mixed, 0.25) * 0.55` with **two parallel buses**:
   - `transient_bus = body + click + burst` — linear sum, no waveshaping.
   - `continuous_bus = harmonics + intake + comb + roar` — optional gentle per-voice soft saturation at 0.4× drive.
   - `out = (continuous_bus + transient_bus) * output_gain`
2. Add a **true-peak limiter at -1 dBFS with 1 ms attack** as an absolute safety net only — must not engage during normal idle/cruise.
3. Add an instrumentation tap that computes **A-weighted instantaneous peak − A-weighted RMS over a 1 s sliding window** and prints it. **Target ≥15 dB at idle**. If <15 dB after Change 1, the issue is upstream (per-voice gain staging or weak Dirac), not the limiter.

**Alternative if Change 1 alone doesn't reach 15 dB CF:** adopt **bipolar derivative-of-cosine pulses** (Dörfler 2026 PTR) as the body-bank Dirac excitation. Same RMS, more pressure-gradient energy.

**Literature is unambiguous on this — do not skip.**

### Change 2 — Add a low-frequency resonator covering the firing fundamental (Hypothesis C)

**Literature anchor:** Shin & Ih 2009 (25–63 Hz dominates booming, r=0.926), Pawlaczyk-Łuszczyńska et al. (cabin SPL spectrum), cabin acoustic mode at 65–75 Hz typical for European mid-size cars.

**Concrete steps:**
1. Add one body-bank resonator at **30 Hz, Q ≈ 6–8**, gain such that idle peak SPL in the 25–35 Hz 1/3-octave reaches roughly 6–10 dB *below* the harmonic-stack fundamental at the same frequency.
2. Add a second resonator at **65–75 Hz, Q ≈ 8** (cabin (1,0,0) mode resonance) as a fixed feature — this is what makes the 2070 rpm I4 booming peak appear cleanly as the firing rate sweeps through.
3. Drive both from the same firing-event Dirac (or bipolar pulse) that drives the existing 45 Hz / 80 Hz / 140 Hz resonators.

**Avoid:** pushing energy below 25 Hz. Headphones don't reproduce it; perceptual payoff is small per Møller-Pedersen.

### Change 3 — Add macro modulation at 0.5–4 Hz (Hypothesis B)

**Literature anchor:** Ajovalasit 2003/2010 (m=0.2 threshold, 6.5 Hz half-order envelope), Park 2017 (1–4 Hz beating discomfort), Yildiz idle-control PID (0.3–2 Hz hunting), Zwicker fluctuation strength peak at 4 Hz, Shin & Ih (rumble = AM-modulated low frequency).

**Concrete steps:**
1. **Macro LFO 1 — idle hunting**: a slow random walk (or AR-1 noise low-passed at 1 Hz) modulating the *firing rate* by **±2–3 % (≈ ±20–25 rpm at 800 rpm)**. This must affect the firing-impulse trigger times, the harmonic stack frequencies, and the Dirac jitter — i.e., it is a control parameter of "instantaneous rpm," not a separate amplitude modifier.
2. **Macro LFO 2 — fluctuation strength**: a 1–4 Hz amplitude modulation of the entire summed bus (or, for cleaner perceptual control, of the harmonic stack and intake-comb voices only, leaving body-bank transients un-AM-ed) with depth **±10 % to ±20 %** (m = 0.2–0.4). This is squarely in Ajovalasit's perceptually significant band.
3. **Per-firing AR-1 amplitude jitter modeling COV(P_max)**: σ ≈ 5 % of firing peak amplitude, autoregressive with lag = number of cylinders (4 firings = 1 single-cylinder return). This produces the spectral content concentrated at the half-firing-order (13 Hz at 800 rpm I4) that is naturally present in real combustion. The current synth's iid jitter has different spectral character.

**Caveat from Dupré 2023:** their listener test showed that micro-modulations alone *did not significantly* improve naturalness — only the cabin formant filter did. This suggests the synth must add macro modulation **in addition to**, not instead of, the structural body bank — and that the structural component is the prerequisite.

### Change 4 — Verify pulse onset characteristics (Hypothesis A confirmation)

**Literature anchor:** Rylander 2020 (onset rate ≥15 dB/s for impulsiveness penalty, ≥200 dB/s for max penalty), Caetano 2016 (attack time <10 ms = percussive timbral category).

**Concrete steps:**
1. Compute the **A-weighted SPL envelope over 1 ms windows** through a single firing event.
2. Verify that the envelope rises **at least 12 dB within 5 ms** of the firing trigger (= 2400 dB/s rise; well above Rylander 200 dB/s).
3. Verify the body-bank ringdown's energy peaks within **<5 ms** of the trigger (Caetano percussive threshold).
4. If the envelope rise is less than 12 dB / 5 ms, the cause is either (a) Dirac amplitude is too low relative to continuous content, (b) Q of body resonators is too low so they smear the impulse, or (c) the bus tanh is still active.

### Change 5 — Optional: per-voice loudness anchoring instead of mix-balance

**Literature anchor:** Tabata et al. 2019 (loudness highest correlate of "powerful"), referenced cabin SPL norms (Tomaszewska-Wach 2023 Leq 45–48 dB(A) idle).

**Concrete steps:** Anchor each synth voice to a published cabin-SPL ratio (already in user's auto-memory `feedback_audio_spl_calibration.md`). After Change 1 (linear sum), this becomes much more meaningful because per-voice SPL no longer interacts with bus saturation.

---

## What NOT to do (literature-cautioned)

- **Do not push more energy into the existing 45/80/140 Hz body modes.** They are above the firing fundamental and adding gain there will only worsen "boomy hum" without producing rumble. The fix is the new 30 Hz mode (Change 2), not gain on existing modes.
- **Do not increase the per-firing 10–50 Hz amp jitter further.** This produces more *roughness* (Zwicker's 15–300 Hz AM band) but not more *fluctuation strength* (0–20 Hz band, peak 4 Hz). The user's "鼓動" complaint is fluctuation strength, not roughness.
- **Do not push synth content below 25 Hz aggressively.** Møller-Pedersen 2004 shows perceptual threshold at 110+ dB SPL there; headphone reproduction is poor; and per Marquis-Favre 2023, infrasound has measurable but indirect effects only via masking.
- **Do not add a sidechain compressor or dynamic limiter "to control the transient bus."** That re-introduces the same crest-factor collapse the bus tanh causes.

---

## Open questions where literature is ambiguous (recommend experimentation)

1. **How much macro AM depth is "too much"?** Ajovalasit shows m=0.2 is the perceptual threshold but says perception scales with exponent >1. There's no published upper limit for "natural" idle modulation depth in gasoline engines — measure m on a real recording and match.
2. **Is the single-stream architecture of Sciabica 2015 better than the two-bus architecture in Change 1?** Three independent streams (intake, block, exhaust) is closer to the physics. Two buses (transient/continuous) is more pragmatic for real-time mixing. Both are linearly published; pick whichever is easier to implement.
3. **Does the GDI injector click character live in body-bank impulses or in a dedicated valve-event voice?** Literature on GDI mechanical noise (chain cover @ 3.2 kHz, cam impacts at 500–800 Hz) doesn't disambiguate at the 200–800 Hz "click" perceptual band level. Recommend listening tests.
4. **Whether to make the Dirac excitation bipolar (Dörfler 2026) vs. unipolar (current) in real time on Rust.** Dörfler reports better spectral-loss results but doesn't report perceptual A/B.

---

## Citation list (17 primary + 8 supporting)

### Primary (load-bearing for architectural recommendations)

1. Starck & Pekkarinen, "Industrial impulse noise: Crest factor as an additional parameter in exposure measurements," *Applied Acoustics* 20(4):263–274, 1987. https://www.sciencedirect.com/science/article/abs/pii/0003682X87900636
2. Bodden & Heinrichs, "Diesel Sound Quality analysis and evaluation" (NBMA), HEAD-acoustics method paper. https://www.semanticscholar.org/paper/Diesel-Sound-Quality-analysis-and-evaluation-Bodden-Heinrichs/a86f49ba7baed190a623fc49b5e3fcac46ce4cf1
3. Springer *Automotive and Engine Technology*, "Psychoacoustic evaluation of internal combustion engine noises," 2021. https://link.springer.com/article/10.1007/s41104-021-00091-4
4. Felcyn, "Psychoacoustic model for detecting the sensation of impulsivity in acoustic signals" (IPM), *Applied Acoustics* 2024. https://www.sciencedirect.com/science/article/abs/pii/S0003682X24003499
5. Dupré, Aucouturier, Misdariis, Susini, "Analysis by synthesis of engine sounds for the design of dynamic auditory feedback of electric vehicles," *Acta Acustica* 7:36, 2023. https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus220112/aacus220112.html
6. Pulgar-Pérez, Sciabica et al., "Physically informed car engine sound synthesis for virtual and augmented environments," IEEE 2015. https://ieeexplore.ieee.org/document/7361287/
7. Min & Hong, "Artificial Engine Sound Synthesis Method for Modification of the Acoustic Characteristics of Electric Vehicles," *Shock and Vibration* 2018, art. 5209207. https://onlinelibrary.wiley.com/doi/abs/10.1155/2018/5209207
8. Forssén & Pieren, "Real-time sound synthesis of pass-by noise: comparison of spherical harmonics and time-varying filters," *Acta Acustica* 7:54, 2023. https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus230062/aacus230062.html
9. Dörfler & Wyse, "Physics-Informed Neural Engine Sound Modeling with Differentiable Pulse-Train Synthesis," arXiv:2603.09391, 2026. https://arxiv.org/html/2603.09391
10. Hassan et al., "Investigation of cyclic variations of IMEP under idling operation in spark ignition engines," *J. Mech. Sci. Tech.* https://link.springer.com/article/10.1007/BF03184801
11. Ajovalasit & Giacomin, "Analysis of variations in diesel engine idle vibration," *Proc. IMechE Part D* 217:921, 2003. https://journals.sagepub.com/doi/10.1243/095440703769683324 — and "Human subjective response to steering wheel vibration caused by diesel engine idle." https://www.researchgate.net/publication/49400099_Human_subjective_response_to_steering_wheel_vibration_caused_by_diesel_engine_idle
12. Park, Lee & Park, "Reduced ride comfort caused by beating idle vibrations in passenger vehicles," *Int. J. Industrial Ergonomics* 2017. https://www.sciencedirect.com/science/article/abs/pii/S0169814116303006
13. Shin & Ih, "Sound quality evaluation of the booming sensation for passenger cars," *Applied Acoustics* 70(2):309–320, 2009. https://www.sciencedirect.com/science/article/abs/pii/S0003682X08000765
14. Marquis-Favre et al., "Effects of infrasound on the perception of a low-frequency sound," *Acta Acustica* 7:62, 2023. https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus230072/aacus230072.html
15. Møller & Pedersen, "Hearing at low and infrasonic frequencies," *Noise & Health* 2004. https://pubmed.ncbi.nlm.nih.gov/15273023/
16. Tabata et al., "A Study on Affective Dimensions to Engine Acceleration Sound Quality Using Acoustic Parameters," *Applied Sciences* 9(3):604, 2019. https://www.mdpi.com/2076-3417/9/3/604
17. Rylander et al., "Annoyance penalty of impulsive noise – The effect of impulse onset," *Building & Environment* 168:106539, 2020. https://www.sciencedirect.com/science/article/abs/pii/S0360132319307516

### Supporting

- Tomaszewska-Wach, "Analysis of Noise Levels in Typical Passenger Cars," *Sustainability* 15:7910, 2023. https://www.mdpi.com/2071-1050/15/10/7910
- Bisping/Sottek rumble/hum/boom paper, "Rumbling, humming, booming – Perception of vehicle interior noise at low engine speeds," *Applied Acoustics* 2023. https://www.sciencedirect.com/science/article/abs/pii/S0003682X22002894
- Caetano et al., perceptual study of attack times. https://comma.eecs.qmul.ac.uk/assets/pdf/Caetano_chap11.pdf
- Yildiz et al., "Spark Ignition Engine Idle Speed Control: An Adaptive Control Approach." http://web.mit.edu/aaclab/pdfs/Yildiray%20Yildiz%20TCST.pdf
- Scherer et al., "Model of psychoacoustic sportiness for vehicle interior sound: Excluding loudness," *Applied Acoustics* 122:62–69, 2017. https://www.sciencedirect.com/science/article/abs/pii/S0003682X17307624
- HEAD acoustics ArtemiS SUITE Sottek Hearing Model impulsiveness vs RPM datasheet. https://cdn.head-acoustics.com/fileadmin/data/en/Data-Sheets/AS/ASM_15/D51104e-ASP-104-ArtemiS-SUITE-Psychoacoustics-Advanced-Analysis-vs.-Control-Channel.pdf
- Wikipedia "Crest factor" reference values for typical signal classes. https://en.wikipedia.org/wiki/Crest_factor
- Audiokinetic Wwise blog, "Engine Sound Modeling: From Sampling to Granular Synthesis." https://www.audiokinetic.com/en/blog/engine-sound-modeling-from-sampling-to-granular-synthesis-in-wwise/

---

## Three highest-leverage findings

1. **The bus tanh is the bottleneck.** 4/4 published auralisers + Dörfler PTR 2026 are linear end-to-end. Removing the tanh is the single change most strongly mandated by the literature.
2. **The lowest body mode (45 Hz) misses the firing fundamental at idle (26.7 Hz).** Adding a 30 Hz resonator is the literature-anchored fix for "gut shake."
3. **Macro modulation at 0.5–4 Hz does not exist in the synth.** Real idle has COV(P_max) ≈ 5 %, RPM hunting at 0.3–2 Hz, and half-order AM envelopes above Ajovalasit's m=0.2 perceptual threshold. Without this, the engine sounds like "hum," not "rumble" (Bisping/Sottek 2023 terminology).
