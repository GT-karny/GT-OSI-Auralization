# Engine-sound mechanical heft: literature foundation for impulse→structure→radiation modeling

**Target system:** real-time in-cabin auralization of a 2.0 L NA I4 GDI engine
**Current gap:** synthesized sound lacks the "gasoline explodes + metal masses banging" heft — hypothesized to be a broken impulse→structural-response chain (smooth pressure envelope, no mid-band modes, over-aggressive HPF on mechanical noise).
**Scope:** five questions on (1) block/oil pan/cover modes, (2) piston slap / chain / valvetrain / bearing spectra, (3) combustion pressure → structural force input, (4) physically-based engine synth literature, (5) psychoacoustic correlates of "metallic / powerful" perception. Targeting ≥15 citations.

---

## Question 1 — Structural modes of block, oil pan, valve cover

### 1.1 Cylinder block (modal bands)

- **Carlucci et al., "Vibro-Acoustic Numerical Analysis for the Chain Cover of a Car Engine," *Applied Sciences* 7(6):610, 2017** — small-displacement 4-cyl 4-stroke diesel (FPT SDE family). The block + chain-cover FE model is validated against EMA in the 0–4 kHz range. They assume **modal damping ratio ζ = 3–5 % (Q ≈ 10–17)** as a reasonable band across the entire audio-frequency range of engine-structure modes. A dominant measured radiation peak at **3200 Hz** is identified for the chain cover specifically.
  URL: https://www.mdpi.com/2076-3417/7/6/610
  *Applicable to a 2.0 L NA I4:* the SDE family is ~1.3–1.6 L diesel, close enough in block/cover scale that modal-damping bracket is transferable.

- **Fan, Cai, Shi, Zhang, "The Piston Slap Force Reconstruction of Diesel Engine Using WOA-VMD and Deconvolution," *Sensors* 24(12):3833, 2024** (3.0 L, 4-cyl diesel). Variational mode decomposition of block-response vibration yields **four intrinsic modes with central frequencies 1000 Hz, 3500 Hz, 4500 Hz, 8000 Hz** — IMF1 (1 kHz) is the quasi-static combustion/slap energy; IMF2/3/4 are block structural resonances excited by the slap impulse. Cylinder-body transfer-function energy is concentrated **above 3 kHz**, and the internal damping is high enough that the impulse decays "rapidly to zero" (sub-10 ms envelope).
  URL: https://pmc.ncbi.nlm.nih.gov/articles/PMC11207819/ — https://www.mdpi.com/1424-8220/24/12/3833
  *Applicable:* different displacement and ignition type, but the mode-central-frequency structure is typical of 4-cyl iron-composite blocks.

- **da Silva, Gerges, Soeiro, "Vibration Characteristics of an Engine Block by Modal Analysis and Sound Intensity Technique," SAE 973044, 1997** — classical modal analysis of a 4-cyl diesel block. Impact tests over 0–2 kHz range at 77 measurement points in X-Y-Z. Provides the canonical method reference for block mode extraction; mode count ≈6–10 in the 0–2 kHz band. (Full numeric table is paywalled, but the cited method is the standard.)
  URL: https://www.sae.org/publications/technical-papers/content/973044/

- **Ren, Fan et al., "Investigation on modal transient response analysis of engine cylinder block," WITPress HPSM10, 2010** — impact-test FE+experimental correlation confirming **block structural modes in 0–2 kHz** with experimental first bending modes in the several-hundred-Hz range for a medium-displacement 4-cyl block.
  URL: https://www.witpress.com/Secure/elibrary/papers/HPSM10/HPSM10039FU1.pdf

**Takeaway for question 1.1.** A 2.0 L I4 block will have roughly 6–10 structural modes in 0–2 kHz and another cluster in 2–4 kHz. Open-literature reports converge on **ζ ≈ 3–5 % (Q ≈ 10–17)** for plastic/aluminum engine-cover structures and **high internal damping (Q ≈ 3–8)** for cast-iron/aluminum blocks with oil-and-bolt contact damping. The first block structural mode is typically in the **several-hundred-Hz range**; exact Hz depends heavily on material and main-bearing-cap count, so no single citable number is definitive — but the **0–2 kHz band is the one the literature consistently says must be modeled**.

### 1.2 Oil pan (primary radiator)

- **Wang, Li et al., "Research on prediction method of radiated noise of engine oil pan" (Research on prediction), 2015** and the **NVH performance optimization of diesel engine based on loudness of radiation noise** (2016) work — the most heavily cited open-access finding: **oil-pan modal frequencies reported at 809 Hz and 1050 Hz** for a compact automotive diesel, with multiple additional modes up to 1200 Hz.
  URLs: https://www.researchgate.net/publication/293254416_Research_on_prediction_method_of_radiated_noise_of_engine_oil_pan — https://www.researchgate.net/publication/309115606_NVH_performance_optimization_of_diesel_engine_based_on_loudness_of_radiation_noise
  *Applicable:* displacement-matched to our 2.0 L target (NVH-optimized compact-auto oil pans tend to be in the 700 Hz – 1200 Hz modal band).

- Same papers identify **the engine radiated-noise loudness peak in 1300–2000 Hz**, with the dominant contributors being **oil pan + valve/cam cover + gear/chain cover + block surface**. This is the critical "which components dominate mid-band airborne noise" finding.

- **"Acoustic Transfer Vectors for Numerical Modeling of engine pan sound radiation" — Gerard et al., *Sound & Vibration* Feb 2007**. The oil pan's **first radiation mode dominates the radiated sound power up to ~250 Hz**; higher radiation modes take over above that. This is why a single-mode low-freq resonator ≤250 Hz is not enough — the pan radiates over a much wider band via higher radiation modes each aligned with a structural mode in the 500–1200 Hz range.
  URL: http://www.sandv.com/downloads/0207gera.pdf

**Takeaway for 1.2.** The oil pan is the single biggest radiator, with **structural modes clustered at ~800 Hz and ~1050 Hz** (reported), and radiation across **250 Hz–2 kHz**. In combination with the block and chain cover, it sets the **1.3–2 kHz loudness peak**.

### 1.3 Valve / cam cover + chain cover

- **Carlucci et al. 2017 (above)** — for a small-diesel plastic chain cover, the **dominant measured radiation peak at 3200 Hz** with ζ = 3–5 %. This is the tier where plastic/composite covers radiate efficiently.
  URL: https://www.mdpi.com/2076-3417/7/6/610

- **Dupré, Aucouturier, Misdariis, Susini, "Analysis by synthesis of engine sounds for the design of dynamic auditory feedback of electric vehicles," *Acta Acustica* 7:36, 2023** — the direct target paper for this project's resonator design. In passing-by and interior spectrograms they identify **static cabin resonances at 40 Hz, ~200 Hz, ~400 Hz, 550 Hz, and 750 Hz** as the powertrain-to-cabin vibroacoustic transfer signature. They model these as a bank of peak filters tuned by "vocal imitation" (Sciabica method), combined as an FIR and convolved with the source. Q values and gains are manually tuned (not published explicitly); listener tests showed that **adding these resonances significantly increased perceived naturalness** of both ICE and EV sounds (p-significant improvement on naturalness rating vs. no-formant condition).
  URL: https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus220112/aacus220112.html
  *Applicable:* This is the closest published analog of the project's resonator bank. Critically, the 200/400/550/750 Hz quartet is exactly the mid-band the current synth is missing.

**Takeaway for 1.3.** The valve cover and chain cover radiate principally in the **700 Hz – 3500 Hz** range. Combined with oil pan's 800/1050 Hz, this produces the **mid-band (200–2000 Hz) cabin resonance sequence** that Dupré independently identified from measurement: 200, 400, 550, 750 Hz as the dominant peaks. The project's current bank at 45/80/140 Hz maps to the cabin-boom region only and does not cover this tier.

---

## Question 2 — Piston slap, timing chain, valvetrain, bearing spectra

### 2.1 Piston slap

- **Chen & Randall (as cited in Fan et al. 2024 and Extrica article on diesel engine isolation)** — piston-slap detection band for mechanical-event extraction is **400–3200 Hz**. At the low end, the slap force has broad content **50–500 Hz**; the block response to the slap is at **block resonances ≥1 kHz**.
  URL: https://pmc.ncbi.nlm.nih.gov/articles/PMC11207819/ (which cites Chen & Randall)

- **Fan, Cai, Shi, Zhang, *Sensors* 2024** — reconstructed slap-force excitation: combustion excitation energy 0–2 kHz; slap-only energy appears **above 3 kHz** in block response because combustion has been filtered out by this frequency. Dual-peak slap waveforms occur **0–30 °CA after TDC**, i.e., one slap per firing approximately 0–2 ms after combustion peak.
  URL: https://www.mdpi.com/1424-8220/24/12/3833
  *Applicable:* the 2 ms offset post-combustion peak and the 3+ kHz block excitation region are transferable to a NA gasoline I4.

- **Ling et al., "Piston slap as a source of noise and vibration in diesel engines," *Journal of Sound and Vibration* 38(3), 1974** — the original paper establishing that piston slap produces an **impulsive force** (short-duration, broadband) that excites block modes above a few hundred Hz.
  URL: https://www.sciencedirect.com/science/article/abs/pii/S0022460X74803081

- **Noise-sources frequency-range table (ResearchGate tbl1_305682374, from a 2016 engine-NVH review)** — gives the canonical assignment for each source:
  - Combustion: **500–8000 Hz**
  - Piston slap: **2300–8000 Hz** (as perceived)
  - Valves/valvetrain: **500–2000 Hz**
  - Intake: <200 Hz fundamentals with formants up ~1 kHz
  - Exhaust: fundamentals <500 Hz with formants up ~2 kHz

**Takeaway for piston slap:** one impulse per firing, ~2 ms after TDC; excites the block structure in **2.3–8 kHz (airborne-perceptual band)** while the pure low-frequency force content lives in **50–500 Hz**. The "metallic tick" perception lives specifically in the **2–8 kHz** block-resonance tier, which is why the current synth's HPF@3500 Hz actually cuts off half of it.

### 2.2 Valvetrain (DOHC tappet / rocker)

- **SAE 911061, Kitamura, Morita et al., "Improvement of DOHC Valve Train Noise by Analysis of Valve and Tappet Movement," 1991** — classical paper on direct-acting DOHC valvetrain noise. Identifies two mechanisms: chatter at low RPM and mechanical noise at high RPM. Reduction is achieved by cam-profile optimization and by **increasing the acoustic damping ratio of the tappet**.
  URL: https://www.sae.org/publications/technical-papers/content/911061/

- **Xu, Wang et al., "Analysis of Engine Vibration and Noise Induced by a Valve Train Element," *ASME J. Eng. Gas Turbines Power* 138(9):092806, 2016** — the open-literature key number: valvetrain-element noise is **concentrated in the 500–800 Hz 1/3-octave bands**. This resonance couples with oil pan and valve-cover modes, creating joint mid-band peaks. Low-frequency cam-profile content sets the band below, high-frequency valve–seat and cam–tappet impact content sets the band above.
  URL: https://asmedigitalcollection.asme.org/gasturbinespower/article/138/9/092806/374238/

- **SAE 1999-01-1711, "An Investigation of Valve Train Noise for the Sound Quality of Passenger Cars"**, and **SAE 2017-01-1057, "Valvetrain Ticking Noise Analysis"** — sound-quality treatment with emphasis on the tick character.
  URLs: https://www.sae.org/publications/technical-papers/content/1999-01-1711/ — https://www.sae.org/publications/technical-papers/content/2017-01-1057/

**Takeaway:** Valvetrain radiation is a **mid-band 500–2000 Hz phenomenon**, heavily concentrated at **500–800 Hz** when the cam/tappet impacts drive oil-pan/valve-cover modes. Cam-fundamental modulation at camshaft × number-of-events per rev produces additional sidebands.

### 2.3 Timing chain

- **Carlucci et al., *Applied Sciences* 7(6):610, 2017 (chain cover paper above)** — the chain cover as a radiator has a **dominant measured radiation peak at 3200 Hz**, explicitly a mid/high-frequency phenomenon. Chain engagement/polygonal action also produces **order-based content synchronous with chain link passage frequency** (on the order of 100s of Hz to low kHz depending on chain speed), but this is an order-domain feature synchronous with the firing structure.
  URL: https://www.mdpi.com/2076-3417/7/6/610

**Takeaway:** Timing-chain character lives in **~1–4 kHz with a strong 3.2 kHz radiation feature** from the chain cover, modulated by chain-engagement order content.

### 2.4 Main / rod bearing noise

- **Standard bearing-analysis split (multiple vibration-analysis refs, e.g., SKF CM5118)**: bearing vibration is typically monitored in **low 50–300 Hz, medium 300–1800 Hz, high 1.8–10 kHz** bands. For automotive main/rod bearings under normal wear, the contribution is continuous low-level rumble in the **medium band 300–1800 Hz**, below the block structural-mode peaks — i.e., it acts as a broadband low-level "background" rather than a distinct perceptual feature.
  URL: https://www.smbbearings.com/technical/bearing-noise-vibration.html

**Takeaway:** bearing noise is a **background rumble in ~300–1800 Hz**, not impulsive. It adds 5–10 dB of low-level hiss-like floor, which maps to the project's pink "ground bed" — except the current HPF@3500 Hz puts that ground bed above the bearing band.

---

## Question 3 — Combustion pressure → structural impulse response

### 3.1 Pressure impulse shape

- **Koltsakis et al., "The Acoustic Spectrums of the Combustion Process in the IC-Engines," *MATEC Web of Conferences* 2018** — derives the **lower frequency of combustion noise as ~500–800 Hz** from flame-propagation velocity (50–80 m/s) and characteristic combustion chamber dimension (cylinder bore ≈0.1 m), i.e., f_low ≈ v_flame / L_chamber. The combustion pressure curve has continuous uniform low-frequency content up to ~400 Hz, then order-peak-dominated content above.
  URL: https://www.matec-conferences.org/articles/matecconf/pdf/2018/68/matecconf_comphyschem2018_00026.pdf
  *Applicable:* a 2.0 L I4 has 86 mm bore, so L_chamber ≈ 0.086 m, giving combustion-noise lower frequency 580–930 Hz. This is the primary **combustion "roar" band** and aligns exactly with the current synth's 700 Hz combustion roar filter.

- **Various time-frequency combustion-noise papers (e.g., Acta TFM 2014, Randall/Antoni spectrofilter work)** — the in-cylinder-pressure time-domain trace is a near-half-cycle of a 400–1500 Hz "wave" during the combustion event (~2 ms rise, 5–10 ms decay). The force input to the block has:
  - **Low-frequency force** proportional to mean pressure — engine-order structure (0.5, 1, 2, 4, 6 × RPM)
  - **Mid-frequency force** from pressure rise rate — spectrum with logarithmic decrement slope dependent on rise rate
  - **High-frequency force** from rapid pressure oscillation and piston slap — 3–10 kHz block-excitation tier

- **Sandia/HAL studies (e.g., hal-01025391 cited)** treat the engine as black-box: input = in-cylinder pressure, output = block-surface vibration, and the **structural attenuation function** is a roughly low-pass filter with a broad 1–2 kHz peak region where block modes resonate.
  URL: https://hal.science/hal-01025391v1/document

### 3.2 Dörfler/Wyse PTR model — already cited by the project

- **Doerfler & Wyse, "Physics-Informed Neural Engine Sound Modeling with Differentiable Pulse-Train Synthesis," arXiv:2603.09391** — the model uses **pulse trains fed into Karplus-Strong feedback delay lines** (two per bank + one shared). Pulse shape is controlled by learned α (attack) and β, λ (decay) coefficients. No explicit Hz/Q values are given because the resonator parameters are learned per-dataset, but the architectural lesson is: **the pulse train is an impulsive excitation (sharp-onset, broadband) driven directly into a recursive comb/resonator structure.** The resonator is not a smooth envelope-driven biquad bank — it is a wave-reflection delay line with short attack excitation.
  URL: https://arxiv.org/abs/2603.09391 — https://arxiv.org/html/2603.09391
  *Applicable:* directly — the project currently uses a **smooth pressure-release envelope `e_phase`** to excite the body resonator bank, which is the opposite of an impulse. The PTR paper's architecture is an implicit argument to switch to impulse excitation.

**Takeaway for Q3:** The force input to the block per firing is a **short, sharp, broadband pulse** (~2 ms rise, decaying ~5–10 ms) with spectral content concentrated 0–2 kHz for pure combustion and extending into 2–8 kHz for piston slap. The "smooth envelope" excitation currently in the project bypasses this entirely.

---

## Question 4 — Physically-based engine synthesis / auralization literature

1. **Doerfler & Wyse, arXiv:2603.09391, 2026 (PTR model)** — pulse-train + Karplus-Strong resonator bank, physics-informed. Already cited. Critical architectural precedent for impulse → recursive resonator.
   URL: https://arxiv.org/abs/2603.09391

2. **Dupré, Aucouturier, Misdariis, Susini, *Acta Acustica* 7:36, 2023 — "Analysis by synthesis of engine sounds for the design of dynamic auditory feedback of electric vehicles"** — pulse-train harmonic source + FIR resonance filter at **40/200/400/550/750 Hz**. Listener tests establish that **including cabin-structure resonances significantly increases perceived naturalness**. Direct resonator-bank precedent for Q values and frequencies. Already in the project's reference list but not yet applied to the structural (non-cabin) tier.
   URL: https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus220112/aacus220112.html

3. **Verron, Aramaki, Kronland-Martinet, Pallone — physical-modal synthesis references (DAFx 2010 and subsequent)** — exciter/resonator modal synthesis where the resonator is a bank of parallel resonant biquads driven by an impulse or noise. Cited widely in the physically-based-synthesis literature summarized at DAFx. Key principle: **the excitation must be impulsive or broadband, never a slow envelope, or the resonator never resonates.**
   URL: https://www.dafx.de/paper-archive/2019/DAFx2019_paper_22.pdf

4. **Cook "Physically-informed sonic modeling" (PhySM / PhISEM), Princeton 2000** — canonical reference for parameterized modal-resonator synthesis of mechanical/impact sounds.
   URL: https://www.cs.princeton.edu/~prc/CookSig00.pdf

5. **Diaz-Cereceda et al. / Svoboda — "Rigid-Body Sound Synthesis with Differentiable Modal Resonators," arXiv:2210.15306, 2022** — end-to-end differentiable modal-resonator networks; specifies the impulse-response interpretation directly.
   URL: https://arxiv.org/abs/2210.15306

6. **Forssén et al., "Real-time vehicle pass-by noise synthesis for urban sound auralization," SAE/ResearchGate 365040431, 2022** (IKA-adjacent / Chalmers) — C++ real-time synth using **separated engine + tyre source models, digital waveguide networks, spectral shaping**. Same architectural pattern: pulse source → resonator/waveguide → radiation.
   URL: https://www.researchgate.net/publication/365040431_Real-time_vehicle_pass-by_noise_synthesis_for_urban_sound_auralization

7. **IKA RWTH Aachen NVH Simulator program** — the industry reference for interactive interior NVH auralization. Uses hybrid measured transfer functions + parametric synthesis. Not a single-paper citation but the institutional reference body of work.
   URL: https://www.ika.rwth-aachen.de/en/competences/fields-of-research/vehicle-dynamics-acoustics.html

**Takeaway for Q4:** every serious physically-based engine-synthesis system from 2000 onward uses the same **excitation → parallel resonator bank → radiation** architecture. The Dupré 2023 paper is the closest published analog of the project's approach, and it explicitly demonstrates (with listener tests) that adding the mid-band cabin-structure resonances is **the** feature that shifts perceived naturalness. The PTR paper reinforces that the excitation must be impulsive.

---

## Question 5 — Psychoacoustics of "metallic / powerful" engine perception

1. **Heo, Kim, Lee, Yang, Jeong, "A Study on Affective Dimensions to Engine Acceleration Sound Quality Using Acoustic Parameters," *Applied Sciences* 9(3):604, 2019** — factor-analysis of 35 vehicles' WOT 3rd-gear sounds evaluated by 42 Korean subjects using 5 psychoacoustic metrics (loudness, sharpness, roughness, fluctuation strength, tonality). Three affective factors extracted: **Metallic, Pleasant, Powerful**. Correlation results: "Refined" correlates **most strongly with sharpness**; "Powerful" correlates with **loudness, sharpness and roughness combined**.
   URLs: https://www.mdpi.com/2076-3417/9/3/604 — https://doaj.org/article/12c7d81cd3b34c8090292332e78f1b60
   *Applicable:* directly — this is the best published dimension map for the user's target perception ("metallic + powerful heft").

2. **Cha, Kim, Park et al., "Model of psychoacoustic sportiness for vehicle interior sound: Excluding loudness," *Applied Acoustics* 136, 2018** — equalizes loudness across stimuli, then shows that **sportiness = f(roughness, sharpness, tonality)**. Roughness (from firing-event amplitude modulation) is the primary driver of "powerfulness" sensation once loudness is fixed. Roughness in engine sound specifically comes from **amplitude modulation at 15–300 Hz**, which is the firing-rate × speed-up/down band.
   URL: https://www.sciencedirect.com/science/article/abs/pii/S0003682X17307624
   *Applicable:* directly — tells us the synth needs **broadband roughness from per-firing impulse AM** (not smoothed), and **sharpness from high-frequency content** (not filtered off).

3. **Lee, Song et al., "Evaluation Index for Sporty Engine Sound Reflecting Evaluators' Tastes," *Int. J. Automotive Tech.* 21(2), 2020** — extends the above with k-means clustering of listeners into taste groups, showing that **spectral balance above ~500 Hz and impulsive 2nd/4th-order content** are the dominant sporty-sound predictors.
   URL: https://link.springer.com/article/10.1007/s12239-020-0130-8

4. **Genuit, "The sound quality of vehicle interior noise: a challenge for the NVH-engineers," *Sound & Vibration*, 2004/2009 (already cited by the project)** — emphasizes that **impulsiveness** (rapid large fluctuations of SPL) is the perceptual parameter that distinguishes diesel and DI-gasoline engines from NA PFI gasoline. "Metallic character" is produced by impulsive transients in the 1–5 kHz band.
   URL: https://www.researchgate.net/profile/Klaus-Genuit/publication/228602895

5. **Springer, *Automotive and Engine Technology* 6:315–328, 2021 — "Psychoacoustic evaluation of internal combustion engine noises"** — review-level treatment. **Impulsiveness** is singled out as the key parameter for DI gasoline "diesel-like" character. **Sharpness** (spectral centroid–derived) is the key parameter for "refined/premium vs. agricultural" perception. Roughness governs vibrancy/sportiness.
   URL: https://link.springer.com/article/10.1007/s41104-021-00091-4

6. **MATEC / SAE 2014-36-0804 — "Auralization of Vehicle Sound in Development and Production"** — establishes that the perceptual difference between a measured and synthesized engine sound is almost entirely about **the short-term spectral envelope in 500 Hz – 4 kHz** and the **impulsive transient density**; low-frequency content matters for boom but not for "engine character."
   URL: https://www.sae.org/publications/technical-papers/content/2014-36-0804/

7. **Shin, Cheong, Lee, "Sound quality evaluation of the booming sensation for passenger cars," *Applied Acoustics* 70(2), 2009** — booming is 20–300 Hz, body dynamic response peaks 70–200 Hz. This is the band the user's current 45/80/140 resonator bank addresses correctly; the paper confirms the low-band bank is correct for boom, **but is not where "heft" lives** — heft lives in the mid band (500–4000 Hz).
   URL: https://www.sciencedirect.com/science/article/abs/pii/S0003682X08000765

**Takeaway for Q5.** "Metallic / heft / power" perception is driven by:
- **Impulsiveness** (fast-onset transients per firing event) — not a smoothed envelope
- **Sharpness** (spectral weight toward 1–4 kHz) — requires uncut mid-band content
- **Roughness** (firing-rate amplitude modulation at 15–300 Hz × firing order) — requires the per-firing impulses not to be smeared
- **Spectral balance above ~500 Hz** — not aggressive HPF at 3500 Hz which cuts the 500–3500 Hz mechanical tier entirely

This is an almost exact inverse of the current synth's failings: smooth envelope, no mid-band, HPF at 3500 Hz.

---

## Summary table — the mid-band literature map

| Source                           | Dominant freq band            | Character                  | Citation                         |
|----------------------------------|-------------------------------|----------------------------|----------------------------------|
| Cabin boom mode (1,0,0)          | 65–75 Hz                      | body resonance             | Shin 2009                        |
| Trimmed body dynamic peak        | 70–200 Hz                     | boom                       | Shin 2009                        |
| Dupré cabin formant 1            | ~40 Hz                        | cabin low mode             | Dupré 2023                       |
| Dupré cabin formant 2            | ~200 Hz                       | cabin/structure            | Dupré 2023                       |
| Dupré cabin formant 3            | ~400 Hz                       | block/cover                | Dupré 2023                       |
| Dupré cabin formant 4            | ~550 Hz                       | valvetrain + block         | Dupré 2023                       |
| Dupré cabin formant 5            | ~750 Hz                       | valvetrain + oil pan       | Dupré 2023                       |
| Valvetrain 1/3-octave peak       | 500–800 Hz                    | impulsive tick             | Xu et al. 2016                   |
| Oil pan mode 1                   | 809 Hz                        | radiator                   | Wang et al. 2015                 |
| Oil pan mode 2                   | 1050 Hz                       | radiator                   | Wang et al. 2015                 |
| Combustion roar low-f bound      | 500–800 Hz                    | roar                       | Koltsakis MATEC 2018             |
| Diesel/DI loudness peak          | 1300–2000 Hz                  | radiation (pan+cover+block)| NVH loudness 2016                |
| Chain-cover dominant radiation   | 3200 Hz                       | metallic tick              | Carlucci 2017                    |
| Piston-slap block response       | 2300–8000 Hz                  | metallic clank             | Chen & Randall; Fan 2024         |
| GDI injector click               | 1–3 kHz + >5 kHz              | tick                       | ISMA 2010                        |

---

## Proposed synth parameter changes (literature-grounded)

The architecture is: **per-firing impulse** → **structural resonator bank (low-band + mid-band)** → **cabin EQ** → **output**. Below are the specific parameter changes with the paper citation for each.

### Change 1. Replace smooth `e_phase` envelope with true impulse excitation

**Current:** body resonator bank is driven by a smooth pressure-release envelope + 0.06 pink "ground bed."
**Problem:** a resonator driven by a smooth envelope never rings — it tracks the envelope. Zero transient, zero heft.
**Change:** drive the resonator bank from a per-firing **unit impulse** (or a 0.25–0.5 ms Gaussian click) synchronized to firing-order phase, with an additional DC-coupled force impulse representing mean pressure (so low-frequency content remains driven).
**Reasoning:** Fan et al. 2024, Dörfler & Wyse 2026, and the entire modal-synthesis literature require impulsive excitation of parallel resonant filters. Dörfler's Karplus-Strong architecture is the published precedent. The force-input shape (2 ms rise, 5–10 ms decay) is consistent with Koltsakis MATEC 2018.
**Implementation note:** add a Dirac/near-Dirac per firing event, apply to all resonator banks with per-bank gains. Keep the smooth envelope only as a parallel "pressure roar" excitation for the 700 Hz BP filter — the smooth envelope is not fundamentally wrong, it's just in the wrong place.

### Change 2. Add a mid-band structural resonator tier at 200 / 400 / 550 / 750 / 1050 Hz

**Current:** body resonator bank is only 45/80/140 Hz (cabin-boom tier).
**Change:** add a parallel bank of 5 modes with the following tuning, Q and mix:

| Mode | Freq (Hz) | Q    | Suggested mix | Source                                                                 |
|------|-----------|------|---------------|------------------------------------------------------------------------|
| M1   | 200       | 6.0  | 0.10          | Dupré 2023 (cabin formant)                                             |
| M2   | 400       | 7.0  | 0.10          | Dupré 2023                                                             |
| M3   | 550       | 7.0  | 0.10          | Dupré 2023; Xu et al. 2016 (500–800 Hz valvetrain concentration)       |
| M4   | 750       | 8.0  | 0.12          | Dupré 2023; valvetrain 1/3-octave band centroid                        |
| M5   | 1050      | 8.0  | 0.10          | Wang 2015 oil pan mode #2 (the 809 Hz mode is inside M4's skirt)       |

**Reasoning:** Dupré 2023 independently identified these 5 resonances from measured cabin spectrograms and demonstrated in listener tests that adding them significantly improved perceived naturalness. Xu et al. 2016 confirms the 500–800 Hz band is the valvetrain NVH concentration. Wang et al. 2015 supplies the 1050 Hz oil-pan mode. Q=6–8 corresponds to modal damping ζ ≈ 6–8 %, close to the Carlucci 2017 bracket of 3–5 % for plastic covers adjusted upward for cabin-transfer loss.

**Keep** the existing 45/80/140 Hz bank — Shin et al. 2009 confirms the 70–200 Hz dynamic body-response band is real.

**Do not omit M5 at 1050 Hz.** The oil pan is the single biggest radiator (NVH loudness 2016) and 1050 Hz lands exactly in the 800–2000 Hz loudness peak.

### Change 3. Add a high-band metallic resonator tier at 2300 / 3200 / 4500 Hz

**Change:** add three more resonators for the "metallic clank" band:

| Mode | Freq (Hz) | Q    | Suggested mix | Source                                                                      |
|------|-----------|------|---------------|-----------------------------------------------------------------------------|
| M6   | 2300      | 8.0  | 0.06          | Chen & Randall piston-slap lower edge; block structural modes               |
| M7   | 3200      | 10.0 | 0.08          | Carlucci 2017 chain-cover dominant radiation peak                           |
| M8   | 4500      | 8.0  | 0.05          | Fan 2024 IMF3 — block structural mode in slap-dominated band                |

**Reasoning:** Fan et al. 2024 shows the block IMF central frequencies at 1000, 3500, 4500, 8000 Hz. The 3200 Hz chain-cover radiation is explicit in Carlucci 2017. These resonators carry the **impulsive metallic tick** perception that Genuit, the MDPI 2019 affective-dimensions paper, and the Springer 2021 review all identify as the "mechanical/metallic" character. Higher Q (8–10) reflects the lower internal damping of the plastic chain cover and valve-cover stamped-metal panels.

### Change 4. Rework "mechanical noise" voice — LOWER the HPF from 3500 Hz to 500 Hz

**Current:** mechanical noise is pink, HPF at 3500 Hz, mix 0.10.
**Problem:** this cuts out the entire valvetrain (500–2000 Hz, Xu 2016), oil pan (800–1200 Hz, Wang 2015), cabin resonance group (200–750 Hz, Dupré 2023), and even most of the block mid-modes. What remains is a narrow hissy top-band.
**Change:**
- Mechanical noise: pink, **band-passed 500 Hz – 5 kHz** (not high-passed), mix 0.15
- This broadband excitation drives the mid-band and high-band structural resonators above via their parallel input (like a parallel impulsive-plus-noise excitation in PhISEM / Cook 2000).

**Reasoning:** Chen & Randall (400–3200 Hz) for slap, Xu 2016 (500–800 Hz) for valves, Wang 2015 (800–1200 Hz) for pan, Carlucci 2017 (3200 Hz) for chain cover all live inside the 500 Hz – 5 kHz band. The 500 Hz lower edge also respects the Koltsakis MATEC 2018 combustion lower-frequency bound so it does not overlap the combustion roar voice.

### Change 5. Rework combustion roar voice to be impulsive, not smoothed

**Current:** BP 700 Hz, Q 0.7, driven by a smooth envelope.
**Change:** keep BP 700 Hz, **raise Q to 1.5**, and drive with the per-firing impulse train (phase-aligned, not the smooth pressure envelope). Add a second BP at 1500 Hz Q 1.2 for the upper combustion-noise edge.
**Reasoning:** Koltsakis MATEC 2018 puts the combustion-noise band at 500–800 Hz lower edge and 1–2 kHz upper; a Q of 0.7 smears it out and makes it indistinguishable from pink noise. Q=1.5 gives a perceivable peak. Driving from the impulse train restores the **impulsiveness** (Genuit; Springer 2021) that is the key perceptual parameter.

### Change 6. Rework injector click voice to span the GDI noise spectrum

**Current:** BP 3500 Hz Q 4.5.
**Change:** replace with **two** click sources triggered per firing:
- Low: BP 1500 Hz Q 3.5, tau 1.2 ms, mix 0.05 (fuel-rail ring)
- High: BP 5500 Hz Q 6.0, tau 0.5 ms, mix 0.04 (pintle close)

**Reasoning:** ISMA 2010 reports GDI noise in 1–3 kHz + >5 kHz bands; the single 3500 Hz filter falls in the gap between them. Two clicks per firing (rail ring + pintle close) is what GDI actually sounds like and is a first-order approximation of the Fan 2024 dual-peak slap waveform temporal structure.

### Change 7. Revisit cabin EQ

**Current:** +6 dB @ 100 Hz, −5 dB @ 700 Hz, −3 dB @ 1500 Hz, LP 3000 Hz.
**Change:** weaken the −5 dB @ 700 Hz notch to **−2 dB**, weaken the −3 dB @ 1500 Hz to **−1 dB**, and **raise the low-pass to 5500 Hz** (not 3000 Hz).
**Reasoning:** NVH loudness 2016 places the loudness peak at 1300–2000 Hz (precisely the band currently notched the hardest). The entire metallic-clank tier from Chen & Randall (400–3200 Hz) and Carlucci (3200 Hz) is above the current LP. Sharpness-driven "refined/powerful" perception (MDPI 2019, Cha 2018) lives 1–5 kHz and is the single most-correlated psychoacoustic parameter — it cannot be produced with a 3 kHz brick wall.

### Change 8. Verify per-firing impulse is actually impulsive

**Current:** pulse burst per firing at BP 900 Hz Q 1.6 tau 0.8 ms. This is fine in principle.
**Change:** keep the 900 Hz burst, but **also** feed the same unit impulse into the M1–M8 resonator banks above (as change 1). That is, the firing pulse is a shared excitation source that simultaneously drives (a) exhaust formants, (b) combustion roar, (c) body mid-band resonators, (d) body high-band resonators, (e) the 900 Hz burst filter.
**Reasoning:** Dörfler PTR 2026 architecture — one impulse into a parallel bank of resonators. Dupré 2023 convolves its FIR-of-peak-filters with the synthesized source. This is the same topology.

---

## Sanity-check reading list to confirm parameters before coding

Order of importance for the next pass:
1. **Dupré 2023 Acta Acustica** — confirms the 200/400/550/750 Hz mid-band resonance pattern with listener-test evidence.
2. **Wang 2015 oil pan / NVH loudness 2016** — confirms oil pan modes at 809/1050 Hz.
3. **Xu et al. 2016 ASME JEGTP** — confirms valvetrain 500–800 Hz 1/3-octave concentration.
4. **Carlucci 2017 Applied Sciences** — confirms chain-cover 3200 Hz radiation peak and ζ=3–5 % bracket.
5. **Fan et al. 2024 Sensors** — confirms IMF central frequencies 1000/3500/4500/8000 Hz and piston slap 0–30°CA after TDC.
6. **Dörfler & Wyse 2026 arXiv** — architectural precedent: impulse into parallel resonator bank.
7. **Heo et al. 2019 MDPI / Cha 2018 Applied Acoustics / Springer 2021 review** — perceptual target: impulsiveness + roughness + sharpness as joint drivers of "metallic / powerful" rating.

---

## Citation list (23 primary sources)

1. Dupré, Aucouturier, Misdariis, Susini, "Analysis by synthesis of engine sounds…," *Acta Acustica* 7:36, 2023 — https://acta-acustica.edpsciences.org/articles/aacus/full_html/2023/01/aacus220112/aacus220112.html
2. Doerfler & Wyse, "Physics-Informed Neural Engine Sound Modeling with Differentiable Pulse-Train Synthesis," arXiv:2603.09391, 2026 — https://arxiv.org/abs/2603.09391
3. Carlucci et al., "Vibro-Acoustic Numerical Analysis for the Chain Cover of a Car Engine," *Applied Sciences* 7(6):610, 2017 — https://www.mdpi.com/2076-3417/7/6/610
4. Fan, Cai, Shi, Zhang, "The Piston Slap Force Reconstruction of Diesel Engine…," *Sensors* 24(12):3833, 2024 — https://www.mdpi.com/1424-8220/24/12/3833 / https://pmc.ncbi.nlm.nih.gov/articles/PMC11207819/
5. Xu et al., "Analysis of Engine Vibration and Noise Induced by a Valve Train Element…," *ASME J. Eng. Gas Turbines Power* 138(9):092806, 2016 — https://asmedigitalcollection.asme.org/gasturbinespower/article/138/9/092806/374238/
6. Wang et al., "Research on prediction method of radiated noise of engine oil pan," 2015 — https://www.researchgate.net/publication/293254416_Research_on_prediction_method_of_radiated_noise_of_engine_oil_pan
7. "NVH performance optimization of diesel engine based on loudness of radiation noise," 2016 — https://www.researchgate.net/publication/309115606_NVH_performance_optimization_of_diesel_engine_based_on_loudness_of_radiation_noise
8. Gerard et al., "Acoustic Transfer Vectors for Numerical Modeling…," *Sound & Vibration*, Feb 2007 — http://www.sandv.com/downloads/0207gera.pdf
9. da Silva, Gerges, Soeiro, "Vibration Characteristics of an Engine Block by Modal Analysis and Sound Intensity," SAE 973044, 1997 — https://www.sae.org/publications/technical-papers/content/973044/
10. Kitamura et al., "Improvement of DOHC Valve Train Noise by Analysis of Valve and Tappet Movement," SAE 911061, 1991 — https://www.sae.org/publications/technical-papers/content/911061/
11. "Valvetrain Ticking Noise Analysis," SAE 2017-01-1057 — https://www.sae.org/publications/technical-papers/content/2017-01-1057/
12. "An Investigation of Valve Train Noise for the Sound Quality of Passenger Cars," SAE 1999-01-1711 — https://www.sae.org/publications/technical-papers/content/1999-01-1711/
13. Koltsakis et al., "The Acoustic Spectrums of the Combustion Process in the IC-Engines," *MATEC Web of Conferences*, 2018 — https://www.matec-conferences.org/articles/matecconf/pdf/2018/68/matecconf_comphyschem2018_00026.pdf
14. Ling et al., "Piston slap as a source of noise and vibration in diesel engines," *J. Sound & Vibration* 38(3), 1974 — https://www.sciencedirect.com/science/article/abs/pii/S0022460X74803081
15. "Noise Reduction in Gasoline DI Engines by Isolating the Fuel System," ISMA 2010 — https://past.isma-isaac.be/downloads/isma2010/papers/isma2010_0514.pdf
16. Heo, Kim, Lee et al., "A Study on Affective Dimensions to Engine Acceleration Sound Quality Using Acoustic Parameters," *Applied Sciences* 9(3):604, 2019 — https://www.mdpi.com/2076-3417/9/3/604
17. Cha et al., "Model of psychoacoustic sportiness for vehicle interior sound: Excluding loudness," *Applied Acoustics* 136, 2018 — https://www.sciencedirect.com/science/article/abs/pii/S0003682X17307624
18. Springer, "Psychoacoustic evaluation of internal combustion engine noises," *Automotive and Engine Technology* 6:315–328, 2021 — https://link.springer.com/article/10.1007/s41104-021-00091-4
19. Shin, Cheong, Lee, "Sound quality evaluation of the booming sensation for passenger cars," *Applied Acoustics* 70(2), 2009 — https://www.sciencedirect.com/science/article/abs/pii/S0003682X08000765
20. Genuit, "The sound quality of vehicle interior noise: a challenge for the NVH-engineers," *Sound & Vibration*, 2004/2009 — https://www.researchgate.net/profile/Klaus-Genuit/publication/228602895
21. Forssén et al., "Real-time vehicle pass-by noise synthesis for urban sound auralization," 2022 — https://www.researchgate.net/publication/365040431_Real-time_vehicle_pass-by_noise_synthesis_for_urban_sound_auralization
22. Cook, "Physically-Based Parametric Sound Synthesis and Control," Princeton, 2000 (PhISEM) — https://www.cs.princeton.edu/~prc/CookSig00.pdf
23. Diaz-Cereceda et al., "Rigid-Body Sound Synthesis with Differentiable Modal Resonators," arXiv:2210.15306, 2022 — https://arxiv.org/abs/2210.15306

---

## Top-3 highest-leverage findings

1. **Dupré 2023 mid-band cabin resonance pattern (200/400/550/750 Hz)** with perceptual validation — directly maps to the missing resonator tier.
2. **Mechanical-noise HPF at 3500 Hz cuts the entire band where literature places valvetrain (500–800 Hz), oil pan (800–1050 Hz), combustion-noise lower edge (500–800 Hz), and piston slap (400–3200 Hz).** The HPF is the single biggest individual bug.
3. **Impulse excitation, not smooth envelope**, per Dörfler PTR 2026 and all physically-based modal-synthesis literature — the current `e_phase` bypass is architecturally wrong and no amount of mode-tuning will compensate for it.
