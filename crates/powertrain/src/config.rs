//! Static configuration types for the powertrain synthesis voices.
//!
//! This module owns `IceConfig` — the huge per-preset parameter bundle
//! consumed by `crate::synth::IceAdditiveSynth` — and the factory
//! `IceConfig::i4_na()` that builds the default hot-hatch I4 preset.
//! All the phase-by-phase tuning notes stay attached to the fields
//! themselves because they document the rationale behind each knob.

/// Maximum number of cylinders the per-cylinder state arrays in
/// `IceAdditiveSynth` can hold. Fixed at compile time so the whole
/// synth remains allocation-free in `tick()`. Covers every production
/// reciprocating engine layout up through V12; anything larger would
/// need its own preset family anyway.
pub const MAX_CYLINDERS: usize = 12;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowertrainKind {
    Ice4Stroke,
}

/// T3-c (`docs/investigations/engine-order-am-roughness-t3.md` §9):
/// per-harmonic phase offsets θ_k applied to the legacy sine stack.
///
/// The legacy stack is a *sine-phase* harmonic complex — every order
/// crosses zero together at the firing phase, which makes the sum a
/// band-limited pulse train regardless of what the pressure-release
/// envelope does on top (§8.3). Schroeder (1970) phases keep the
/// magnitude spectrum identical while flattening the temporal
/// envelope.
///
/// Both signs must be measured: the physical waveform is flat either
/// way, but cochlear phase curvature is negative, so the positive
/// Schroeder complex re-acquires a strongly modulated envelope in the
/// internal representation (Hall et al., JASA 2016) — see §9.4.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HarmonicPhaseMode {
    /// Legacy sine-phase stack — `sin(k·φ_mod)`, no offset. Default.
    Off,
    /// Positive Schroeder phase (`C = +1.0` in §9.3). Physically flat
    /// envelope; §9.4's prediction is that this one stays rough in the
    /// cochlear internal representation.
    SchroederPos,
    /// Negative Schroeder phase (`C = -1.0` in §9.3). Physically flat
    /// envelope; §9.4's prediction is that this is the sign that
    /// actually lowers roughness.
    SchroederNeg,
}

/// Static configuration for an ICE powertrain preset.
#[derive(Debug, Clone)]
pub struct IceConfig {
    pub kind: PowertrainKind,
    /// Number of cylinders. Combined with `rpm` this yields the
    /// fundamental firing frequency `cylinders × rpm / 120`.
    pub cylinders: u8,
    /// Idle RPM — informational lower bound for sweep generators and
    /// the anchor for normalized engine-speed scaling of noise voices.
    pub idle_rpm: f32,
    /// Redline RPM, used to clamp `tick()`'s input and as the upper
    /// anchor for normalized engine-speed scaling.
    pub redline_rpm: f32,

    // ---- Phase 4: harmonic stack ----
    /// Amplitude of each harmonic of the firing frequency. Element `i`
    /// controls the amplitude of harmonic `i + 1`.
    pub harmonic_amplitudes: Vec<f32>,

    // ---- Phase 6c: sub-integer (half) orders of f_fire ----
    /// Amplitudes of the sub-integer firing orders. Element `i` is
    /// the order `(2*i + 1) / 2` of `f_fire` — i.e. 0.5, 1.5, 2.5,
    /// 3.5, … For an I4 these are the 1st/3rd/5th/7th *crank* orders
    /// that real engines radiate on top of the firing orders, even
    /// when perfectly balanced. Breaking the purely-integer grid is
    /// what pushes the harmonic stack out of "pipe organ" territory
    /// and into "engine bay". Empty vector = disabled.
    pub half_order_amplitudes: Vec<f32>,

    // ---- Phase 10: modal harmonic bank (impulse-excited BP bank) ----
    /// v1 A/B toggle. When `false` the legacy continuous-sine harmonic
    /// stack runs; when `true` the integer harmonics are replaced by a
    /// parallel bandpass bank excited by the same per-firing Dirac
    /// impulse that drives the body resonator bank. The half-order
    /// sub-integers stay on the sine path in either mode (v1 scope).
    pub use_modal_harmonic_bank: bool,
    /// Amplitude of each mode in the modal harmonic bank. Element `i`
    /// corresponds to the `k = i + 1` multiple of `f_fire`. Initially
    /// mirrors `harmonic_amplitudes` so A/B isolates "synthesis method"
    /// from "spectral balance".
    pub modal_harmonic_amplitudes: Vec<f32>,
    /// Q value of each mode in the modal harmonic bank. Element `i`
    /// corresponds to the `k = i + 1` bandpass. Low-k modes want high
    /// Q so their decay time (`τ ≈ Q / (π·f)`) spans one firing period
    /// at low RPM; high-k modes use lower Q so they die between firings
    /// and don't smear into muddy phase interference.
    pub modal_harmonic_qs: Vec<f32>,
    /// Post-sum gain applied to the modal harmonic bank output. Tuned
    /// by ear so the A/B-switched signal sits at a similar loudness as
    /// the legacy sine stack — bandpass Dirac responses peak at `α/a0`
    /// which, summed across 10 modes, is crest-factor-ier than the
    /// smooth sine sum.
    pub modal_harmonic_bank_gain: f32,
    /// Phase 10 Step B/C: per-mode bandpass centre offset. Element
    /// `i` sets the centre frequency of mode `k = i + 1` to
    /// `k · f_fire · (1 + modal_harmonic_detune[i])`. The Step B
    /// mental model — "break the integer grid so the ear stops
    /// fusing harmonics into a sawtooth" — turned out to be wrong:
    /// a quasi-periodic Dirac train has its spectral energy at
    /// `k · f_fire` regardless of the filter centre, so detuning
    /// only attenuates the integer peaks, it does not shift them.
    /// Length must match `modal_harmonic_amplitudes`. Step C zeroes
    /// the default so the field acts as a no-op; kept around as a
    /// per-mode attenuation curve for future tuning and because the
    /// wobble LFO shares its update path.
    pub modal_harmonic_detune: Vec<f32>,
    /// Phase 10 Step B: slow FM wobble amplitude (fractional). Each
    /// mode's centre frequency is additionally multiplied by
    /// `1 + modal_harmonic_wobble_depth · sin(2π · rate · t + φ_k)`
    /// where `φ_k` is a per-mode phase offset so the modes don't
    /// wobble in sync. Typical depth 0.003–0.008 — small enough to
    /// stay below the pitch-perception threshold but large enough
    /// to create audible beating between harmonics as they drift
    /// relative to each other. Set to `0.0` to disable.
    pub modal_harmonic_wobble_depth: f32,
    /// Phase 10 Step B: FM wobble rate in Hz. Real structural modes
    /// on a running engine shift by small fractions of a percent at
    /// sub-Hz to low-Hz rates due to thermal drift, load coupling,
    /// and airflow; a 0.7–2 Hz LFO is a simple perceptual stand-in.
    pub modal_harmonic_wobble_rate_hz: f32,

    /// Overall harmonic-stack level multiplier at `load = 0`. Scales
    /// linearly to `1.0` at `load = 1`. Set above zero so off-throttle
    /// combustion remains audible. Typical 0.35–0.55.
    pub harmonic_level_floor: f32,

    // ---- Phase 6a: cycle-to-cycle variability ----
    /// Per-firing frequency perturbation as a fraction of `f_fire`,
    /// applied as a constant multiplier over each firing cycle.
    /// Typical 0.005–0.02 (i.e. ±0.5–2%).
    pub freq_jitter_depth: f32,
    /// Per-firing amplitude perturbation applied to the harmonic stack
    /// each cycle. Typical 0.03–0.10.
    pub amp_jitter_depth: f32,

    // ---- Phase 7a: persistent cylinder-to-cylinder variance ----
    /// Persistent (not per-cycle) amplitude bias depth applied
    /// independently to each cylinder at synth construction. Each
    /// cylinder's firing envelope and pulse burst are multiplied by
    /// `1 + r · cyl_bias_depth` where `r ∈ [-1, 1]` is drawn once per
    /// cylinder. This models manufacturing tolerances (injector
    /// flow, compression ratio, ring seal) that make one cylinder
    /// systematically louder than its neighbours. Unlike the
    /// per-cycle jitter above, this does not re-roll — the same
    /// pattern of "strong" and "weak" cylinders persists across
    /// every engine cycle, which is what introduces audible content
    /// at the engine-cycle rate `f_fire / N_cyl` in real recordings.
    /// Typical 0.02–0.05 for healthy production engines; 0.08+ for a
    /// deliberately rough character. At `0.0` every cylinder is
    /// identical and strict N-periodicity is preserved.
    pub cyl_bias_depth: f32,

    // ---- Phase 7b: pressure-release pulse primitive ----
    // Dörfler-style per-firing pulse shape. `φ` is the within-cycle
    // phase in `[0, 2π)`; the envelope is
    //     `E(φ) = (1 − exp(−α·φ)) · exp(−β·φ)`.
    // All four pulse parameters are linearly interpolated between
    // the *idle* and *WOT* values by `load ∈ [0, 1]`, so throttling
    // up physically sharpens the attack (`α↑`), lengthens the tail
    // (`β↓`), compresses the onset harder (`ν↓`), and tilts the
    // spectrum brighter (`λ↓`). These four together replace Phase
    // 6a's `brightness_floor` and Phase 6b's `firing_env_*` state.
    /// Attack-rate coefficient of the pressure pulse envelope at
    /// `load = 0`. Larger values give a faster rise. Typical 3–5.
    pub pulse_alpha_idle: f32,
    /// Attack-rate coefficient at `load = 1`. Should be `> idle`.
    /// Typical 6–9.
    pub pulse_alpha_wot: f32,
    /// Tail-decay coefficient of the pressure pulse envelope at
    /// `load = 0`. Larger values give a shorter tail. Typical 1.8–2.5.
    pub pulse_beta_idle: f32,
    /// Tail-decay coefficient at `load = 1`. Should be `< idle`
    /// so WOT has a longer post-peak ring. Typical 1.0–1.5.
    pub pulse_beta_wot: f32,
    /// Phase-bend exponent at `load = 0`. Maps `φ → 2π · (φ/2π)^ν`
    /// so the intra-cycle sine arguments speed up during the first
    /// part of the pulse. Values `< 1` compress the onset, values
    /// `> 1` stretch it. Typical 0.65–0.80.
    pub pulse_nu_idle: f32,
    /// Phase-bend exponent at `load = 1`. Should be `< idle` for a
    /// harder onset at WOT. Typical 0.50–0.60.
    pub pulse_nu_wot: f32,
    /// Per-harmonic spectral tilt coefficient at `load = 0`. The
    /// `k`-th harmonic is scaled by `exp(−½·k·λ)`, so higher `λ`
    /// damps the upper harmonics harder. This replaces Phase 6a's
    /// `brightness_floor` and has the same intent: off-throttle is
    /// darker, WOT is brighter. Typical 0.20–0.30.
    pub pulse_lambda_idle: f32,
    /// Spectral tilt coefficient at `load = 1`. Should be `< idle`
    /// so WOT brings the upper harmonics forward. Typical 0.10–0.18.
    pub pulse_lambda_wot: f32,

    // ---- T3 §6.1/§6.2: rotation-rate-dependent roughness control ----
    // MOSQITO/Daniel-Weber roughness measurements
    // (`docs/investigations/engine-order-am-roughness-t3.md`) found the
    // Phase 7b pulse envelope gates the harmonic stack at ~100%
    // modulation depth, which reproduces the textbook "1 asper"
    // stimulus (70 Hz tone, 100% AM) almost exactly whenever `f_fire`
    // passes through the roughness-sensitivity peak (~70 Hz, I4
    // ≈2100 rpm) — measured 3.75 asper at 1500 rpm vs. a ≲0.2 asper
    // in-cabin literature target. Roughness is strongly modulation-
    // rate-dependent (rises 15→70 Hz, falls off by 300 Hz) while the
    // crest-factor requirement
    // (`docs/investigations/engine-sound-visceral-heft-crest-factor.md`,
    // Starck & Pekkarinen 1987, ≥15 dB instantaneous) is not — and the
    // two peak at different rpm (idle ~800 rpm vs. roughness max
    // 1500–2000 rpm). T3 §5.2 exploits that split: lift the envelope
    // trough (a "floor") and soften the tail decay (`β`) only inside
    // the rpm band where `f_fire` is in the roughness-sensitive range,
    // leaving idle (and WOT) bit-identical to the legacy behaviour.
    /// Master A/B toggle for the T3 §6.1/§6.2 roughness-floor/β-scale
    /// treatment. **Default `false` — measured to be counterproductive
    /// and kept only as a documented, reproducible refuted A/B leg**
    /// (`docs/investigations/engine-order-am-roughness-t3.md` §8).
    /// MOSQITO Daniel–Weber roughness on the engine stem (normalized to
    /// 68 dB(A)) at cruise100 (2000 rpm) *rose* from 2.9811 asper
    /// (legacy) to 3.1905 asper with this leg alone enabled — and the
    /// decisive test, `pulse_floor_max = 1.0` (envelope contributes
    /// nothing at all), gives 4.5067 asper, the worst of every
    /// configuration measured. Root cause: `E'(φ)` multiplies
    /// `Σₖ aₖ·qᵏ·sin(k·φ_mod)`, whose harmonics are all phase-locked to
    /// the same firing phase φ, so that sum is itself an impulsive,
    /// near-100%-modulated pulse train by construction. Raising the
    /// floor (or lowering β) does not introduce an unmodulated carrier
    /// to dilute that modulation — it only adds more of the same
    /// phase-locked impulsive energy on top, which raises RMS/level
    /// without lowering the modulation index. It also erodes crest
    /// factor inside the gate band (cruise60 13.111 → 11.937 dB at the
    /// old shipped defaults) — bad on both axes. Set `true` to
    /// reproduce that A/B leg for further study.
    pub use_roughness_pulse_floor: bool,
    /// Maximum pulse-envelope floor (T3 §6.1), reached when the
    /// trapezoidal rpm gate `w` (see `pulse_floor_lo_*_hz` /
    /// `pulse_floor_hi_*_hz`) is `1.0`. Only takes effect when
    /// `use_roughness_pulse_floor` is `true`; see that field's doc
    /// comment for why the default leaves this mechanism disabled.
    pub pulse_floor_max: f32,
    /// Low edge of the trapezoidal gate's rising ramp, in `f_fire` Hz.
    /// Below this the floor is exactly `0`. Set to 42 Hz (not the
    /// round 40 Hz a naive reading of "40–120 Hz" in T3 §6.1 might
    /// suggest) specifically so that I4 @ 1200 rpm (`f_fire = 40 Hz`)
    /// and @ 900 rpm (`f_fire = 30 Hz`) both land in the flat `w = 0`
    /// region — required so `pressure_release_pulse_starts_at_zero_and_decays_by_end_of_cycle`
    /// (1200 rpm) and `phase9_output_clears_impulsive_crest_factor_floor`
    /// (900 rpm) keep seeing the legacy bit-identical envelope.
    pub pulse_floor_lo_start_hz: f32,
    /// High edge of the rising ramp — `w` reaches `1.0` here and stays
    /// there until `pulse_floor_hi_full_hz`.
    pub pulse_floor_lo_full_hz: f32,
    /// Low edge of the falling ramp — `w` starts decreasing from `1.0`
    /// above this `f_fire`.
    pub pulse_floor_hi_full_hz: f32,
    /// High edge of the falling ramp — `w` is exactly `0` at and above
    /// this `f_fire` (I4 ≈4500 rpm), clearing WOT.
    pub pulse_floor_hi_end_hz: f32,
    /// Multiplier applied to the load-interpolated `β` (tail decay,
    /// T3 §6.2) at full gate (`w = 1.0`); linearly blended down to
    /// `1.0` (no change) as `w → 0`. `1.0` disables the β-softening
    /// half of the treatment while leaving the floor active. Values
    /// `< 1.0` lengthen the pulse tail so adjacent firings' envelopes
    /// overlap more, filling in the AM trough physically rather than
    /// by an additive floor.
    pub pulse_beta_rough_scale: f32,

    // ---- T3-c §9: Schroeder-phase harmonic decorrelation ----
    // §8 measured that §6.1/§6.2 (envelope floor / β-softening) cannot
    // lower roughness because the modulation lives in the *carrier's*
    // phase structure, not the envelope: `Σₖ aₖ·qᵏ·sin(k·φ_mod)` sums
    // harmonics that are all phase-locked to the same firing phase φ,
    // which is itself an impulsive, band-limited pulse train
    // regardless of how flat the gating envelope is made. §9 attacks
    // the phase structure directly instead: replacing `sin(k·φ_mod)`
    // with `sin(k·φ_mod + θ_k)` for a Schroeder-phase θ_k leaves the
    // magnitude spectrum (and therefore tonal balance / sharpness)
    // untouched while flattening the temporal envelope. See
    // `docs/investigations/engine-order-am-roughness-t3.md` §9.3 for
    // the generalized (non-equal-amplitude) formula.
    /// Master A/B selector for the T3-c Schroeder-phase treatment.
    /// `Off` (default) reproduces the pre-T3-c sine-phase stack
    /// bit-for-bit. See [`HarmonicPhaseMode`] for the two signs and
    /// why both must be measured.
    pub harmonic_phase_mode: HarmonicPhaseMode,

    // ---- Phase 5: exhaust processing chain ----
    /// Fundamental of the feedback-comb exhaust model (Hz). This sets
    /// the comb delay length to `sample_rate / exhaust_fundamental_hz`.
    pub exhaust_fundamental_hz: f32,
    /// Comb feedback coefficient, in `[0.0, 0.95]`. Higher values ring
    /// longer and accentuate the comb peaks.
    pub exhaust_feedback: f32,
    /// Parallel bandpass formants layered on top of the comb output.
    /// Each entry is `(centre_hz, q, mix)` with the mix summing to the
    /// formant colour applied to the comb signal.
    pub exhaust_formants: Vec<(f32, f32, f32)>,
    /// Dry-to-wet blend between the raw harmonic stack and the
    /// processed exhaust signal. `0.0` = pure harmonic stack,
    /// `1.0` = pure exhaust path.
    pub exhaust_wet: f32,

    // ---- Phase 5 / 6a: broadband noise voices ----
    /// Low-pass cutoff of the pink-noise intake voice (Hz).
    pub intake_cutoff_hz: f32,
    pub intake_q: f32,
    /// Peak mix level of the intake voice (at redline, WOT).
    pub intake_mix: f32,
    /// Low-edge cutoff (Hz) of the mechanical-voice bandpass. Phase
    /// 8c replaces the old `mech_cutoff_hz = 3500` HP-only design
    /// with a HP(`mech_bp_low_hz`) → LP(`mech_bp_high_hz`) cascade
    /// at Butterworth Q. The cascade covers the 500 Hz – 5 kHz band
    /// where valvetrain (Xu *JEGTP* 2016), oil pan (Wang 2015),
    /// combustion-noise upper edge (Koltsakis MATEC 2018) and chain
    /// cover (Carlucci *Applied Sciences* 2017) actually radiate.
    /// See `docs/investigations/engine-sound-metallic-impulse-response.md`.
    pub mech_bp_low_hz: f32,
    /// High-edge cutoff (Hz) of the mechanical-voice bandpass.
    /// Forms the upper edge of the HP→LP cascade described on
    /// `mech_bp_low_hz`.
    pub mech_bp_high_hz: f32,
    /// Peak mix level of the mechanical voice (at redline).
    pub mech_mix: f32,

    // ---- Phase 6a: load-tracked combustion noise voice ----
    /// Centre frequency of the combustion-noise bandpass. This is the
    /// "combustion roar" band that rises sharply with throttle.
    pub combustion_noise_center_hz: f32,
    pub combustion_noise_q: f32,
    /// Peak mix of the combustion voice at `load = 1`, `rpm =
    /// redline`. Scales with the attack/release envelope output.
    pub combustion_noise_mix: f32,
    /// Attack time (seconds) of the combustion-noise envelope
    /// follower. Typical 0.03–0.06 so a throttle tip-in immediately
    /// adds broadband energy before the RPM has time to move.
    pub combustion_attack_s: f32,
    /// Release time (seconds) of the combustion-noise envelope
    /// follower. Typical 0.2–0.4.
    pub combustion_release_s: f32,

    // ---- Phase 6c: per-firing combustion pulse burst ----
    /// Centre frequency of the per-firing "pop" bandpass. Real
    /// cylinders radiate a short broadband blip at each firing whose
    /// spectrum peaks in the 1–3 kHz region.
    pub pulse_burst_center_hz: f32,
    pub pulse_burst_q: f32,
    /// Time constant (seconds) of the per-firing burst envelope.
    /// Typical 0.001–0.002 so the burst is effectively over within
    /// one firing cycle even at redline.
    pub pulse_burst_tau_s: f32,
    /// Peak mix level of the burst at `load = 1`. Scales with load so
    /// off-throttle cylinders pop quieter.
    pub pulse_burst_mix: f32,

    // ---- Phase 7f: modern direct-injection injector click voice ----
    /// Centre frequency of the injector click bandpass (Hz). Real
    /// piezo / solenoid GDI injectors fire against a 200–350 bar
    /// rail and produce a short mechanical click at each firing;
    /// the structural radiation peaks in the 3–4 kHz region where
    /// the injector body + valve seat resonance sits. This is the
    /// "カチカチ" cue that immediately distinguishes a modern
    /// direct-injection 2 L NA from an older port-injected engine
    /// of the same displacement. Typical 3000–4500 Hz.
    pub injector_click_center_hz: f32,
    /// Q of the click bandpass. Higher Q → more pitched / "peaky"
    /// click (solenoid body resonance); lower Q → broader
    /// mechanical clatter. Typical 3.0–6.0.
    pub injector_click_q: f32,
    /// Exponential decay time constant of one click, in seconds.
    /// Real injector clicks are 0.3–0.8 ms; shorter than the
    /// combustion pulse burst because the valve actuation event
    /// itself is fast. Typical 0.0004–0.0008.
    pub injector_click_tau_s: f32,
    /// Peak mix level of the click voice. Scaled by load (light at
    /// coast, full at WOT because rail pressure tracks demand) and
    /// fully gated to zero during DFCO (no fuel → no injector
    /// event). Typical 0.08–0.18.
    pub injector_click_mix: f32,

    // ---- Phase 6c / Phase 9: continuous-bus soft saturation ----
    /// Phase 9 repurposed this from its Phase 6c role as a post-mix
    /// clipper into a *continuous-bus-only* soft-saturation knob. The
    /// old design applied `asymmetric_tanh` to the whole signal after
    /// the sum, which flattened per-firing transients into the
    /// continuous noise floor and pinned the output crest factor near
    /// 1.7 dB — literature-impulsive threshold is ≥ 15 dB
    /// (Starck & Pekkarinen 1987). Phase 9 instead splits the signal
    /// into a continuous tonal+noise bus and a fully-linear transient
    /// bus, and applies a gentle asymmetric saturation to the
    /// *continuous* bus only, using this value as both the drive and
    /// the asymmetry coefficient. At 0.25 the resulting `tanh(x·k)/k`
    /// curve is near-linear for `|x| < 1.5` and still injects a small
    /// amount of even-harmonic "warmth" on sustained content; the
    /// transient bus is passed through untouched so firings retain
    /// their full peak-to-RMS ratio.
    /// Range `[0.0, 0.5]`. Set to 0 to bypass entirely.
    pub waveshaper_asymmetry: f32,

    // ---- W2: waveshaper anti-aliasing (noise-graininess pass) ----
    /// When `true`, both `asymmetric_tanh` call sites in
    /// `synth.rs` (continuous bus, and the Phase 11 direct-pressure
    /// path) run through `dsp::Oversampler4x` instead of being
    /// applied directly at the audio sample rate. `tanh` has
    /// infinite-order harmonic content, so applying it at 48 kHz
    /// folds every harmonic above Nyquist back down as an
    /// *inharmonic* alias — a distortion character that does not
    /// exist in real engine acoustics and reads as "digital
    /// grain" / added roughness (R proxy) rather than the tonal
    /// warmth the waveshaper is there for. See
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §4.4(a) / §5.2 and work item W2. A/B default is `false`
    /// (matches all pre-W2 behaviour and every existing preset/test);
    /// flip on via CLI (`--waveshaper-oversample-4x` in `app`, or the
    /// `psychoacoustics_test` dev binary's flag of the same name) to
    /// compare. Introduces a small, fixed FIR group delay (measured
    /// empirically in `crate::tests::primitives`) and a roughly 4x
    /// increase in CPU cost of the waveshaping step alone (the
    /// waveshaper is a tiny fraction of the whole `tick()` budget, so
    /// this is not expected to threaten the RT budget — see the W2
    /// report for the measured numbers).
    pub waveshaper_oversample_4x: bool,

    // ---- Phase 7c: DFCO / overrun cue ----
    /// Minimum RPM — as a fraction of `redline_rpm` — at which DFCO
    /// can be entered. Below this, deceleration fuel cutoff is
    /// physically unlikely (engine would stall or surge) so the
    /// synth ignores it even if the load signal dips. Typical 0.45.
    pub dfco_rpm_threshold_norm: f32,
    /// Gain applied to the pulse-primitive harmonic stack and the
    /// combustion pulse-burst voice while in DFCO. Represents the
    /// near-total absence of combustion — real engines still radiate
    /// some pumping noise, so typical values are 0.15–0.30 rather
    /// than 0.0.
    pub dfco_harmonic_scale: f32,

    // ---- Phase 7d/7e: body / structure-borne low-frequency resonance ----
    /// Multi-mode body resonator bank. Each entry is
    /// `(centre_hz, q, mix)` and describes one cabin / chassis /
    /// underbody structural mode. Real passenger-car cabins do not
    /// have a single clean resonance — the spectrogram of in-cabin
    /// noise shows multiple static peaks ("formants") in the 40 Hz,
    /// 200 Hz, 400 Hz, 550 Hz, 750 Hz region (Dupré et al., Acta
    /// Acustica 2023; Genuit, Interior Noise, Sound & Vibration
    /// 2009), and the dominant structure-borne booming band is
    /// 25–63 Hz (Braasch & Fels, Applied Acoustics 2022). A bank of
    /// 3–4 moderately damped bandpasses — typically 45 / 80 / 140 Hz
    /// or similar — models this modal density far more faithfully
    /// than a single high-Q peak, which sounds like a "tonal hum"
    /// rather than a "cabin full of bass". Phase 7e replaces the
    /// Phase 7d single-mode scalar fields with this bank.
    pub body_resonances: Vec<(f32, f32, f32)>,
    /// Level at which a pink-noise "structural bed" is fed into the
    /// body-resonator bank *in addition to* the per-firing pressure
    /// envelope. Without this, the body bank only rings when a
    /// firing pulse kicks it — which gives a series of decaying
    /// impulses that die between firings. A small pink bed
    /// (typical 0.04–0.10) makes the body bank ring continuously,
    /// producing the sustained "ground" of low-frequency energy that
    /// perceptually reads as "heft" / "weight" rather than
    /// "tapping". The pink noise goes through the same bandpass
    /// bank so only the resonant band survives — no broadband
    /// hiss is added to the output. Load-scaled internally so
    /// off-throttle stays clean.
    pub body_pink_excite_mix: f32,
    /// Scalar applied to the summed output of `body_resonators`
    /// after the mix-weighted per-mode sum. Phase 8a gain-staging
    /// knob — lets the widened 11-mode bank Σ mix ≈1.63 stay under
    /// the pre-tanh budget without changing the per-mode mix values
    /// (which are cited from literature, see
    /// `docs/investigations/engine-sound-metallic-impulse-response.md`).
    /// Default 0.55 gives `0.55 × 1.63 ≈ 0.90`, matching the
    /// pre-Phase-8 summed mix of 0.92 so the body-bank contribution
    /// to the final signal is preserved in level while its band
    /// coverage is extended.
    pub body_bank_gain: f32,

    // ---- Phase 7c: crackle / overrun pop voice ----
    /// Crackle bandpass centre frequency (Hz). Real decel-pop energy
    /// peaks in the 2–3 kHz region where the lean unburned-fuel
    /// pulse ignites in the hot exhaust. Typical 2500.
    pub crackle_center_hz: f32,
    /// Q of the crackle bandpass. Typical 2.0–3.5. Higher Q gives a
    /// more tonal "crack", lower Q gives a broader "paff".
    pub crackle_q: f32,
    /// Exponential decay time constant of a single crackle pop, in
    /// seconds. Slightly longer than the combustion pulse burst so
    /// individual pops remain distinct. Typical 0.002 s.
    pub crackle_tau_s: f32,
    /// Average rate (Hz) of crackle pops while in DFCO. Modelled as
    /// a Poisson process via the pop trigger RNG. Typical 10–15 Hz.
    pub crackle_rate_hz: f32,
    /// Peak level of a single crackle pop. Typical 0.30–0.45. Pops
    /// stack through the pulse burst BP and are summed into the
    /// body signal after the exhaust chain, so keep this in the
    /// same amplitude ballpark as `pulse_burst_mix`.
    pub crackle_level: f32,

    // ---- Phase 9: macro-scale modulation (fluctuation strength) ----
    // Real engines show three physical sources of slow amplitude /
    // frequency wobble that the per-firing CCV jitter above cannot
    // reproduce because it lives in Zwicker's roughness band
    // (20–300 Hz) instead of the fluctuation-strength band
    // (0.3–20 Hz, peak sensitivity at 4 Hz; Zwicker & Fastl 2007).
    // These fields inject content directly into the
    // fluctuation-strength band.
    //
    // Literature anchors:
    //   - Ajovalasit & Giacomin 2003/2010 — diesel idle carrier + AM
    //     envelope, perceptual threshold at m = 0.2;
    //   - Park 2017 — 1–4 Hz auxiliary-belt beats drop comfort 3.8 dB;
    //   - Yildiz — SI idle PID produces ±25 rpm hunting at 0.3–2 Hz;
    //   - Hassan 2017 — SI COV(Pmax) 5–10% with half-order envelope
    //     autocorrelation, i.e. per-cylinder not iid.
    /// Idle-hunting LFO frequency (Hz). The ECU idle PID loop and
    /// aux-load compensation produce a slow ±few-% wobble in the
    /// actual crankshaft rpm, even at nominally "steady" idle. 0.7 Hz
    /// matches typical gasoline idle-PID cut-off frequencies.
    pub idle_hunt_hz: f32,
    /// Idle-hunting depth as a fraction of rpm. ±2–3% is typical for
    /// a healthy production SI engine; ±0.025 is the midpoint anchor.
    /// Modulates `f_fire` inside `tick()` so every harmonic and every
    /// firing event carries the same fractional wobble.
    pub idle_hunt_depth: f32,
    /// Slow-AM LFO frequency (Hz) for the continuous (tonal + noise)
    /// bus. Sits in Zwicker's fluctuation-strength band. 2.5 Hz
    /// straddles the Ajovalasit diesel-idle half-order envelope
    /// (≈ 6 Hz at rated idle, scales with rpm) and the Park auxiliary-
    /// belt beat band (1–4 Hz).
    pub slow_am_hz: f32,
    /// Slow-AM modulation index `m`. 0.2 is the Ajovalasit perceptual
    /// threshold; 0.3 is "clearly audible chest-beat"; above 0.5 the
    /// signal pumps and the modulation becomes the dominant cue.
    /// Only the continuous bus is modulated — the transient bus is
    /// left non-AM so per-firing events carry the full crest factor.
    pub slow_am_depth: f32,
    /// AR(1) autocorrelation coefficient for the per-firing amplitude
    /// jitter. At 0.0 the per-cylinder draws are iid (pre-Phase 9
    /// behaviour); at 0.7 each cylinder's jitter drifts as a Markov
    /// chain so consecutive engine cycles are smoothly correlated
    /// rather than white — matching the half-order self-correlation
    /// of real COV(Pmax) measurements (Hassan 2017). Each cylinder
    /// owns its own AR(1) state, so the aggregate spectrum lights up
    /// at lag = `n_cyl` firings (one engine cycle).
    pub amp_jitter_ar1_coef: f32,

    // ---- Phase 9: final true-peak limiter ----
    /// Safety-net true-peak limiter threshold, in linear units applied
    /// *before* `output_gain`. The Phase 9 mix architecture sums both
    /// buses linearly and then multiplies by `output_gain`, so the
    /// effective hard ceiling is `output_gain · limiter_threshold`.
    /// 1.62 is chosen so a level-neutral mix (pre-Phase 9 peaks
    /// ≈ 1.6) passes cleanly while any runaway stacking above that
    /// is caught. Should only engage on the biggest transient stacks;
    /// normal idle / cruise should never touch the threshold.
    pub limiter_threshold: f32,
    /// Release time of the peak limiter (seconds). Attack is
    /// instantaneous (zero look-ahead, 0-sample attack) so the
    /// threshold is a hard guarantee. Release back to unity gain is
    /// exponential with this time constant.
    pub limiter_release_s: f32,

    /// Final output gain applied after the peak limiter.
    pub output_gain: f32,

    // ---- Phase 11: thermodynamic combustion simulation ----
    /// When true, the per-firing envelope `e_phase` is computed by
    /// the thermodynamic combustion simulation (`combustion::EngineSim`)
    /// instead of the Phase 7b closed-form pulse primitive.  Phase 7b
    /// remains as a CPU-budget fallback when this is false.
    pub use_combustion_sim: bool,

    /// Engine geometry for the combustion simulation.  Only used when
    /// `use_combustion_sim` is true.  When `None`, defaults are
    /// derived from `EngineConfig::i4_2l_na()`.
    pub combustion_config: Option<combustion::EngineConfig>,
}

impl IceConfig {
    /// Evenly-firing 4-cylinder NA preset (generic "hot hatch I4").
    pub fn i4_na() -> Self {
        Self {
            kind: PowertrainKind::Ice4Stroke,
            cylinders: 4,
            idle_rpm: 800.0,
            redline_rpm: 7000.0,
            // Phase 7d roll-off pass (displacement-perception fix):
            // steepened from ~3 dB/harmonic to ~6 dB/harmonic so the
            // main order carries more of the energy budget and the
            // upper tail drops out of the 800–2000 Hz motorcycle
            // support band at high rpm. Lee & Lee (JMST 2020) report
            // that "refined" sound quality correlates with SPL
            // concentration in the main order and low SPL elsewhere;
            // the previous 3 dB/harmonic curve left too much energy
            // in the 5th–10th orders, which at WOT / high rpm falls
            // squarely in the bike-characteristic 1–2 kHz band.
            harmonic_amplitudes: vec![0.46, 0.30, 0.20, 0.12, 0.08, 0.05, 0.03, 0.02, 0.012, 0.008],
            // Sub-integer orders fill the 30–350 Hz body region
            // between the integer firing harmonics. Phase 7d rebalance:
            // boost the 0.5 order (at idle this is 13 Hz, below the
            // audible floor but reinforces missing-fundamental rumble;
            // at 3000 rpm it is 50 Hz, directly in the booming band)
            // and trim the 3.5 order so upper half-orders do not bleed
            // into the motorcycle band at high rpm.
            // k = 0.5, 1.5, 2.5, 3.5 of f_fire.
            half_order_amplitudes: vec![0.12, 0.16, 0.10, 0.05],
            // Phase 10 modal harmonic bank — opt-in A/B. When enabled,
            // the integer harmonics are replaced by a parallel
            // bandpass bank excited by the firing Dirac. Amplitudes
            // mirror `harmonic_amplitudes` so the A/B isolates
            // synthesis method from spectral balance. Step A
            // retuning: initial Q = 22 → 5 across k = 1..10 rang
            // like a tuned cavity / pipe organ (long pure ring at
            // high RPM = "square-wave / Famicom" residue) and kept
            // the Dirac peak response (`α / a0 ≈ α ∝ 1/Q`) so small
            // that per-firing transients disappeared ("迫力" loss).
            // Dropping into the physical structural range (Q ≈ 6 →
            // 2.5) restores impulsive peaks via the α ∝ 1/Q scaling
            // and kills the pure-tone ring; `modal_harmonic_bank_gain`
            // is raised from 0.55 to 3.5 to compensate the smaller
            // sustained ringback while staying inside the
            // continuous-bus tanh headroom.
            use_modal_harmonic_bank: false,
            modal_harmonic_amplitudes: vec![
                0.46, 0.30, 0.20, 0.12, 0.08, 0.05, 0.03, 0.02, 0.012, 0.008,
            ],
            modal_harmonic_qs: vec![6.0, 5.0, 4.5, 4.0, 3.5, 3.0, 3.0, 2.5, 2.5, 2.5],
            modal_harmonic_bank_gain: 3.5,
            // Phase 10 Step C correction: detune was originally
            // introduced under the (wrong) assumption that moving a
            // bandpass centre off `k · f_fire` would shift the
            // output peak off the integer grid. With a quasi-
            // periodic Dirac train at the filter's input the
            // output has energy only at the firing harmonics
            // regardless of the filter centre — detune simply
            // attenuates the integer peak without creating a new
            // non-integer one. The field is kept as a chromatic
            // tuning knob (a per-mode attenuation curve) and
            // shares machinery with the wobble LFO, but defaults
            // to all-zero so it has no effect until a preset opts
            // in.
            modal_harmonic_detune: vec![0.0; 10],
            // Slow FM wobble at 1.3 Hz, ±0.5 %. Inaudible as pitch
            // drift on a sustained tone but audible as a continuous
            // spectral "breathing" — the harmonics never sit still,
            // which is the single biggest perceptual cue that
            // separates "real structural mode" from "clean synth".
            modal_harmonic_wobble_depth: 0.005,
            modal_harmonic_wobble_rate_hz: 1.3,
            // Off-throttle stays audible at ~45% of WOT level. The
            // old `brightness_floor` is gone — spectral tilt now
            // comes from `pulse_lambda_*` below, which is the
            // physically-grounded way to express it.
            harmonic_level_floor: 0.45,
            // CCV anchor: gasoline engines typically show 1–3% COV of
            // IMEP; a ±2.5% frequency and ±6% amplitude jitter lands
            // firmly in the audible-roughness range without blurring
            // the firing pitch. Phase 10 Step C raised from ±1.2 %
            // to widen the spectral smearing around each integer
            // harmonic: with a quasi-periodic Dirac train the output
            // of a fixed-frequency bandpass sits at `k·f_fire`
            // regardless of the filter centre, but jittering the
            // firing interval turns the comb-shaped spectrum into
            // a smeared comb whose peaks spread ±jitter·f around
            // each integer. This is the only physical lever that
            // breaks the "integer harmonics in a perfect line"
            // perceptual signature of the modal bank.
            freq_jitter_depth: 0.025,
            amp_jitter_depth: 0.06,
            // ±3% persistent cylinder-to-cylinder bias lines up with
            // typical production I4 injector flow / compression ratio
            // tolerances and gives the "loping idle" sub-harmonic at
            // f_fire / 4 = rpm / 120 Hz — ~6.7 Hz at 800 rpm, clearly
            // audible as an AM-style slow modulation.
            cyl_bias_depth: 0.03,
            // Pressure-release pulse primitive. At idle the pulse is
            // soft (slow attack, slower decay, rounder onset, duller
            // spectrum); at WOT it hardens into a fast crack with a
            // longer reverberating tail and more upper-harmonic
            // content. Values follow the anchors in Dörfler et al.
            // (PTR, arXiv:2603.09391) table of learned parameters
            // for naturally-aspirated four-strokes.
            //
            // Quick check at α=4, β=2 (idle): E peaks at φ ≈ ln(3)/4
            // ≈ 0.27 rad with E ≈ 0.38. At α=7, β=1.2 (WOT): peaks
            // at φ ≈ 0.28 rad with E ≈ 0.61 — a natural ~1.6× peak
            // lift from load alone, on top of the `harmonic_level_
            // floor`→1.0 level ramp above.
            pulse_alpha_idle: 4.0,
            // Phase 7f (modern DI character): bumped 5.5 → 6.5 to
            // sharpen the WOT leading edge back toward a modern
            // high-compression direct-injection pressure-rise rate.
            // Phase 7d had dropped α from the original 7.0 to 5.5
            // to kill the motorcycle "crack"; that worked but the
            // result read as "昔の 2L NA 直 4" — old port-injected
            // softer combustion. Modern 2 L DI NA (Mazda Skyactiv-G,
            // Toyota Dynamic Force, VW FSI) have a ~1 bar/°CA
            // faster pressure rise thanks to stratified spray +
            // 11–13:1 compression, which translates to a noticeably
            // sharper acoustic attack. α = 6.5 gives a ~0.66 ms
            // rise time at redline (vs 0.78 ms at 5.5, 0.61 ms at
            // the original 7.0) — splitting the difference so the
            // motorcycle-band hard transient is still tamed but
            // the engine no longer sounds lazy at WOT.
            pulse_alpha_wot: 6.5,
            pulse_beta_idle: 2.0,
            pulse_beta_wot: 1.2,
            // Phase-bend ν < 1 compresses the early part of φ so
            // the sines' effective frequency is higher near t=0.
            // ν = 0.70 at idle → the first 25% of the cycle is
            // mapped to ~35% of `φ_mod`; ν = 0.55 at WOT pushes
            // that to ~46%, which is what gives the "hard leading
            // edge" perceptual cue of a heavily-loaded combustion.
            pulse_nu_idle: 0.70,
            pulse_nu_wot: 0.55,
            // Phase 7d retune: pulse_lambda_wot raised from 0.15 to
            // 0.20 so the upper-harmonic lift at WOT is less aggressive.
            // At λ = 0.20, q = exp(-0.10) ≈ 0.905 and the k=10 harmonic
            // keeps 37% vs the old 47% — removing ~2 dB from the top
            // octave at WOT, which is exactly where high-rpm content
            // was bleeding into the bike-characteristic 1–2 kHz band.
            // Idle λ unchanged at 0.25 because off-throttle spectrum
            // was already dark enough.
            pulse_lambda_idle: 0.25,
            pulse_lambda_wot: 0.20,

            // T3 §6.1/§6.2 roughness-floor / β-scale defaults. Disabled
            // by default (`false`) — measured counterproductive, see
            // the doc comment on `use_roughness_pulse_floor` and
            // `docs/investigations/engine-order-am-roughness-t3.md` §8.
            // The gate band (42–50 Hz rising, 110–150 Hz falling)
            // covers I4 1260–4500 rpm, bracketing the measured
            // roughness peak at 1500–2000 rpm (f_fire 50–66.7 Hz) while
            // leaving idle (800 rpm, 26.7 Hz) and WOT (6500 rpm,
            // 216.7 Hz) at `w = 0`. These band-edge values are kept so
            // the refuted leg remains reproducible via `--pulse-floor`.
            use_roughness_pulse_floor: false,
            pulse_floor_max: 0.15,
            pulse_floor_lo_start_hz: 42.0,
            pulse_floor_lo_full_hz: 50.0,
            pulse_floor_hi_full_hz: 110.0,
            pulse_floor_hi_end_hz: 150.0,
            pulse_beta_rough_scale: 0.6,
            // T3-c §9: off by default. `use_roughness_pulse_floor`
            // above was refuted by measurement (§8); Schroeder phase
            // is the follow-up mechanism (§9) and ships disabled
            // until its own A/B measurement picks a sign — see
            // `docs/investigations/engine-order-am-roughness-t3.md`.
            harmonic_phase_mode: HarmonicPhaseMode::Off,
            // Phase 7d (displacement-perception fix): lowered from
            // 117 Hz to 50 Hz. A 117 Hz fundamental implies a pipe
            // of ~1.5 m length at ~350 m/s, which is a motorcycle
            // muffler — passenger-car exhaust systems have an
            // effective run of 3–5 m from header to tailpipe,
            // yielding a fundamental in the 35–60 Hz band. Lowering
            // the comb fundamental shifts the resonant peak row to
            // 50/100/150/200/250/300 Hz, which (a) lands directly in
            // the "car-characteristic 100–400 Hz peak band" reported
            // by engine-noise FFT studies, and (b) reinforces the
            // 25–63 Hz booming band identified by Braasch & Fels
            // (Applied Acoustics 2022) as the strongest contributor
            // to cabin rumble perception. See
            // `engine-sound-displacement-perception.md` for the full
            // literature pass.
            exhaust_fundamental_hz: 50.0,
            // Phase 7e: feedback raised 0.50 → 0.62. At a 50 Hz
            // comb the delay line is ~960 samples at 48 kHz;
            // feedback 0.62 gives a peak Q ≈ 1/(1-0.62) ≈ 2.63
            // (vs 2.0 before) and a ring time of roughly 50 ms —
            // matching the cavity depth of a real muffler +
            // tailpipe section. The extra resonance is what gives
            // the low comb peaks (50/100/150/200 Hz) enough
            // sustain to bridge consecutive firings; at the old
            // 0.50 setting the peaks decayed between cycles and
            // the exhaust sounded "clean" but "lightweight".
            exhaust_feedback: 0.62,
            // Phase 7d: exhaust formants also moved lower to track
            // the new comb fundamental. Old centres 180/340/700 Hz
            // were tuned for a 117 Hz comb; with the comb at 50 Hz
            // those formants no longer line up with harmonic peaks
            // and leave a "hollow" gap. New 110/240/520 Hz place a
            // formant near each of the first three comb peaks
            // (50/100/150/200 → weighted toward 100/200 + body
            // cavity region) and keep the top formant in the
            // "chest" band rather than the "throat" band. Q values
            // kept conservative (2.5/2.0/1.5) so ring time stays
            // short enough not to beat with the sweeping stack.
            exhaust_formants: vec![(110.0, 2.5, 0.35), (240.0, 2.0, 0.22), (520.0, 1.5, 0.12)],
            exhaust_wet: 0.65,
            // Intake — pink-noise LP that swells with RPM and load.
            intake_cutoff_hz: 900.0,
            intake_q: 1.4,
            intake_mix: 0.22,
            // Mechanical — Phase 8c: HP(500 Hz) → LP(5 kHz) cascade
            // at Butterworth Q, replacing the Phase 7 HP-only-at-
            // 3500 Hz design. The old HPF cut off every band where
            // literature places valvetrain (500–800 Hz), oil-pan
            // radiation (800–1200 Hz), combustion-noise upper edge
            // (1–2 kHz) and chain-cover radiation (~3200 Hz). Mix
            // raised 0.10 → 0.15 per investigation doc Change 4.
            mech_bp_low_hz: 500.0,
            mech_bp_high_hz: 5000.0,
            mech_mix: 0.15,
            // Phase 7d (displacement-perception fix): combustion "roar"
            // centre lowered from 1200 Hz to 700 Hz. The 800–2000 Hz
            // band is Ming et al.'s "motorcycle exhaust characteristic"
            // band, and 1200 Hz sits right in the middle of it; the
            // Dupré et al. Acta Acustica 2023 EV auralisation paper
            // places the car combustion-roar peak in the 400–1000 Hz
            // band, which is where 700 Hz lands. Mix also trimmed
            // 0.22 → 0.18 to yield headroom for the new body
            // resonator without overshooting the tanh ceiling.
            combustion_noise_center_hz: 700.0,
            combustion_noise_q: 0.7,
            combustion_noise_mix: 0.18,
            // Attack shortened 35 → 25 ms so a tip-in still feels
            // immediate even with the lower-frequency combustion
            // voice — compensates for the perceptual "slowness"
            // that a pure band shift to 700 Hz would introduce.
            combustion_attack_s: 0.025,
            combustion_release_s: 0.28,
            // Phase 7d: pulse burst centre lowered from 1500 Hz to
            // 900 Hz and mix from 0.35 to 0.22. 1500 Hz was the
            // dominant "motorcycle crack" band (Ming 2014, Sound
            // Quality Improvement of Motorcycle Exhaust Noise); it
            // was also the loudest single voice in the mix. 900 Hz
            // moves the per-firing impulsive content out of the
            // motorcycle support band and into the car
            // "combustion blowdown" region, and the reduced mix
            // lets the new body resonator (25–63 Hz booming) carry
            // the "bigness" cue instead of the upper-mid crack
            // carrying the sportiness cue.
            pulse_burst_center_hz: 900.0,
            pulse_burst_q: 1.6,
            // Phase 7f: tightened 1.5 ms → 0.8 ms. A longer burst
            // tail smears consecutive firings together, which reads
            // as "soft" / "old" blowdown character; modern DI
            // engines radiate a much tighter per-firing pop because
            // the exhaust valve opens later (after the Atkinson-ish
            // late intake close) and the blowdown gradient is
            // steeper. τ = 0.8 ms is short enough that at redline
            // (firing period 4.3 ms at 7000 rpm) each burst is
            // cleanly distinct from the next, giving a crisper
            // "articulation" per firing.
            pulse_burst_tau_s: 0.0008,
            pulse_burst_mix: 0.22,
            // Phase 7f modern DI injector click. 3500 Hz is the
            // mean structural-radiation peak reported for common
            // GDI solenoid injectors (Mazda, Bosch HDEV-series,
            // Continental DI3); Q = 4.5 gives a "pitched" rather
            // than "clattery" character, matching the distinctive
            // perceived timbre of a modern 2 L DI at idle. τ =
            // 0.5 ms is short enough that at redline (firing
            // period 4.3 ms) each click is isolated from the next;
            // at idle (firing interval 37 ms) the click is heard
            // as a discrete event per cylinder, which is the
            // "カチカチ" cue a modern DI produces with the hood
            // open. Mix = 0.14 is conservative — audible as
            // character without being the loudest voice in the
            // stack. Load-scaled and DFCO-gated inside tick().
            injector_click_center_hz: 3500.0,
            injector_click_q: 4.5,
            injector_click_tau_s: 0.0005,
            injector_click_mix: 0.14,
            // Phase 7e: asymmetry bumped 0.15 → 0.25. Even-order
            // tanh distortion adds 2 f / 4 f / 6 f content that is
            // psychoacoustically "warm" / "chesty" — the same
            // mechanism tube amps exploit to sound "euphonic"
            // (Sound on Sound psychoacoustic enhancers primer).
            // At 0.15 the effect was subtle; 0.25 pushes it into
            // "audibly adds body" without going into overt growl
            // territory (which starts ~0.35). Combined with the
            // body bank above, this is the direct "chest" /
            // "weight" lift the 2 L heft pass targets.
            waveshaper_asymmetry: 0.25,
            // W2 default: off. Every existing preset / test keeps the
            // pre-W2 direct (non-oversampled) waveshaper behaviour
            // unless explicitly opted in via CLI.
            waveshaper_oversample_4x: false,
            // DFCO engages above ~45% of redline (3150 rpm for this
            // preset). Below that threshold a throttle lift is more
            // likely to be parking or gentle rolling than an
            // overrun event, so we suppress the cue.
            dfco_rpm_threshold_norm: 0.45,
            // Revised after audio A/B: the original 0.20 anchor was
            // too aggressive. Physically the DFCO harmonic-stack
            // residue is ~30–40% of WOT (exhaust blowdown from
            // compressed air + structure-borne vibration at the
            // firing rate), and perceptually the removal of
            // combustion masking lets intake and mechanical
            // content come forward — so the audible level of
            // everything *else* also rises relative to WOT. 0.50
            // keeps the character clearly different while
            // avoiding the "engine almost stopped" feel.
            dfco_harmonic_scale: 0.50,
            // Phase 7e multi-mode body resonance bank (2L heft pass).
            // Phase 7d used a single 55 Hz Q=7 peak, which produced
            // a narrow tonal "hum" rather than the broadband "full
            // cabin of bass" a 2 L passenger car actually radiates.
            // The bank below places three structural modes:
            //
            //   - 45 Hz Q=3.5 — main boom mode in the 25–63 Hz band
            //     Braasch & Fels (2022) identify as the dominant
            //     cabin rumble contributor; lower Q than Phase 7d
            //     broadens the peak so it is heard as "boom" not
            //     "hum".
            //   - 80 Hz Q=3.5 — low-mid structural mode that fills
            //     the gap between the 45 Hz boom and the first
            //     exhaust comb peak at 100 Hz. This is the band
            //     that makes a 2 L I4 feel "settled" at idle as
            //     opposed to "chuggy" like a 1 L three-cylinder.
            //   - 140 Hz Q=3.0 — mid-bass "growl" mode covering
            //     the 100–300 Hz underbody / floor-panel pressure
            //     pulsation band (Dupré Acta Acustica 2023;
            //     underbody aerodynamics review MDPI Biomimetics
            //     2024). Without this, the 700 Hz combustion-roar
            //     voice sits on an empty mid-bass and the engine
            //     sounds "thin between the boom and the roar".
            //
            // Mixes (0.40 / 0.30 / 0.22) are split so the total
            // is slightly *higher* than the Phase 7d single mode
            // (0.55) to push more low-frequency weight into the
            // signal, while each individual bandpass stays
            // conservative enough to keep the pre-tanh budget
            // under control.
            // Phase 8a widened bank — literature-grounded mid + high
            // structural tier. 3 existing cabin-boom modes + 8 new
            // mid/high-band modes. See
            // `docs/investigations/engine-sound-metallic-impulse-response.md`
            // for the citations behind each frequency. The eight new
            // modes cover the 200–4500 Hz range where real ICE
            // structural radiation (oil pan, valve cover, chain
            // cover, piston-slap block modes) dominates airborne
            // noise, which the Phase 7d/7e cabin-boom tier alone did
            // not touch. The total Σ mix ≈1.63 is renormalised at the
            // summing site by the new `body_bank_gain` scalar so the
            // pre-tanh budget stays intact.
            body_resonances: vec![
                // Phase 9 sub-booming tier (Shin & Ih 2009
                // subjective-booming r = 0.926 correlation with
                // 25–63 Hz energy; Braasch & Fels Applied Acoustics
                // 2022 dominant cabin-rumble band). The 45 Hz
                // resonator cannot reach the I4 idle firing
                // fundamental (26.7 Hz at 800 rpm) — its passband
                // starts ≈33 Hz even at Q = 3.5. A Q = 5 mode at
                // 30 Hz covers 27–33 Hz, placing the idle firing
                // fundamental inside the resonant region so the
                // "belly-hit" of each firing at idle finally sees a
                // matching structural mode. See
                // `docs/investigations/engine-sound-visceral-heft-crest-factor.md`
                // section "Hypothesis C".
                (30.0, 5.0, 0.28),
                // Existing cabin-boom tier — Shin *Applied Acoustics*
                // 2009, Phase 7d/7e.
                (45.0, 3.5, 0.40),
                // Phase 9 cabin (1,0,0) longitudinal mode at 68 Hz
                // Q = 8. A typical passenger-car cabin has its
                // first-order longitudinal acoustic mode near c/2L
                // ≈ 340/2/2.5 = 68 Hz (Genuit 2009; Dupré 2023). On
                // an I4 this lights up at 2040 rpm firing
                // fundamental (68 × 30 = 2040 rpm cruising), giving
                // the cabin-pressurisation booming peak drivers feel
                // in that rpm band. Narrow peak so it does not
                // smear the 45 / 80 Hz cabin modes.
                (68.0, 8.0, 0.14),
                (80.0, 3.5, 0.30),
                (140.0, 3.0, 0.22),
                // Phase 8a mid-band tier — Dupré et al. *Acta
                // Acustica* 2023 "naturalness formants" 200/400/550/
                // 750 Hz, with 550 / 750 Hz also confirmed by Xu et
                // al. *ASME JEGTP* 2016 as the 500–800 Hz valvetrain
                // 1/3-octave peak. Phase 10 Step C lowered Q from
                // 6–8 to 4–5 so each bandpass's `BW ≈ f / Q`
                // widens by ~50 %, letting the pink-noise bed pump
                // broader non-integer energy into each mode and
                // taking the "pure tone ring" off the high end
                // that contributed to the square-wave perception.
                // Mix values bumped to keep the mid-band tier
                // audible against the boosted pink excitation.
                (200.0, 4.0, 0.14),
                (400.0, 4.5, 0.14),
                (550.0, 4.5, 0.14),
                (750.0, 5.0, 0.16),
                // Phase 8a high-band tier — dominant structural
                // radiators. 1050 Hz is Wang et al. 2015 oil-pan
                // mode 2; 2300 Hz is the Chen & Randall piston-slap
                // lower edge; 3200 Hz is Carlucci et al. *Applied
                // Sciences* 2017 chain-cover dominant radiation
                // peak; 4500 Hz is Fan et al. *Sensors* 2024 IMF3.
                // Step C same Q reduction — measured structural Q
                // on metal covers / pans lives in the 3–8 range;
                // 8–10 was over-tuned toward a "clean metal ping".
                (1050.0, 5.0, 0.12),
                (2300.0, 5.0, 0.08),
                (3200.0, 6.0, 0.10),
                (4500.0, 5.0, 0.06),
            ],
            // Phase 7e sustained "ground" bed. Feeding a small
            // pink-noise component into the body bank in addition
            // to the per-firing envelope makes the resonators
            // ring continuously rather than only ticking on each
            // firing. Without this the body bank produces a
            // series of decaying impulses between which the low
            // end goes silent, which is exactly what the user
            // described as "sound feels light".
            //
            // Phase 10 Step C raised from 0.06 to 0.18. The Dirac
            // train that drives the modal harmonic bank only
            // populates `k · f_fire` spectral positions; the
            // continuous pink-noise bed is the sole mechanism
            // that feeds non-integer energy into the mid/high-band
            // body modes (200–4500 Hz). Tripling it lets those
            // structural modes carry audible broadband content,
            // which overlays the clean integer harmonic stack
            // with the "ガラガラ" structural character that
            // reads as "real engine" instead of "synthetic
            // harmonic".
            body_pink_excite_mix: 0.18,
            // Phase 8a: single gain-stage for the widened 11-mode
            // body bank. 0.55 × Σmix(1.63) ≈ 0.90, matching the
            // pre-Phase-8 summed mix of 0.92 so the body path is
            // level-neutral at the sum site.
            body_bank_gain: 0.55,
            // Crackle voice tuned for a "lean pop" character: BP
            // centred at 2.5 kHz where unburned-fuel deflagration
            // in the exhaust has its spectral peak, Q=2.5 for a
            // tonal "pock" rather than a broad whoosh, τ=2 ms so
            // each pop is clearly discrete, ~12 pops/s on average
            // for a noticeably "burbly" DFCO that still lets the
            // listener track individual events.
            crackle_center_hz: 2500.0,
            crackle_q: 2.5,
            crackle_tau_s: 0.002,
            crackle_rate_hz: 12.0,
            crackle_level: 0.35,
            // Phase 9 macro modulation defaults. All three terms live
            // in Zwicker's fluctuation-strength band; the per-firing
            // jitter above sits in the roughness band and cannot
            // substitute for them.
            //
            // Phase 9 (revised) reductions: user feedback after the
            // first land was that the amplitude of both LFOs was
            // too large. Reduced `idle_hunt_depth` 0.025 → 0.015
            // (±1.5 % rpm) and `slow_am_depth` 0.22 → 0.13 (modulation
            // index m = 0.13, still above the Ajovalasit perceptual
            // threshold of 0.2... wait, 0.13 sits *below* the classic
            // 0.2 threshold — but that threshold is for a *pure* AM
            // signal on a sustained tone; our continuous bus already
            // carries per-firing roughness and noise, so the
            // psychoacoustic masking raises the effective detection
            // threshold. 0.13 is audible as subtle "breathing" at
            // idle without being the dominant character cue.
            //
            // Both depths are additionally multiplied by the idle-mod
            // gate in `tick()`, so the *effective* depth is zero
            // outside a stable idle state even when these values are
            // nonzero.
            idle_hunt_hz: 0.7,
            idle_hunt_depth: 0.015,
            slow_am_hz: 2.5,
            slow_am_depth: 0.13,
            amp_jitter_ar1_coef: 0.65,
            // Phase 9 limiter. Threshold is sized so the existing
            // pre-output-gain peak budget (continuous bus peak ≈ 1.6
            // at WOT + transient bus peak ≈ 0.5) almost never
            // triggers it — the limiter's job is to catch stacking
            // runaways, not to shape the sound. 50 ms release is
            // long enough to be audibly "transparent" on the
            // occasional transient without pumping.
            limiter_threshold: 1.62,
            limiter_release_s: 0.050,
            // Phase 9: tanh removed from the hot path, so the ceiling
            // is now `output_gain · limiter_threshold` = 0.891 at
            // default values (≈ −1 dBFS). Output gain itself is
            // kept at 0.55 so the Phase 8 RMS is unchanged — the
            // audible change is entirely in the peak-to-RMS ratio
            // (crest factor) not in the RMS level.
            output_gain: 0.55,
            // Phase 11: combustion simulation off by default (A/B toggle).
            use_combustion_sim: false,
            combustion_config: None,
        }
    }
}
