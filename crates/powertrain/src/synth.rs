//! Real-time ICE additive synthesizer.
//!
//! Everything that used to live next to `IceConfig` in `lib.rs` —
//! per-cylinder state arrays, voice-specific filter instances, the
//! DFCO / idle-gate / macro-modulation detectors, and the 600-line
//! `tick()` hot path — moved here unchanged. The split is physical
//! only; every numerical behaviour is identical to the pre-refactor
//! code.

use std::f32::consts::TAU;

use crate::config::{HarmonicPhaseMode, IceConfig, MAX_CYLINDERS};
use crate::dsp::{
    asymmetric_tanh, AttackReleaseEnv, Biquad, FeedbackComb, Oversampler4x, PeakLimiter, PinkNoise,
    XorShift32,
};

/// Tap count for each of the four half-band stages inside
/// `waveshaper_os`. 31 taps gives ample stopband margin for a 4x
/// oversampler at a modest CPU cost — see the W2 report in
/// `docs/investigations/noise-graininess-work-items.md` for the
/// measured per-sample cost.
const WAVESHAPER_OS_TAPS: usize = 31;

/// Pulse-train-driven ICE additive synthesizer with exhaust, intake,
/// mechanical, and load-tracked combustion noise voices.
///
/// Phase 7a: per-cylinder firing envelopes, pulse bursts, jitter RNGs,
/// and persistent amplitude bias. A single firing phase still drives
/// the integer-harmonic stack (keeping harmonics at `k × f_fire`), but
/// it is gated by *whichever cylinder is currently in its firing
/// window* — so adjacent firings pull amplitude/frequency perturbation
/// from independent streams, and the sum of per-cylinder pulse-burst
/// envelopes lets adjacent bursts overlap instead of stomping.
pub struct IceAdditiveSynth {
    cfg: IceConfig,
    inv_sample_rate: f32,

    firing_phase: f32,
    total_firings: u64,
    /// Number of cylinders in use, cached from `cfg.cylinders`. All
    /// per-cylinder arrays are indexed `0..n_cyl`.
    pub(crate) n_cyl: usize,

    // ---- Phase 7a: per-cylinder state ---------------------------
    // Indexed in firing order (cyl 0 is the first to fire from a
    // fresh state). Every array slot `0..n_cyl` is live; slots
    // `n_cyl..MAX_CYLINDERS` hold benign default values and are
    // never read inside `tick`.
    //
    // Per-cycle jitter — resampled when each cylinder's firing phase
    // wraps, held constant until that cylinder fires again. The
    // harmonic stack reads the *currently firing* cylinder's mults so
    // successive firings in the same engine cycle draw from
    // independent jitter streams.
    cyl_freq_mult: [f32; MAX_CYLINDERS],
    cyl_amp_mult: [f32; MAX_CYLINDERS],
    // Per-firing pulse-burst envelope for each cylinder, re-armed to
    // `cyl_bias[i]` when that cylinder fires. All cylinders' bursts
    // are summed into the burst voice so adjacent-cylinder bursts can
    // overlap the way real exhaust-port blowdowns do.
    cyl_pulse_env: [f32; MAX_CYLINDERS],
    // Persistent cylinder-to-cylinder amplitude bias, drawn once at
    // `new()` time from `cfg.cyl_bias_depth`. Typically `1 ± 0.03`
    // per cylinder. Phase 7b applies this directly to the pulse
    // primitive output rather than through a re-arm peak, since the
    // pulse envelope is now a closed-form function of the firing
    // phase instead of a decay-IIR state.
    cyl_bias: [f32; MAX_CYLINDERS],
    // Independent jitter RNG per cylinder so successive firings'
    // jitter is decorrelated.
    cyl_rng: [XorShift32; MAX_CYLINDERS],

    // ---- Phase 9: per-cylinder AR(1) amplitude jitter state ----
    // One Markov state per cylinder. Evolves as
    //   `s[n] = ρ·s[n−1] + √(1−ρ²)·ε[n]`   ε ~ U[−1, 1]
    // at every firing of that cylinder, so consecutive engine cycles
    // are smoothly correlated instead of iid-white. The aggregate
    // multi-cylinder spectrum lights up at lag = n_cyl, which is the
    // half-order autocorrelation signature Hassan 2017 reports for
    // SI COV(Pmax) measurements.
    cyl_amp_ar1_state: [f32; MAX_CYLINDERS],

    // Sub-integer-order phase accumulator running at `f_fire / 2`.
    // Driving the half-order bank from its own accumulator (rather
    // than reusing `firing_phase * 0.5`) is necessary because a
    // rectified half-sine would have the wrong spectrum.
    half_phase: f32,

    /// Precomputed normalization constant for the Phase 7b
    /// pressure-release envelope. Chosen at `new()` time so that
    /// `E(φ_peak) * pulse_norm = 2.0` with the idle `(α, β)` pair —
    /// matches Phase 7a's `firing_env_peak = 2.0` anchor, keeping
    /// the internal pre-`tanh` amplitude budget consistent across
    /// the refactor. At WOT, α/β give a larger peak, which naturally
    /// lifts the output on throttle without extra tuning.
    pulse_norm: f32,

    /// T3 §6.1 cached analytic peak of the pressure-release envelope
    /// `E(φ) = (1 - exp(-α·φ))·exp(-β·φ)` for the *current*
    /// load-interpolated (and possibly β-scaled) `(α, β)` pair.
    /// Recomputed at control rate (`PULSE_FLOOR_CTRL_DIV`) inside
    /// `tick()`, not per-sample — it costs a `ln` plus two `exp`.
    /// Referencing the *current* pulse's own peak (rather than the
    /// idle peak baked into `pulse_norm`) is what makes
    /// `pulse_floor_max` mean "fraction of this pulse's own peak".
    /// **The `m = (1-floor)/(1+floor)` modulation-depth model in
    /// earlier revisions of this comment does not hold for this
    /// architecture** — MOSQITO measurement
    /// (`docs/investigations/engine-order-am-roughness-t3.md` §8)
    /// found the floor *raises* roughness (2.9811 → 3.1905 asper at
    /// cruise100) instead of lowering it, and the floor=1.0 decisive
    /// test (envelope contributes nothing) gives the worst roughness
    /// of any configuration measured (4.5067 asper). What `floor`
    /// actually does: it blends a constant (`pulse_peak_cached`) into
    /// `E(φ)`, but that constant only ever multiplies
    /// `Σₖ aₖ·qᵏ·sin(k·φ_mod)`, whose harmonics are all phase-locked
    /// to the same firing phase `φ`. That sum is itself a bandlimited
    /// pulse train, so blending in more of `E`'s own peak does not add
    /// an unmodulated carrier to dilute the modulation index — it adds
    /// more phase-locked impulsive energy and raises RMS/level instead.
    /// This field and the whole `use_roughness_pulse_floor` mechanism
    /// are kept as a measured, reproducible A/B leg (default off); see
    /// `use_roughness_pulse_floor` in `config.rs` for the numbers.
    /// Initialised in `new()` to the idle-(α,β) peak so the very first
    /// gated sample (before the first control-rate update) is already
    /// sane.
    pulse_peak_cached: f32,
    /// Control-rate divider counter for `pulse_peak_cached`, mirrors
    /// `modal_ctrl_tick` / `MODAL_HARMONIC_CTRL_DIV`.
    pulse_floor_ctrl_tick: u32,

    /// T3-c (`docs/investigations/engine-order-am-roughness-t3.md`
    /// §9): precomputed Schroeder phase offsets θ_k, one per entry of
    /// `cfg.harmonic_amplitudes`. **Empty** when
    /// `harmonic_phase_mode == Off`, which is what the hot loop
    /// branches on — an empty vec makes the legacy arm bit-exact
    /// rather than merely numerically equal (adding `+ 0.0` inside
    /// the sine argument would still be a different float
    /// expression).
    harmonic_phase_offsets: Vec<f32>,

    pulse_burst_decay_coef: f32,
    pulse_burst_rng: XorShift32,
    pulse_burst_bp: Biquad,

    // ---- Phase 7f: injector click voice state ----
    // Scalar per-firing envelope is adequate: at redline 7000 rpm
    // the I4 firing period is 4.3 ms and `injector_click_tau_s =
    // 0.5 ms` decays to <1% inside 2.5 ms, so successive firings
    // never overlap. No per-cylinder array needed.
    injector_click_env: f32,
    injector_click_decay_coef: f32,
    injector_click_bp: Biquad,
    injector_click_rng: XorShift32,

    exhaust_comb: FeedbackComb,
    exhaust_formants: Vec<Biquad>,

    // Phase 7d/7e: structure-borne body resonator bank. Each entry
    // is a 0 dB-peak bandpass tuned to one cabin / chassis / floor
    // structural mode. The bank is fed by the Phase 7b pressure-
    // release envelope at each firing *and* by a small pink-noise
    // "ground" bed (Phase 7e) so the resonances ring continuously
    // rather than only ticking per firing — this sustained bed is
    // the difference between "light" and "heavy" perception in the
    // sub-200 Hz region.
    body_resonators: Vec<Biquad>,
    body_pink: PinkNoise,

    // Phase 10 modal harmonic bank. Parallel bandpass bank excited
    // by the same per-firing Dirac that drives the body bank, used
    // in place of the continuous sine stack when
    // `cfg.use_modal_harmonic_bank` is set. Centre frequencies are
    // updated at control rate (~500 Hz) to track `f_fire`; state
    // (delay line) is preserved across updates so the filters ring
    // across RPM changes without glitches.
    modal_harmonic_bank: Vec<Biquad>,
    modal_ctrl_tick: u32,
    // Phase 10 Step B: slow FM wobble LFO. Phase accumulator
    // advanced at control rate (matching the retune cadence) so
    // the per-mode sinusoidal offset is coherent across all
    // biquads within one update batch. Kept in radians.
    modal_wobble_phase: f32,

    intake_pink: PinkNoise,
    intake_lpf: Biquad,

    mech_rng: XorShift32,
    mech_hpf: Biquad,
    mech_lpf: Biquad,

    combustion_rng: XorShift32,
    combustion_bp: Biquad,
    combustion_env: AttackReleaseEnv,

    // ---- Phase 7c: DFCO / overrun state ------------------------
    /// One-pole smoothed recent-load follower used as the "recent
    /// throttle history" signal for the DFCO detector.
    load_smooth: f32,
    /// Per-sample IIR coefficient for `load_smooth`.
    load_smooth_alpha: f32,
    /// DFCO crossfade in `[0.0, 1.0]`: 0 = fully normal combustion,
    /// 1 = fully in DFCO. Tracks a step function toward 1 while
    /// `in_dfco` and toward 0 otherwise. Used as the blend weight
    /// in a linear crossfade between the Phase 7b load-aware level
    /// and the DFCO target level, so the two attenuation
    /// mechanisms do not stack multiplicatively — an earlier bug
    /// that dropped overrun audio to ~9% of WOT instead of the
    /// intended `dfco_harmonic_scale`.
    dfco_crossfade: f32,
    /// Per-sample IIR coefficient for `dfco_crossfade`.
    dfco_crossfade_alpha: f32,
    /// Current DFCO state, cached across the sample callback so that
    /// tests and diagnostics can inspect it. Also the gate for the
    /// crackle Poisson trigger.
    pub(crate) in_dfco: bool,
    /// Pre-computed Poisson divisor for the crackle trigger:
    /// `(sample_rate / crackle_rate_hz) as u32`. Each sample the
    /// crackle RNG picks a 32-bit word; if `word % crackle_divisor
    /// == 0` a new pop is armed.
    crackle_divisor: u32,
    /// Decay coefficient for the crackle pop envelope.
    crackle_decay_coef: f32,
    /// Current crackle envelope state. Re-armed to 1.0 on each
    /// Poisson trigger, decays toward 0 with `crackle_decay_coef`.
    crackle_env: f32,
    /// Bandpass centred on `cfg.crackle_center_hz`.
    crackle_bp: Biquad,
    /// RNG shared between the Poisson trigger and the crackle BP
    /// input noise. Splitting them is unnecessary — the two uses
    /// are decorrelated by the filter dynamics and the modulo.
    crackle_rng: XorShift32,

    // ---- Phase 9: macro-modulation LFO phases ----
    /// Phase accumulator (rad) for the idle-hunting LFO that wobbles
    /// `f_fire` slowly at `cfg.idle_hunt_hz`.
    idle_hunt_phase: f32,
    /// Phase accumulator (rad) for the slow-AM LFO that multiplies
    /// the continuous (tonal + noise) bus at `cfg.slow_am_hz`.
    slow_am_phase: f32,
    /// Phase accumulators for the two meta-LFOs that wobble the
    /// effective *rate* of both main macro-LFOs. Running at an
    /// irrational ratio (0.17 / 0.29 Hz) so the sum never settles
    /// into a recognisable period.
    rate_wobble_phase_a: f32,
    rate_wobble_phase_b: f32,

    // ---- Phase 9 (revised): idle-only macro modulation gate ----
    /// Smoothed rpm baseline used to detect "stable idle".
    rpm_smooth: f32,
    /// Smoothed `|rpm − rpm_smooth|`: how much rpm is moving right
    /// now relative to its own trend.
    rpm_dev_smooth: f32,
    /// Running count (seconds) of how long the idle conditions
    /// have held continuously. Resets instantly to zero when any
    /// condition is violated.
    idle_stable_timer_s: f32,
    /// Idle-mod crossfade `[0.0, 1.0]`. Scales both
    /// `cfg.idle_hunt_depth` and `cfg.slow_am_depth` so the gate
    /// transition is audibly smooth rather than a hard switch.
    idle_gate: f32,
    /// One-pole coefficients precomputed at `new()` for the three
    /// smoothers above.
    rpm_smooth_alpha: f32,
    rpm_dev_smooth_alpha: f32,
    idle_gate_alpha: f32,
    /// True until `tick` has seen its first rpm sample, at which
    /// point the detector's smoothed state is lazily initialised
    /// to match the incoming rpm. Without this the gate has to
    /// wait for `rpm_smooth` to converge from 0 up to the actual
    /// rpm before the stability check can even start, which adds
    /// ~1 s of irrelevant latency on cold start.
    detector_fresh: bool,

    // ---- Phase 9: final true-peak safety-net limiter ----
    /// Peak limiter sitting between the summed bus signal and
    /// `output_gain`, replacing the Phase 6c post-mix asymmetric
    /// `tanh`. Unlike `tanh`, peaks below `cfg.limiter_threshold`
    /// are passed fully linearly, preserving per-firing crest
    /// factor; only samples that would otherwise exceed the
    /// threshold are attenuated on the fly.
    limiter: PeakLimiter,

    // ---- Phase 11: thermodynamic combustion simulation ----
    /// Full thermodynamic combustion sim.  `None` when
    /// `cfg.use_combustion_sim` is false (Phase 7b fallback mode).
    combustion_sim: Option<combustion::EngineSim>,
    /// Fractional write position for sim→audio rate conversion.
    /// Advances by `sim_rate / audio_rate` per audio sample (~0.208
    /// at 10 kHz / 48 kHz).  When it crosses 1.0 we run one sim step
    /// and shift the interpolation window.
    combustion_phase: f64,
    /// Previous sim-rate exhaust pressure sample (for linear interp).
    combustion_prev: f32,
    /// Current (latest) sim-rate exhaust pressure sample.
    combustion_next: f32,
    /// Previous-sample derivative for brightness.
    combustion_last_out: f32,
    /// DC-removal high-pass filter (10 Hz cutoff).  The raw exhaust
    /// runner pressure has a large DC offset (~1–3 atm gauge); the
    /// sound is in the AC oscillation around that DC.
    combustion_dc_hp: Biquad,

    // ---- W2: waveshaper anti-aliasing (noise-graininess pass) ----
    /// Shared 4x-oversampling wrapper for both `asymmetric_tanh` call
    /// sites (`tick`'s continuous bus and `tick_combustion_direct`'s
    /// `with_exhaust` path). Safe to share: the two call sites are
    /// mutually exclusive per instance (`combustion_sim.is_some()`
    /// is fixed at construction time and selects which `tick_*` body
    /// runs), so only one of them ever drives this state. Only used
    /// when `cfg.waveshaper_oversample_4x` is set — see that field's
    /// doc comment and
    /// `docs/investigations/noise-graininess-roughness-sharpness.md`
    /// §4.4(a) / §5.2.
    waveshaper_os: Oversampler4x,
}

// ---- Phase 7c internal constants ----
// Thresholds and time constants for the DFCO detector that do not
// belong in `IceConfig` because they are not per-preset tunable —
// they characterise the *detector*, not the engine. Exposing them
// as config fields would just add noise to the API surface.
/// Time constant of the recent-load follower. 500 ms is long
/// enough to remember the last couple of seconds of load without
/// being fooled by transient throttle blips during normal driving.
const DFCO_LOAD_SMOOTH_TAU_S: f32 = 0.5;
/// Threshold on `load_smooth` above which the driver is considered
/// to have recently been on the throttle. Checked on the rising
/// edge of DFCO entry only — once engaged, DFCO is sticky.
const DFCO_SMOOTH_ENTER_THRESHOLD: f32 = 0.35;
/// Threshold on the *instantaneous* load below which the driver
/// is considered to have just lifted. Checked on rising-edge
/// entry only.
const DFCO_LOAD_ENTER_THRESHOLD: f32 = 0.08;
/// Threshold on the instantaneous load at which a DFCO state
/// *exits* back to normal combustion — the driver has put the
/// throttle back on. Hysteresis with `DFCO_LOAD_ENTER_THRESHOLD`
/// prevents chattering when the pedal wobbles around 0.
const DFCO_LOAD_RESUME_THRESHOLD: f32 = 0.15;
/// Time constant for smoothing the DFCO gain step — fast enough
/// (40 ms) that the cut feels responsive, slow enough that no
/// audible click happens at the transition.
const DFCO_GAIN_SMOOTH_TAU_S: f32 = 0.04;

// ---- Phase 9 (revised) idle-only macro-modulation gate ----
//
// The 0.7 Hz idle-hunt and 2.5 Hz slow-AM LFOs are distinctive at
// idle but sound mechanical and unwanted once the driver is on the
// throttle or cruising. This detector crossfades both LFOs off
// when the vehicle is not in a stable idle-like state, using three
// conditions that together approximate "warm engine sitting at
// idle with the clutch in and no accelerator":
//
//   1. rpm below `IDLE_MOD_RPM_MAX` (covers typical warm idles up
//      to and including slightly raised high-idle);
//   2. load below `IDLE_MOD_LOAD_MAX` (driver is off the throttle);
//   3. smoothed rpm deviation below `IDLE_MOD_STABLE_DEV_RPM`
//      (engine speed is not actively moving).
//
// All three must hold continuously for `IDLE_MOD_STABLE_TIME_S`
// before the gate opens. Losing any condition resets the stable
// timer to zero instantly, but the gate itself crossfades toward
// zero with `IDLE_MOD_GATE_TAU_S` smoothing so the transition is
// clickless. Re-opening requires a fresh stable window.
/// Upper rpm bound for idle-mod eligibility.
const IDLE_MOD_RPM_MAX: f32 = 1500.0;
/// Upper load bound for idle-mod eligibility (essentially closed
/// throttle, with a small tolerance for pedal noise).
const IDLE_MOD_LOAD_MAX: f32 = 0.05;
/// Maximum smoothed `|rpm − rpm_smooth|` allowed for rpm to count
/// as "stable". 25 rpm is the ±0.025 × 1000 rpm window a warm SI
/// engine naturally occupies.
const IDLE_MOD_STABLE_DEV_RPM: f32 = 25.0;
/// Minimum duration (seconds) the idle conditions must hold
/// continuously before the gate starts opening.
const IDLE_MOD_STABLE_TIME_S: f32 = 0.5;
/// One-pole smoothing constant (seconds) on the raw rpm input for
/// computing a short-term rpm baseline.
const IDLE_MOD_RPM_SMOOTH_TAU_S: f32 = 0.15;
/// One-pole smoothing constant (seconds) on `|rpm − rpm_smooth|`.
/// Faster than `IDLE_MOD_RPM_SMOOTH_TAU_S` so a transient rpm
/// change is reflected promptly in the stability indicator.
const IDLE_MOD_RPM_DEV_TAU_S: f32 = 0.08;
/// Crossfade time constant for the idle-mod gate itself. 150 ms
/// is slow enough to avoid clicks and fast enough to be inaudible
/// as a "gate transition" to the listener.
const IDLE_MOD_GATE_TAU_S: f32 = 0.15;

// ---- Phase 9 (revised) LFO-rate meta modulation ----
//
// Having the idle-hunt and slow-AM LFOs run at literal constant
// frequencies (0.7 Hz and 2.5 Hz) sounds mechanical — the
// listener's brain locks onto the period within a few cycles. A
// pair of meta-LFOs at irrational frequency ratio modulate the
// *rate* of both main LFOs by up to ±40 %, so the effective
// frequency drifts quasi-randomly over tens of seconds and never
// settles into a recognisable cycle.
const RATE_WOBBLE_META_A_HZ: f32 = 0.17;
const RATE_WOBBLE_META_B_HZ: f32 = 0.29;
const RATE_WOBBLE_META_A_DEPTH: f32 = 0.25;
const RATE_WOBBLE_META_B_DEPTH: f32 = 0.15;

/// Phase 10 modal harmonic bank: update filter centre frequencies at
/// a sample-divided control rate. At 48 kHz, 96 samples ≈ 500 Hz,
/// well above the fastest plausible RPM slew (~20 Hz) so f_fire
/// changes are tracked smoothly, and amortises the RBJ coefficient
/// recomputation cost across ~100 samples per biquad.
const MODAL_HARMONIC_CTRL_DIV: u32 = 96;

/// T3 §6.1 roughness-pulse-floor control rate. Recomputing
/// `pulse_peak_cached` (a `ln` + two `exp`) every sample would be
/// wasteful; at 48 kHz, 96 samples ≈ 500 Hz, matching
/// `MODAL_HARMONIC_CTRL_DIV`'s reasoning — comfortably above the
/// fastest plausible rpm slew, so `f_fire`-driven changes to `(α, β)`
/// are tracked smoothly.
const PULSE_FLOOR_CTRL_DIV: u32 = 96;

/// Phase 11 combustion simulation rate  [Hz].
/// engine-sim runs at 10 kHz; we match that.  At 48 kHz audio rate,
/// the sim advances once every ~4.8 audio samples.
const COMBUSTION_SIM_RATE: f64 = 10_000.0;

/// Derivative mix for the combustion direct-pressure signal.
/// engine-sim uses dF_F_mix = 0.01 (1% derivative).  The derivative
/// adds high-frequency "crack" and "edge" that raw pressure lacks.
const COMBUSTION_DERIVATIVE_MIX: f32 = 0.15;

/// T3-c (`docs/investigations/engine-order-am-roughness-t3.md` §9.3):
/// precompute the Schroeder-phase offset θ_k for each entry of
/// `cfg.harmonic_amplitudes`. Called once from
/// [`IceAdditiveSynth::new`] — never from `tick()` — so the RT
/// guarantee falls straight out of the call site rather than needing
/// anything clever inside this function.
///
/// Returns an empty `Vec` when `cfg.harmonic_phase_mode ==
/// HarmonicPhaseMode::Off`; the hot loop in `tick()` branches on that
/// emptiness (not on the mode enum directly), which is what keeps the
/// `Off` path bit-exact with the pre-T3-c expression.
pub(crate) fn schroeder_phase_offsets(cfg: &IceConfig) -> Vec<f32> {
    let c = match cfg.harmonic_phase_mode {
        HarmonicPhaseMode::Off => return Vec::new(),
        HarmonicPhaseMode::SchroederPos => 1.0_f32,
        HarmonicPhaseMode::SchroederNeg => -1.0_f32,
    };

    let n = cfg.harmonic_amplitudes.len();
    if n == 0 {
        return Vec::new();
    }

    // The hot loop's per-tick `q = exp(-0.5 * lambda)` is
    // load-dependent (`lambda` interpolates `pulse_lambda_idle` ->
    // `pulse_lambda_wot`), so a per-tick θ_k would have to track that
    // drift. θ_k is instead computed once, here, from the *mid-load*
    // reference `lambda_ref` — deliberately, not as an approximation
    // we forgot to improve: a constant θ_k array is what makes this
    // RT-safe in the first place (§9.3), and the residual drift this
    // reference leaves behind is small. For the shipped preset,
    // `q_ref` moves only ~0.88..0.90 across the full idle -> WOT
    // range, so recomputing per tick would buy negligible phase
    // accuracy at the cost of the RT guarantee.
    let lambda_ref = 0.5 * (cfg.pulse_lambda_idle + cfg.pulse_lambda_wot);
    let q_ref = (-0.5 * lambda_ref).exp();

    // Effective per-harmonic amplitude A_k = a_k * q_ref^k for k = i+1,
    // via the same running-product idiom the hot loop uses for q^k.
    let mut amps = Vec::with_capacity(n);
    let mut damp = q_ref;
    for &a in &cfg.harmonic_amplitudes {
        amps.push(a * damp);
        damp *= q_ref;
    }

    // Normalized power p_i = A_i^2 / Σ_j A_j^2. A zero or non-finite
    // denominator only happens for a degenerate config (e.g. every
    // harmonic amplitude zero); fall back to the `Off` empty vec
    // rather than propagate a NaN — a silent all-zero θ is fine here,
    // there is no musically meaningful stack to decorrelate anyway.
    let power_sum: f32 = amps.iter().map(|a| a * a).sum();
    if !power_sum.is_finite() || power_sum <= 0.0 {
        return Vec::new();
    }
    let p: Vec<f32> = amps.iter().map(|a| (a * a) / power_sum).collect();

    // §9.3 generalized Schroeder phase, θ_1 = 0:
    //   θ_k = θ_1 - C·2π·Σ_{i=1}^{k-1} (k-i)·p_i
    // Accumulated in O(N) rather than the O(N²) double sum via the
    // prefix-sum identity S_{k+1} = S_k + P_k, where S_k is the inner
    // sum above and P_k = Σ_{i=1}^{k} p_i:
    //   S_{k+1} = Σ_{i=1}^{k} (k+1-i)·p_i
    //           = Σ_{i=1}^{k-1} (k-i)·p_i + Σ_{i=1}^{k-1} p_i + p_k
    //           = S_k + P_k
    // Verified against the equal-amplitude closed form in
    // `schroeder_offsets_match_the_closed_form_for_equal_amplitudes`.
    let mut offsets = Vec::with_capacity(n);
    let mut s = 0.0_f32; // S_k, starts at S_1 = 0 (empty sum).
    let mut pfx = 0.0_f32; // Running prefix sum of p, P_{k-1}.
    for &p_k in &p {
        offsets.push((-c * TAU * s).rem_euclid(TAU));
        pfx += p_k;
        s += pfx;
    }
    offsets
}

impl IceAdditiveSynth {
    pub fn new(cfg: IceConfig, sample_rate: f32) -> Self {
        let delay_samples =
            ((sample_rate / cfg.exhaust_fundamental_hz.max(20.0)).round() as usize).max(2);
        let exhaust_comb = FeedbackComb::new(delay_samples, cfg.exhaust_feedback);

        let exhaust_formants = cfg
            .exhaust_formants
            .iter()
            .map(|(freq, q, _mix)| Biquad::bandpass_0db(*freq, *q, sample_rate))
            .collect();

        // Phase 7d/7e body resonator bank: one 0 dB bandpass per
        // configured structural mode. Zero DC response on every
        // bandpass so the positive-only pulse envelope does not
        // produce DC; only Fourier components near each peak ring
        // out. Running three biquads in series is still well
        // inside the RT budget (≈27 multiplies per sample).
        let body_resonators: Vec<Biquad> = cfg
            .body_resonances
            .iter()
            .map(|(freq, q, _mix)| Biquad::bandpass_0db(*freq, *q, sample_rate))
            .collect();

        // Phase 10: modal harmonic bank. Seed each bandpass at the
        // idle firing frequency × k so the first control-rate update
        // doesn't have to cold-start the delay line from a wildly
        // different centre frequency. Amplitudes and Qs are read at
        // tick time from the config; only the biquads themselves
        // need stateful construction here.
        debug_assert_eq!(
            cfg.modal_harmonic_amplitudes.len(),
            cfg.modal_harmonic_qs.len(),
            "modal_harmonic_amplitudes and modal_harmonic_qs must be the same length",
        );
        debug_assert_eq!(
            cfg.modal_harmonic_amplitudes.len(),
            cfg.modal_harmonic_detune.len(),
            "modal_harmonic_amplitudes and modal_harmonic_detune must be the same length",
        );
        let f_fire_nominal = cfg.cylinders as f32 * cfg.idle_rpm / 120.0;
        let modal_harmonic_bank: Vec<Biquad> = cfg
            .modal_harmonic_qs
            .iter()
            .zip(cfg.modal_harmonic_detune.iter())
            .enumerate()
            .map(|(i, (&q, &detune))| {
                let k = (i + 1) as f32;
                Biquad::bandpass_0db(f_fire_nominal * k * (1.0 + detune), q, sample_rate)
            })
            .collect();
        let modal_ctrl_tick: u32 = 0;
        let modal_wobble_phase: f32 = 0.0;

        let intake_lpf = Biquad::lowpass(cfg.intake_cutoff_hz, cfg.intake_q, sample_rate);
        // Phase 8c: HP(500) → LP(5000) Butterworth cascade. A single
        // low-Q BP at the geometric mean would be numerically risky
        // (α ≈ 0.29 pushes RBJ coefficient subtraction into visible
        // rounding); cascading two Butterworth biquads costs ~9
        // extra multiplies/sample and gives 12 dB/oct skirts on
        // both sides.
        let mech_hpf = Biquad::highpass(cfg.mech_bp_low_hz, 0.707, sample_rate);
        let mech_lpf = Biquad::lowpass(cfg.mech_bp_high_hz, 0.707, sample_rate);
        let combustion_bp = Biquad::bandpass_0db(
            cfg.combustion_noise_center_hz,
            cfg.combustion_noise_q,
            sample_rate,
        );
        let combustion_env = AttackReleaseEnv::new(
            cfg.combustion_attack_s,
            cfg.combustion_release_s,
            sample_rate,
        );

        // Phase 7b pulse normalization. The idle-preset pressure
        // envelope `(1 - exp(-α·φ)) · exp(-β·φ)` peaks at
        // `φ_peak = ln(1 + α/β) / α`; at that phase E has a value
        // that depends only on (α, β). Divide the envelope output
        // by that peak to normalise the idle peak to 1.0, then
        // multiply by `2.0` so the peak matches Phase 7a's
        // `firing_env_peak = 2.0` and the internal pre-`tanh`
        // amplitude budget stays the same. At WOT the (α, β) pair
        // gives a higher peak (~1.6× idle) so WOT is naturally
        // louder without any extra scaling.
        let phi_peak_idle = (1.0 + cfg.pulse_alpha_idle / cfg.pulse_beta_idle.max(1e-6)).ln()
            / cfg.pulse_alpha_idle.max(1e-6);
        let e_peak_idle = (1.0 - (-cfg.pulse_alpha_idle * phi_peak_idle).exp())
            * (-cfg.pulse_beta_idle * phi_peak_idle).exp();
        let pulse_norm = 2.0 / e_peak_idle.max(1e-4);

        // T3 §6.1: seed the cached current-pulse peak with the idle
        // peak already computed above, so the very first sample
        // (before the first `PULSE_FLOOR_CTRL_DIV`-rate refresh in
        // `tick()`) already has a sane value if the gate happens to
        // be non-zero at start-up.
        let pulse_peak_cached = e_peak_idle;
        let pulse_floor_ctrl_tick: u32 = 0;

        // Per-sample decay coefficient for the per-firing combustion
        // pulse burst. Phase 7b replaced the per-cylinder firing
        // envelope with a closed-form pulse primitive, but the
        // band-passed noise burst voice still uses an IIR decay so
        // its τ is still a separate config parameter.
        let pulse_burst_tau_samples = (cfg.pulse_burst_tau_s * sample_rate).max(1.0);
        let pulse_burst_decay_coef = (-1.0 / pulse_burst_tau_samples).exp();
        let pulse_burst_bp =
            Biquad::bandpass_0db(cfg.pulse_burst_center_hz, cfg.pulse_burst_q, sample_rate);

        // Phase 7f injector click: same pattern as pulse burst but
        // with a higher centre frequency, a narrower Q (so the
        // click reads as "pitched tap" not "broad clatter"), and a
        // much shorter τ so every click is a discrete event.
        let injector_click_tau_samples = (cfg.injector_click_tau_s * sample_rate).max(1.0);
        let injector_click_decay_coef = (-1.0 / injector_click_tau_samples).exp();
        let injector_click_bp = Biquad::bandpass_0db(
            cfg.injector_click_center_hz,
            cfg.injector_click_q,
            sample_rate,
        );

        // ---- Phase 7c: DFCO + crackle init ----
        let alpha_from = |tau_s: f32| {
            let tau_samples = (tau_s * sample_rate).max(1.0);
            1.0 - (-1.0 / tau_samples).exp()
        };
        let load_smooth_alpha = alpha_from(DFCO_LOAD_SMOOTH_TAU_S);
        let dfco_crossfade_alpha = alpha_from(DFCO_GAIN_SMOOTH_TAU_S);
        let rpm_smooth_alpha = alpha_from(IDLE_MOD_RPM_SMOOTH_TAU_S);
        let rpm_dev_smooth_alpha = alpha_from(IDLE_MOD_RPM_DEV_TAU_S);
        let idle_gate_alpha = alpha_from(IDLE_MOD_GATE_TAU_S);
        let crackle_tau_samples = (cfg.crackle_tau_s * sample_rate).max(1.0);
        let crackle_decay_coef = (-1.0 / crackle_tau_samples).exp();
        let crackle_bp = Biquad::bandpass_0db(cfg.crackle_center_hz, cfg.crackle_q, sample_rate);
        // Poisson divisor: samples between pops on average. At
        // `crackle_rate_hz = 12` and 48 kHz this is 4000, which is
        // well inside `u32`. Clamped to ≥1 so zero-rate configs do
        // not divide-by-zero in the modulo.
        let crackle_divisor = ((sample_rate / cfg.crackle_rate_hz.max(0.1)) as u32).max(1);

        // T3-c §9: precompute the Schroeder-phase offset array once,
        // here, before `cfg` moves into `Self` below. Empty when
        // `cfg.harmonic_phase_mode == HarmonicPhaseMode::Off` — see
        // `schroeder_phase_offsets`'s doc comment.
        let harmonic_phase_offsets = schroeder_phase_offsets(&cfg);

        let n_cyl = (cfg.cylinders as usize).clamp(1, MAX_CYLINDERS);

        // Draw persistent cylinder-to-cylinder amplitude biases from a
        // dedicated RNG. The seed is fixed so a given (n_cyl, depth)
        // pair always produces the same "personality" for reproducible
        // tests and consistent preset character across runs.
        let mut cyl_bias = [1.0_f32; MAX_CYLINDERS];
        let mut bias_rng = XorShift32::new(0xB1A5_CAFE);
        for slot in cyl_bias.iter_mut().take(n_cyl) {
            let r = bias_rng.next_white();
            *slot = 1.0 + r * cfg.cyl_bias_depth;
        }

        // Independent jitter RNG per cylinder. Each seed is derived
        // from a fixed base mixed with the cylinder index so we get
        // decorrelated streams without spending a real PRNG split.
        let mut cyl_rng = [XorShift32::new(1); MAX_CYLINDERS];
        for (i, rng) in cyl_rng.iter_mut().enumerate() {
            // XOR with a golden-ratio constant derived index keeps
            // the first few outputs well-spread even for small i.
            *rng = XorShift32::new(0x7717_11CE ^ ((i as u32).wrapping_mul(0x9E37_79B9)));
        }

        // Per-cylinder pulse burst starts armed on cylinder 0 so it
        // "fires" on sample 0. The pressure-release pulse primitive
        // itself has no state — `E(φ = 0) = 0` so the very first
        // sample contributes nothing and the pulse rises naturally
        // as the firing phase advances.
        let mut cyl_pulse_env = [0.0_f32; MAX_CYLINDERS];
        cyl_pulse_env[0] = cyl_bias[0];

        let limiter = PeakLimiter::new(cfg.limiter_threshold, cfg.limiter_release_s, sample_rate);

        // ---- Phase 11: combustion simulation init ----
        let combustion_sim = if cfg.use_combustion_sim {
            let engine_cfg = cfg
                .combustion_config
                .clone()
                .unwrap_or_else(combustion::EngineConfig::i4_2l_na);
            let mut sim = combustion::EngineSim::new(&engine_cfg);
            sim.init_cylinder_phases();
            Some(sim)
        } else {
            None
        };

        Self {
            cfg,
            inv_sample_rate: 1.0 / sample_rate,
            firing_phase: 0.0,
            total_firings: 0,
            n_cyl,
            cyl_freq_mult: [1.0; MAX_CYLINDERS],
            cyl_amp_mult: [1.0; MAX_CYLINDERS],
            cyl_pulse_env,
            cyl_bias,
            cyl_rng,
            cyl_amp_ar1_state: [0.0; MAX_CYLINDERS],
            half_phase: 0.0,
            pulse_norm,
            pulse_peak_cached,
            pulse_floor_ctrl_tick,
            harmonic_phase_offsets,
            pulse_burst_decay_coef,
            pulse_burst_rng: XorShift32::new(0x9A55_9A55),
            pulse_burst_bp,
            injector_click_env: 0.0,
            injector_click_decay_coef,
            injector_click_bp,
            injector_click_rng: XorShift32::new(0x1C17_3CC5),
            exhaust_comb,
            exhaust_formants,
            body_resonators,
            body_pink: PinkNoise::new(0x8ACE_B00D),
            modal_harmonic_bank,
            modal_ctrl_tick,
            modal_wobble_phase,
            intake_pink: PinkNoise::new(0xBEEF_CAFE),
            intake_lpf,
            mech_rng: XorShift32::new(0xDEAD_F00D),
            mech_hpf,
            mech_lpf,
            combustion_rng: XorShift32::new(0xC0FF_EE5E),
            combustion_bp,
            combustion_env,
            load_smooth: 0.0,
            load_smooth_alpha,
            dfco_crossfade: 0.0,
            dfco_crossfade_alpha,
            in_dfco: false,
            crackle_divisor,
            crackle_decay_coef,
            crackle_env: 0.0,
            crackle_bp,
            crackle_rng: XorShift32::new(0xCA4B_1E77),
            idle_hunt_phase: 0.0,
            slow_am_phase: 0.0,
            rate_wobble_phase_a: 0.0,
            rate_wobble_phase_b: 0.0,
            rpm_smooth: 0.0,
            rpm_dev_smooth: 0.0,
            idle_stable_timer_s: 0.0,
            idle_gate: 0.0,
            rpm_smooth_alpha,
            rpm_dev_smooth_alpha,
            idle_gate_alpha,
            detector_fresh: true,
            limiter,
            combustion_sim,
            combustion_phase: 0.0,
            combustion_prev: 0.0,
            combustion_next: 0.0,
            combustion_last_out: 0.0,
            combustion_dc_hp: Biquad::highpass(10.0, 0.707, sample_rate),
            waveshaper_os: Oversampler4x::new(WAVESHAPER_OS_TAPS),
        }
    }

    pub fn config(&self) -> &IceConfig {
        &self.cfg
    }

    pub fn total_firings(&self) -> u64 {
        self.total_firings
    }

    /// Advance one audio sample and return the mono output.
    ///
    /// `rpm` is clamped to `[0.0, redline_rpm]`. RPMs below 50 are
    /// treated as "engine off" and produce silence. `load` is the
    /// throttle / accelerator-pedal position in `[0.0, 1.0]` and
    /// drives spectral tilt, harmonic level, intake prominence, and
    /// the combustion-noise envelope.
    #[inline]
    pub fn tick(&mut self, rpm: f32, load: f32) -> f32 {
        let rpm = rpm.clamp(0.0, self.cfg.redline_rpm);
        if rpm < 50.0 {
            return 0.0;
        }
        let load = load.clamp(0.0, 1.0);

        // ---- Phase 11: direct-pressure combustion sim path --------
        // When enabled, bypass the entire harmonic sine stack and use
        // the exhaust runner pressure waveform as the audio signal,
        // exactly like engine-sim does.  The sim runs at 10 kHz; we
        // linearly interpolate to 48 kHz.  The resulting waveform
        // then passes through the existing exhaust comb + body
        // resonator + noise voice chain for cabin coloring.
        if self.combustion_sim.is_some() {
            return self.tick_combustion_direct(rpm, load);
        }

        // ---- Phase 7c: DFCO / overrun detection ----------------
        // Track a recent-load follower (slow one-pole IIR). DFCO is
        // a sticky rising-edge state machine: enter when the
        // follower remembers we were recently on the throttle AND
        // the current load has dropped into the enter band AND
        // rpm is in the cutoff window; exit only when the driver
        // re-applies meaningful throttle or rpm drops out of the
        // window. Hysteresis between ENTER and RESUME thresholds
        // keeps the state clean through pedal noise.
        self.load_smooth += self.load_smooth_alpha * (load - self.load_smooth);
        let rpm_norm_redline = rpm / self.cfg.redline_rpm.max(1.0);
        let rpm_in_range = rpm_norm_redline > self.cfg.dfco_rpm_threshold_norm;
        if self.in_dfco {
            if load > DFCO_LOAD_RESUME_THRESHOLD || !rpm_in_range {
                self.in_dfco = false;
            }
        } else if self.load_smooth > DFCO_SMOOTH_ENTER_THRESHOLD
            && load < DFCO_LOAD_ENTER_THRESHOLD
            && rpm_in_range
        {
            self.in_dfco = true;
        }
        // Crossfade: 0 = fully normal combustion, 1 = fully in
        // DFCO. Tracks a step toward `{0, 1}` with a 40 ms IIR so
        // the transition does not click. This replaces the
        // previous multiplicative `dfco_gain_smooth` approach,
        // which stacked with the Phase 7b load-level floor and
        // dropped overrun audio to ~9% of WOT (0.45 × 0.20)
        // instead of the intended `dfco_harmonic_scale` ≈ 20%.
        let dfco_target = if self.in_dfco { 1.0_f32 } else { 0.0_f32 };
        self.dfco_crossfade += self.dfco_crossfade_alpha * (dfco_target - self.dfco_crossfade);
        let dfco_crossfade = self.dfco_crossfade;

        // ---- Phase 9 (revised): idle-only macro modulation --------
        // User feedback after the first Phase 9 land was that the
        // 0.7 Hz idle-hunt + 2.5 Hz slow-AM sounded (a) too deep,
        // (b) too mechanically constant in frequency, and (c)
        // present even during driving when they should only belong
        // to idle. This block fixes all three:
        //
        //   1. `idle_gate` crossfades both LFO depths off when the
        //      synth is not in a stable idle-like state (low rpm,
        //      closed throttle, rpm not moving).
        //   2. Two meta-LFOs at irrational frequency ratio
        //      (0.17 / 0.29 Hz) wobble the *rates* of the main LFOs
        //      by up to ±40 %, so the effective frequency drifts
        //      quasi-randomly instead of sitting at a literal
        //      constant Hz.
        //   3. Smaller default `idle_hunt_depth` / `slow_am_depth`
        //      in `IceConfig::i4_na()` keep the audible amplitude
        //      modest even when the gate is fully open.
        //
        // --- Idle detector ---
        if self.detector_fresh {
            // Lazy init on the first rpm sample so `rpm_smooth`
            // does not have to climb from 0. Without this the gate
            // sits closed for ~1 s on every cold start.
            self.rpm_smooth = rpm;
            self.rpm_dev_smooth = 0.0;
            self.detector_fresh = false;
        }
        self.rpm_smooth += self.rpm_smooth_alpha * (rpm - self.rpm_smooth);
        let rpm_inst_dev = (rpm - self.rpm_smooth).abs();
        self.rpm_dev_smooth += self.rpm_dev_smooth_alpha * (rpm_inst_dev - self.rpm_dev_smooth);
        let idle_conditions = rpm < IDLE_MOD_RPM_MAX
            && load < IDLE_MOD_LOAD_MAX
            && self.rpm_dev_smooth < IDLE_MOD_STABLE_DEV_RPM;
        if idle_conditions {
            // Cap the timer at 2× the stable-time threshold so it
            // never overflows on long idle sessions.
            self.idle_stable_timer_s =
                (self.idle_stable_timer_s + self.inv_sample_rate).min(IDLE_MOD_STABLE_TIME_S * 2.0);
        } else {
            self.idle_stable_timer_s = 0.0;
        }
        let gate_target = if self.idle_stable_timer_s >= IDLE_MOD_STABLE_TIME_S {
            1.0
        } else {
            0.0
        };
        self.idle_gate += self.idle_gate_alpha * (gate_target - self.idle_gate);
        let idle_gate = self.idle_gate;

        // --- Rate wobble meta-LFOs ---
        // Sum of two irrational-ratio sines gives a quasi-random
        // drift over the 0.17 / 0.29 Hz periods (~6 s and ~3.5 s).
        // Total peak range ±(0.25 + 0.15) = ±0.40, so the main LFO
        // rates swing between 60 % and 140 % of their nominal Hz.
        let meta_a = self.rate_wobble_phase_a.sin();
        let meta_b = self.rate_wobble_phase_b.sin();
        let rate_scale =
            1.0 + meta_a * RATE_WOBBLE_META_A_DEPTH + meta_b * RATE_WOBBLE_META_B_DEPTH;
        self.rate_wobble_phase_a += TAU * RATE_WOBBLE_META_A_HZ * self.inv_sample_rate;
        if self.rate_wobble_phase_a >= TAU {
            self.rate_wobble_phase_a -= TAU;
        }
        self.rate_wobble_phase_b += TAU * RATE_WOBBLE_META_B_HZ * self.inv_sample_rate;
        if self.rate_wobble_phase_b >= TAU {
            self.rate_wobble_phase_b -= TAU;
        }

        // --- Idle-hunt LFO (advance phase at rate-wobbled rate) ---
        // ECU idle PID + aux-load compensation produce a slow ±few-%
        // wobble in the actual crankshaft rpm at idle (Yildiz;
        // Ajovalasit 2003). We modulate `f_fire` so every harmonic,
        // every firing, carries the same fractional drift. The
        // effective depth is `cfg.idle_hunt_depth × idle_gate`, so
        // the modulation fully bypasses on anything that is not a
        // stable warm idle.
        let idle_hunt_lfo = self.idle_hunt_phase.sin();
        let hunt_factor = 1.0 + idle_hunt_lfo * self.cfg.idle_hunt_depth * idle_gate;
        self.idle_hunt_phase += TAU * self.cfg.idle_hunt_hz * rate_scale * self.inv_sample_rate;
        if self.idle_hunt_phase >= TAU {
            self.idle_hunt_phase -= TAU;
        } else if self.idle_hunt_phase < 0.0 {
            // Rate wobble can push the effective rate negative if
            // depth > 1; keep the phase in `[0, TAU)` regardless.
            self.idle_hunt_phase += TAU;
        }

        // ---- Phase 7b pressure-release pulse over f_fire --------
        // A single phase accumulator drives the pulse primitive so
        // its integer harmonics land at `k × f_fire`, jittered by
        // the currently-firing cylinder's freq-mult (Phase 7a).
        let n_cyl = self.n_cyl;
        let f_fire = self.cfg.cylinders as f32 * rpm / 120.0 * hunt_factor;
        let current_cyl = (self.total_firings as usize) % n_cyl;
        let dp = TAU * f_fire * self.inv_sample_rate * self.cyl_freq_mult[current_cyl];

        // Phase 10: modal harmonic bank — control-rate retune. Every
        // `MODAL_HARMONIC_CTRL_DIV` samples, recompute each mode's
        // bandpass centre to track `f_fire × cyl_freq_mult` and its
        // per-mode Q, plus the Step B static detune and slow FM
        // wobble. State (delay line) is preserved by
        // `set_bandpass_0db`, so the filters keep ringing across the
        // swap. No-op when the modal bank is disabled.
        if self.cfg.use_modal_harmonic_bank {
            self.modal_ctrl_tick = self.modal_ctrl_tick.wrapping_add(1);
            if self.modal_ctrl_tick >= MODAL_HARMONIC_CTRL_DIV {
                self.modal_ctrl_tick = 0;
                let f_base = f_fire * self.cyl_freq_mult[current_cyl];
                let sample_rate = 1.0 / self.inv_sample_rate;

                // Step B: advance the wobble LFO by one control
                // tick (`MODAL_HARMONIC_CTRL_DIV` samples worth of
                // time). Phase wraps into `[0, TAU)` to keep
                // sin() argument small. Zero wobble rate simply
                // freezes the phase so behaviour collapses to
                // "static detune only".
                let ctrl_dt = MODAL_HARMONIC_CTRL_DIV as f32 * self.inv_sample_rate;
                self.modal_wobble_phase += TAU * self.cfg.modal_harmonic_wobble_rate_hz * ctrl_dt;
                if self.modal_wobble_phase >= TAU {
                    self.modal_wobble_phase -= TAU;
                }
                let wobble_depth = self.cfg.modal_harmonic_wobble_depth;

                for (i, bp) in self.modal_harmonic_bank.iter_mut().enumerate() {
                    let k = (i + 1) as f32;
                    let detune = self.cfg.modal_harmonic_detune[i];
                    // Per-mode phase offset so the modes don't
                    // wobble in sync — otherwise all centres would
                    // scale together and the ear would just hear
                    // a tiny pitch drift instead of inter-mode
                    // beating. Using the golden-angle-ish
                    // `i · 2.39996` in radians keeps the phase
                    // distribution maximally incoherent for small
                    // i without a lookup table.
                    let phase_k = self.modal_wobble_phase + i as f32 * 2.399_963_2;
                    let wobble = wobble_depth * phase_k.sin();
                    let f_k = f_base * k * (1.0 + detune + wobble);
                    let q_k = self.cfg.modal_harmonic_qs[i];
                    bp.set_bandpass_0db(f_k, q_k, sample_rate);
                }
            }
        }

        let mut phase = self.firing_phase + dp;
        let mut firing_cyl = current_cyl;
        // Phase 8b: body-bank Dirac exciter. Non-zero only on the
        // one sample where the firing phase wraps, so the modal
        // resonator bank sees a true broadband impulse on each
        // firing event (Dörfler PTR 2026; Cook PhISEM 2000;
        // Verron/Aramaki DAFx — a smooth envelope driving a
        // constant-peak-gain bandpass just tracks the envelope
        // instead of ringing).
        let mut body_impulse = 0.0_f32;
        if phase >= TAU {
            phase -= TAU;
            self.total_firings += 1;
            // The next cylinder in firing order just fired. Re-roll
            // its independent jitter stream and re-arm its
            // pulse-burst envelope (the pressure-release pulse
            // itself needs no re-arm — `E(φ = 0) = 0` and the
            // firing phase has just wrapped to 0, so the primitive
            // starts a fresh envelope automatically).
            let next_cyl = (self.total_firings as usize) % n_cyl;
            let jf = self.cyl_rng[next_cyl].next_white();
            self.cyl_freq_mult[next_cyl] = 1.0 + jf * self.cfg.freq_jitter_depth;
            // Phase 9: AR(1) per-cylinder amplitude jitter. Drawing
            // the innovation from the same RNG and evolving a
            // persistent state per cylinder gives a half-order
            // autocorrelation signature that matches real
            // COV(Pmax) measurements on four-stroke SI engines
            // (Hassan 2017). `ρ = 0` collapses to the Phase 6a
            // iid-white jitter so legacy tests that expect
            // deterministic per-cylinder draws still work.
            let ja = self.cyl_rng[next_cyl].next_white();
            let rho = self.cfg.amp_jitter_ar1_coef.clamp(0.0, 0.98);
            let innov_scale = (1.0 - rho * rho).max(0.0).sqrt();
            let new_state = rho * self.cyl_amp_ar1_state[next_cyl] + innov_scale * ja;
            self.cyl_amp_ar1_state[next_cyl] = new_state;
            self.cyl_amp_mult[next_cyl] = 1.0 + new_state * self.cfg.amp_jitter_depth;
            self.cyl_pulse_env[next_cyl] = self.cyl_bias[next_cyl];
            // Phase 7f: re-arm the injector click envelope on every
            // firing boundary. Multiplying by `cyl_bias[next_cyl]`
            // gives each cylinder its own click loudness — real
            // injectors have flow-rate tolerances that translate
            // into small per-cylinder click-level variations.
            self.injector_click_env = self.cyl_bias[next_cyl];
            firing_cyl = next_cyl;
            body_impulse = 1.0;
        }
        self.firing_phase = phase;

        // Half-phase accumulator runs at half the firing rate so that
        // its integer harmonics correspond to (2*i + 1)/2 orders of
        // f_fire: 0.5, 1.5, 2.5, 3.5, … Driven from the *unjittered*
        // dp would de-correlate with the main stack; reusing the
        // jittered dp keeps both banks tracking the same CCV.
        self.half_phase += dp * 0.5;
        if self.half_phase >= TAU {
            self.half_phase -= TAU;
        }

        // Load-interpolated pulse-shape parameters. Linear blend
        // between the `_idle` and `_wot` anchors is the simplest
        // faithful mapping that stays monotone in load — higher
        // load always means sharper attack (α↑), longer tail (β↓),
        // harder onset (ν↓), brighter spectrum (λ↓).
        let alpha = self.cfg.pulse_alpha_idle
            + (self.cfg.pulse_alpha_wot - self.cfg.pulse_alpha_idle) * load;
        let beta_load_interp =
            self.cfg.pulse_beta_idle + (self.cfg.pulse_beta_wot - self.cfg.pulse_beta_idle) * load;
        let nu = self.cfg.pulse_nu_idle + (self.cfg.pulse_nu_wot - self.cfg.pulse_nu_idle) * load;
        let lambda = self.cfg.pulse_lambda_idle
            + (self.cfg.pulse_lambda_wot - self.cfg.pulse_lambda_idle) * load;

        // ---- T3 §6.1/§6.2: rotation-rate-dependent roughness gate --
        // Trapezoidal gate `w ∈ [0, 1]` over `f_fire` (already
        // computed above, in Hz) — *not* over `load` or `rpm`
        // directly, because roughness tracks the AM modulation
        // *frequency*, which is `f_fire`. `w == 0` outside
        // `[lo_start, hi_end]`, ramps linearly to `1` across
        // `[lo_start, lo_full]`, holds `1` across `[lo_full, hi_full]`,
        // and ramps back to `0` across `[hi_full, hi_end]`.
        //
        // Boundary requirement — do not relax `lo_start_hz` back to a
        // round 40 Hz: at `f_fire = 40 Hz` (I4 @ 1200 rpm) and
        // `f_fire = 30 Hz` (I4 @ 900 rpm) `w` MUST be exactly `0.0`,
        // because `pressure_release_pulse_starts_at_zero_and_decays_by_end_of_cycle`
        // (1200 rpm) and `phase9_output_clears_impulsive_crest_factor_floor`
        // (900 rpm) both assert the legacy bit-identical envelope at
        // those rpm. The default `lo_start_hz = 42.0` keeps both
        // points inside the flat `w = 0` region below the ramp.
        let w = if !self.cfg.use_roughness_pulse_floor {
            0.0
        } else {
            let lo_start = self.cfg.pulse_floor_lo_start_hz;
            let lo_full = self.cfg.pulse_floor_lo_full_hz;
            let hi_full = self.cfg.pulse_floor_hi_full_hz;
            let hi_end = self.cfg.pulse_floor_hi_end_hz;
            if f_fire <= lo_start || f_fire >= hi_end {
                0.0
            } else if f_fire < lo_full {
                // Guard the span against a misconfigured preset
                // (lo_full <= lo_start) — fall back to `w = 0` rather
                // than dividing by zero/negative and producing NaN.
                let span = lo_full - lo_start;
                if span <= 0.0 {
                    0.0
                } else {
                    ((f_fire - lo_start) / span).clamp(0.0, 1.0)
                }
            } else if f_fire <= hi_full {
                1.0
            } else {
                let span = hi_end - hi_full;
                if span <= 0.0 {
                    0.0
                } else {
                    ((hi_end - f_fire) / span).clamp(0.0, 1.0)
                }
            }
        };

        // T3 §6.2: soften the tail decay only where the gate is
        // active. `w == 0` multiplies by exactly `1.0`, which is
        // bit-exact for any finite `f32` — so the legacy rpm bands
        // (idle, WOT) see a numerically identical `beta` to the
        // pre-T3 expression.
        let beta = beta_load_interp * (1.0 + (self.cfg.pulse_beta_rough_scale - 1.0) * w);

        // T3 §6.1: control-rate refresh of `pulse_peak_cached`, the
        // analytic peak `E(φ_peak)` of the *current* (α, β) pair
        // (`φ_peak = ln(1 + α/β) / α`). Costed only while the gate is
        // active (`w > 0`) — when `w == 0` (idle, WOT, or the toggle
        // disabled) this whole block is skipped so the legacy path
        // pays nothing extra. Mirrors the Phase 10 modal-bank
        // control-rate pattern (`MODAL_HARMONIC_CTRL_DIV`).
        if w > 0.0 {
            self.pulse_floor_ctrl_tick = self.pulse_floor_ctrl_tick.wrapping_add(1);
            if self.pulse_floor_ctrl_tick >= PULSE_FLOOR_CTRL_DIV {
                self.pulse_floor_ctrl_tick = 0;
                let phi_peak = (1.0 + alpha / beta.max(1e-6)).ln() / alpha.max(1e-6);
                self.pulse_peak_cached =
                    (1.0 - (-alpha * phi_peak).exp()) * (-beta * phi_peak).exp();
            }
        }

        // Phase 7b: closed-form pressure-release envelope, T3 §6.1
        // floor applied on top. `floor` is expressed as a fraction of
        // `pulse_peak_cached` (the *current* pulse's own peak, not
        // the idle peak baked into `pulse_norm`). When `floor == 0`
        // (i.e. `w == 0`, which is the shipped default —
        // `use_roughness_pulse_floor: false`) the expression collapses
        // to exactly the legacy one — same operations, same operands,
        // same float rounding. When `floor > 0` this does NOT lower
        // the AM modulation depth the way `m = (1-floor)/(1+floor)`
        // would suggest: `pulse_peak_cached` still only scales the
        // same phase-locked harmonic stack below, so blending it in
        // adds more impulsive energy at the firing phase rather than
        // an unmodulated carrier. MOSQITO measurement confirmed this
        // raises roughness instead of lowering it — see
        // `docs/investigations/engine-order-am-roughness-t3.md` §8 and
        // the doc comment on `pulse_peak_cached` above.
        // (Phase 11 combustion sim takes the early-return path above
        // and never reaches here.)
        let floor = self.cfg.pulse_floor_max * w;
        let e_raw = (1.0 - (-alpha * phase).exp()) * (-beta * phase).exp();
        let e_phase = if floor > 0.0 {
            (e_raw * (1.0 - floor) + floor * self.pulse_peak_cached) * self.pulse_norm
        } else {
            e_raw * self.pulse_norm
        };

        // Thermodynamic phase-bend: maps φ ∈ [0, 2π] onto itself
        // with a power-law curvature. `ν < 1` compresses the early
        // part of the cycle (faster early sines) and stretches the
        // tail. The `TAU` factor preserves the range so `φ_mod`
        // still spans `[0, 2π]`.
        let phi_ratio = (phase / TAU).clamp(0.0, 1.0);
        let phi_mod = TAU * phi_ratio.powf(nu);

        // Phase 7b load-aware level (off-throttle floor → WOT). At
        // full load = 1.0; off-throttle idle combustion = roughly
        // `harmonic_level_floor`. Hoisted above the synthesis
        // branches so both the legacy sine stack and the Phase 10
        // modal bank use the same load-shaped scalar.
        let level_normal =
            self.cfg.harmonic_level_floor + (1.0 - self.cfg.harmonic_level_floor) * load;
        // Linear crossfade between the Phase 7b level and the
        // Phase 7c DFCO target. At `dfco_crossfade = 0` this is
        // exactly `level_normal`; at `dfco_crossfade = 1` this is
        // exactly `dfco_harmonic_scale`. No multiplicative stacking
        // with the load-level floor.
        let effective_level =
            level_normal * (1.0 - dfco_crossfade) + self.cfg.dfco_harmonic_scale * dfco_crossfade;

        // Per-harmonic damping via a running product: the `k`-th
        // harmonic is multiplied by `q^k` where `q = exp(−½·λ)`.
        // Used by the legacy sine stack below; also supplies the
        // half-order tilt in the modal branch.
        let q = (-0.5 * lambda).exp();

        let harmonic_sum = if self.cfg.use_modal_harmonic_bank {
            // ---- Phase 10: modal harmonic bank ----------------
            // Impulse-excited parallel bandpass bank replacing the
            // continuous sine stack. The per-firing Dirac
            // (`body_impulse`, non-zero only on the firing-phase
            // wrap sample) is scaled by the AR(1) amplitude jitter
            // and persistent per-cylinder bias — exactly the same
            // pre-multiplications the legacy stack does, but
            // reinterpreted as *impulse strength* rather than
            // per-sample amplitude. Each bandpass rings freely
            // from its own state; its phase evolves independently
            // of the others, so harmonic phase-coherence (the
            // Hammond-organ / chiptune signature of the legacy
            // stack) is structurally absent. Crucially the
            // pressure-release envelope `e_phase` is *not*
            // applied: the bandpass impulse response already is
            // the envelope, and multiplying by e_phase on top
            // would double-envelope the signal and nearly
            // silence the bank.
            let modal_impulse = body_impulse
                * effective_level
                * self.cyl_amp_mult[firing_cyl]
                * self.cyl_bias[firing_cyl];
            let mut modal_sum = 0.0_f32;
            for (bp, &amp) in self
                .modal_harmonic_bank
                .iter_mut()
                .zip(self.cfg.modal_harmonic_amplitudes.iter())
            {
                modal_sum += bp.process(modal_impulse) * amp;
            }

            // Half-order sub-integers (0.5f, 1.5f, 2.5f, 3.5f)
            // stay on the legacy sine path in v1. They are *not*
            // the dominant offender for the chiptune signature;
            // modalising them cleanly requires a second parallel
            // bank with its own impulse train, which is v2 work.
            let mut half_sum = 0.0_f32;
            for (i, &amp) in self.cfg.half_order_amplitudes.iter().enumerate() {
                let k_half = (2 * i + 1) as f32 * 0.5;
                let damp = (-0.5 * k_half * lambda).exp();
                let k_sine = (2 * i + 1) as f32;
                half_sum += amp * damp * (self.half_phase * k_sine).sin();
            }
            // Half-orders get the legacy envelope chain so they
            // behave exactly as before.
            let half_scaled = half_sum
                * effective_level
                * self.cyl_amp_mult[firing_cyl]
                * self.cyl_bias[firing_cyl]
                * e_phase;

            modal_sum * self.cfg.modal_harmonic_bank_gain + half_scaled
        } else {
            // ---- Legacy Phase 4/7b sine stack ------------------
            // Sum of sin(k·φ_mod) at integer harmonics of f_fire,
            // spectrally tilted by `q^k`, then gated by the
            // pressure-release pulse envelope `e_phase`.
            //
            // T3-c (`docs/investigations/engine-order-am-roughness-t3.md`
            // §9): when `harmonic_phase_mode != Off`,
            // `self.harmonic_phase_offsets` holds a precomputed
            // constant θ_k per harmonic and the sine argument becomes
            // `k·φ_mod + θ_k` instead of `k·φ_mod`. Every `k` here is
            // an integer, so `sin(k·(φ_mod + 2π) + θ_k) =
            // sin(k·φ_mod + θ_k)` — the phase-shifted complex is still
            // exactly periodic in the firing cycle, so θ_k introduces
            // no discontinuity at the wrap even before the envelope
            // `e_phase` gates it. This does *not* touch the half-order
            // sub-integer stack below (§9.6 puts explicit half-order
            // phase control out of scope for T3-c) or the
            // `use_modal_harmonic_bank` branch above, which has no
            // phase-locked sine sum to decorrelate in the first place.
            //
            // Branching on `is_empty()` rather than on the mode enum
            // is what keeps the `Off` path — `harmonic_phase_offsets`
            // is constructed empty by `schroeder_phase_offsets` in
            // that mode — the character-identical pre-T3-c expression:
            // bit-exact, not just numerically equal to a `+ 0.0` that
            // was never written.
            let mut harmonic_damp = q;
            let mut legacy_sum = 0.0_f32;
            if self.harmonic_phase_offsets.is_empty() {
                for (i, &amp) in self.cfg.harmonic_amplitudes.iter().enumerate() {
                    let k = (i + 1) as f32;
                    legacy_sum += amp * harmonic_damp * (phi_mod * k).sin();
                    harmonic_damp *= q;
                }
            } else {
                // `zip` truncates to the shorter iterator, which is a
                // safe (silently-degraded) fallback if
                // `cfg.harmonic_amplitudes` were ever mutated to a
                // different length after construction —
                // `harmonic_phase_offsets` is sized once from the
                // config `new()` saw.
                for (i, (&amp, &theta)) in self
                    .cfg
                    .harmonic_amplitudes
                    .iter()
                    .zip(self.harmonic_phase_offsets.iter())
                    .enumerate()
                {
                    let k = (i + 1) as f32;
                    legacy_sum += amp * harmonic_damp * (phi_mod * k + theta).sin();
                    harmonic_damp *= q;
                }
            }

            // Sub-integer orders — (2*i + 1)/2 × f_fire. Same
            // `q^k` spectral tilt (using the *half-order* k so the
            // damping tracks the actual frequency, not the
            // index), driven from its own half-phase accumulator
            // so the sub-integer spacing stays correct. Gated by
            // the same `E(phase)` envelope as the integer stack
            // so pulse and half-order content live and die
            // together on each firing.
            let mut half_sum = 0.0_f32;
            for (i, &amp) in self.cfg.half_order_amplitudes.iter().enumerate() {
                let k_half = (2 * i + 1) as f32 * 0.5;
                let damp = (-0.5 * k_half * lambda).exp();
                let k_sine = (2 * i + 1) as f32;
                half_sum += amp * damp * (self.half_phase * k_sine).sin();
            }
            legacy_sum += half_sum;

            legacy_sum
                * effective_level
                * self.cyl_amp_mult[firing_cyl]
                * self.cyl_bias[firing_cyl]
                * e_phase
        };

        // ---- Exhaust: feedback comb → parallel formant bank ----
        let comb_out = self.exhaust_comb.process(harmonic_sum);
        let mut formant_sum = 0.0_f32;
        for (bp, (_f, _q, mix)) in self
            .exhaust_formants
            .iter_mut()
            .zip(&self.cfg.exhaust_formants)
        {
            formant_sum += bp.process(comb_out) * *mix;
        }
        let exhaust_out = comb_out * 0.45 + formant_sum;
        let wet = self.cfg.exhaust_wet.clamp(0.0, 1.0);
        // Phase 9: the combined harmonic-stack + exhaust signal is the
        // tonal "continuous" voice — it sits in the continuous bus
        // below alongside the stochastic noise voices, and is
        // **not** fed through to the transient-bus chain. The old
        // single-variable `body` accumulator merged tonal, transient,
        // and noise sources together before applying a post-mix
        // `tanh`; that post-mix squashed per-firing transients into
        // the continuous noise floor and pinned the output crest
        // factor near 1.7 dB. Phase 9 keeps them separated.
        let tonal_out = harmonic_sum * (1.0 - wet) + exhaust_out * wet;

        // ---- Phase 7d/7e body / structure-borne resonance ---------
        // Multi-mode cabin/chassis resonator bank. Two excitation
        // paths drive every bandpass in parallel:
        //
        //   (1) Phase 8b per-firing Dirac impulse (`body_impulse`),
        //       scaled by level/bias/amp like the harmonic stack so
        //       coast/overrun attenuate the boom. An impulse is
        //       spectrally flat 0–Nyquist; the bandpasses then ring
        //       freely through their own decay. This replaces the
        //       Phase 7d/7e smooth `e_phase` envelope, which was an
        //       anti-pattern for modal synthesis — a 0-dB bandpass
        //       driven by a slow envelope tracks the envelope
        //       instead of resonating, erasing the per-firing
        //       transient that carries "impact / heft" (Dörfler &
        //       Wyse PTR arXiv:2603.09391; Cook PhISEM 2000;
        //       Verron/Aramaki DAFx).
        //   (2) a small pink-noise "ground" bed scaled by
        //       `body_pink_excite_mix × effective_level`, the
        //       continuous steady-state exciter matching the
        //       exciter+resonator topology in PhISEM. Keeps the
        //       bank ringing between firings.
        //
        // `e_phase` itself is still computed above (it still drives
        // the harmonic stack and the combustion-roar voice) — only
        // the body bank's pulse drive is switched to impulsive.
        //
        // Each bandpass is 0 dB at resonance so its output is
        // summed with its per-mode mix; the bank output then goes
        // into the `body` signal path. No DC bleed because every
        // bandpass rejects DC by construction.
        let body_pulse_excite = body_impulse
            * effective_level
            * self.cyl_amp_mult[firing_cyl]
            * self.cyl_bias[firing_cyl];
        let body_pink_sample = self.body_pink.next();
        let body_pink_excite = body_pink_sample * self.cfg.body_pink_excite_mix * effective_level;
        let body_excite = body_pulse_excite + body_pink_excite;
        let mut body_bank_out = 0.0_f32;
        for (bp, (_f, _q, mix)) in self
            .body_resonators
            .iter_mut()
            .zip(&self.cfg.body_resonances)
        {
            body_bank_out += bp.process(body_excite) * *mix;
        }
        // Phase 9: the body-bank output is the *transient* carrier of
        // the firing events (Dirac-excited modal ring). It goes into
        // the fully-linear transient bus, never through the
        // continuous-bus soft saturation.
        let mut transient_bus = body_bank_out * self.cfg.body_bank_gain;

        // Per-firing combustion-pulse burst: band-passed white noise
        // gated by the *sum* of per-cylinder burst envelopes, so
        // overlapping decays from neighbouring firings contribute
        // physically instead of the single most-recent firing
        // overwriting everything (as in Phase 6c's scalar env). At
        // low rpm the sum is dominated by the just-fired cyl with
        // the others sitting near zero; at high rpm adjacent tails
        // overlap and the summed level rises naturally, which is
        // why a real engine gets "harder" in the upper midband as
        // it approaches redline.
        let burst_white = self.pulse_burst_rng.next_white();
        let burst_bp = self.pulse_burst_bp.process(burst_white);
        let mut burst_env_sum = 0.0_f32;
        for &e in self.cyl_pulse_env[..n_cyl].iter() {
            burst_env_sum += e;
        }
        // Same crossfade approach as the harmonic stack: the
        // Phase 6c load ramp (`0.30 + 0.70 * load`) is blended
        // toward the Phase 7c DFCO target via `dfco_crossfade`
        // instead of being multiplied by a DFCO gain. During
        // sustained DFCO the effective level is exactly
        // `dfco_harmonic_scale`, not the product of the two.
        let burst_level_normal = 0.30 + 0.70 * load;
        let burst_effective_level = burst_level_normal * (1.0 - dfco_crossfade)
            + self.cfg.dfco_harmonic_scale * dfco_crossfade;
        let burst = burst_bp * burst_env_sum * self.cfg.pulse_burst_mix * burst_effective_level;
        let pulse_decay = self.pulse_burst_decay_coef;
        for e in self.cyl_pulse_env[..n_cyl].iter_mut() {
            *e *= pulse_decay;
        }
        transient_bus += burst;

        // ---- Phase 7f injector click --------------------------
        // Band-passed white noise gated by the per-firing click
        // envelope (re-armed at every firing wrap above). The
        // envelope is scalar because τ = 0.5 ms decays to <1%
        // inside 2.5 ms — well under even the redline firing
        // interval (4.3 ms @ 7000 rpm) — so no per-cylinder array
        // is needed.
        //
        // Load scaling: `(0.15 + 0.85 × load)` means off-throttle
        // produces a ~15% click (rail pressure is still nonzero
        // at idle) and WOT produces the full click. DFCO gating:
        // the click is fully muted by `(1.0 - dfco_crossfade)`
        // because a real engine cuts fuel during DFCO → no
        // injector events at all, not just attenuated ones.
        let click_white = self.injector_click_rng.next_white();
        let click_bp_out = self.injector_click_bp.process(click_white);
        let click_load_factor = 0.15 + 0.85 * load;
        let click_dfco_gate = 1.0 - dfco_crossfade;
        let click = click_bp_out
            * self.injector_click_env
            * self.cfg.injector_click_mix
            * click_load_factor
            * click_dfco_gate;
        self.injector_click_env *= self.injector_click_decay_coef;
        transient_bus += click;

        // Phase 7c crackle voice. A parallel band-passed noise
        // source gated by an exponentially-decaying envelope. While
        // in DFCO a Poisson trigger (integer modulo on the crackle
        // RNG) re-arms the envelope at an average rate of
        // `crackle_rate_hz`; outside DFCO no re-arms happen so the
        // voice is silent as soon as the last pop decays. Added to
        // `body` *after* the exhaust chain so the comb does not
        // smear the impulsive envelope, exactly like the pulse
        // burst above.
        if self.in_dfco && self.crackle_rng.next_u32() % self.crackle_divisor == 0 {
            self.crackle_env = 1.0;
        }
        let crackle_noise = self.crackle_rng.next_white();
        let crackle_bp_out = self.crackle_bp.process(crackle_noise);
        let crackle = crackle_bp_out * self.crackle_env * self.cfg.crackle_level;
        self.crackle_env *= self.crackle_decay_coef;
        transient_bus += crackle;

        // ---- Normalized engine-speed scaling for noise voices ----
        let span = (self.cfg.redline_rpm - self.cfg.idle_rpm).max(1.0);
        let rpm_norm = ((rpm - self.cfg.idle_rpm) / span).clamp(0.0, 1.0);

        // Intake: pink-noise LP, swept with RPM and reined in
        // off-throttle. Phase 7c: during DFCO the closed throttle
        // creates maximum manifold vacuum, so the induction / air
        // column noise is at least as loud as on-throttle — not
        // reduced. Crossfade the load-scaling factor toward 1.0
        // while `dfco_crossfade` is high so the "shooshhh" stays
        // audible during overrun.
        let intake_pink = self.intake_pink.next();
        let intake_lp = self.intake_lpf.process(intake_pink);
        let intake_load_factor_normal = 0.35 + 0.65 * load;
        let intake_load_factor =
            intake_load_factor_normal * (1.0 - dfco_crossfade) + 1.0 * dfco_crossfade;
        let intake_level =
            self.cfg.intake_mix * (0.20 + 0.80 * rpm_norm.sqrt()) * intake_load_factor;
        let intake = intake_lp * intake_level;

        // Mechanical / valvetrain: HP white noise, strongly weighted
        // toward high RPM where tick/clatter dominates. Mostly
        // load-independent — valvetrain clatter keeps whirring.
        // Phase 7c masking-release compensation: on-throttle
        // combustion masks a lot of this band, so when combustion
        // is cut the mech layer perceptually comes forward even
        // though its physical level is unchanged. Boost by ~30%
        // during DFCO to simulate the release from masking.
        let mech_white = self.mech_rng.next_white();
        // Phase 8c: cascade HP then LP so the noise lands in the
        // 500–5000 Hz mechanical-radiator band.
        let mech_bp = self.mech_lpf.process(self.mech_hpf.process(mech_white));
        let mech_dfco_boost = 1.0 + 0.3 * dfco_crossfade;
        let mech_level = self.cfg.mech_mix * (0.10 + 0.90 * rpm_norm * rpm_norm) * mech_dfco_boost;
        let mech = mech_bp * mech_level;

        // Combustion roar: band-passed white noise gated by an
        // attack/release follower on (load × rpm_norm^0.5). The fast
        // attack produces the "immediate brightness" of a tip-in that
        // a pure-sine harmonic stack can never deliver on its own.
        let combustion_white = self.combustion_rng.next_white();
        let combustion_bp = self.combustion_bp.process(combustion_white);
        let combustion_target = load * (0.30 + 0.70 * rpm_norm.sqrt());
        let combustion_env = self.combustion_env.process(combustion_target);
        let combustion = combustion_bp * combustion_env * self.cfg.combustion_noise_mix;

        // ---- Phase 9: two-bus mix → limiter → output gain ---------
        //
        // Continuous tonal + broadband noise bus. All sources here
        // carry "steady-state" content (harmonic stack, exhaust
        // chain, intake pink LP, valvetrain HP noise, combustion
        // roar attack/release). They share a common slow-AM LFO
        // (`slow_am_phase`, 1–4 Hz band) that models the Ajovalasit
        // half-order fluctuation-strength envelope — m = 0.22 sits
        // just above the perceptual threshold. The bus is then
        // passed through a gentle asymmetric soft-saturation that
        // also injects even-harmonic warmth; at small |x| the
        // curve is near-linear so the AM remains audible, while
        // runaway stochastic spikes are tamed before the limiter.
        let continuous_bus = tonal_out + intake + mech + combustion;
        let slow_am_lfo = self.slow_am_phase.sin();
        // Gated and rate-wobbled slow-AM. `idle_gate` and
        // `rate_scale` are both computed at the top of `tick()`.
        let am_gain = 1.0 + slow_am_lfo * self.cfg.slow_am_depth * idle_gate;
        self.slow_am_phase += TAU * self.cfg.slow_am_hz * rate_scale * self.inv_sample_rate;
        if self.slow_am_phase >= TAU {
            self.slow_am_phase -= TAU;
        } else if self.slow_am_phase < 0.0 {
            self.slow_am_phase += TAU;
        }
        let continuous_am = continuous_bus * am_gain;
        let sat_drive = self.cfg.waveshaper_asymmetry.max(0.0);
        let continuous_sat = if sat_drive > 1e-6 {
            // W2: optionally run the waveshaper at 4x to keep its
            // harmonics from aliasing back down as inharmonic
            // "digital grain" (§4.4(a) / §5.2 in the noise-graininess
            // investigation). Off by default; toggled by
            // `cfg.waveshaper_oversample_4x`.
            if self.cfg.waveshaper_oversample_4x {
                self.waveshaper_os.process(continuous_am, |v| {
                    asymmetric_tanh(v * sat_drive, sat_drive) / sat_drive
                })
            } else {
                asymmetric_tanh(continuous_am * sat_drive, sat_drive) / sat_drive
            }
        } else {
            continuous_am
        };
        //
        // Transient bus — per-firing body-bank Dirac ring, combustion
        // pulse burst, injector click, DFCO crackle. Fully linear, no
        // AM, no saturation. This is the half of the mix that owns
        // the peak-to-RMS ratio; any nonlinearity here would squash
        // the very transients Phase 9 is trying to restore.
        //
        // Final output: sum the two buses, pass through the true-
        // peak safety-net limiter, then apply the preset output gain.
        // Running the limiter *before* `output_gain` means the
        // threshold is expressed in pre-gain (bus) units and the
        // final hard ceiling is `output_gain · limiter_threshold`.
        // The limiter is sized so idle / cruise never hits it —
        // only the biggest WOT transient stacks do.
        let mixed = continuous_sat + transient_bus;
        self.limiter.process(mixed) * self.cfg.output_gain
    }

    // ================================================================
    // Phase 11: direct-pressure combustion simulation path.
    //
    // This method replaces the entire Phase 4–10 harmonic-sine-stack
    // pipeline with engine-sim's signal flow:
    //
    //   combustion sim (10 kHz) → exhaust runner pressure
    //     → linear interpolation to 48 kHz
    //     → derivative for brightness
    //     → exhaust comb + formant bank
    //     → body resonator bank
    //     → + intake / mech / combustion-roar noise voices
    //     → limiter → output gain
    //
    // The pressure waveform IS the audio — no sine stack, no e_phase.
    // ================================================================
    fn tick_combustion_direct(&mut self, rpm: f32, load: f32) -> f32 {
        let sample_rate = 1.0 / self.inv_sample_rate as f64;

        // ---- Step the combustion sim at 10 kHz ----
        // Advance the fractional phase; when it crosses 1.0, run
        // one sim step and shift the interpolation window.
        let phase_inc = COMBUSTION_SIM_RATE / sample_rate;
        self.combustion_phase += phase_inc;

        while self.combustion_phase >= 1.0 {
            self.combustion_phase -= 1.0;
            if let Some(ref mut sim) = self.combustion_sim {
                let d_theta_deg = 360.0 * rpm as f64 / (60.0 * COMBUSTION_SIM_RATE);
                let d_theta_rad = d_theta_deg * std::f64::consts::PI / 180.0;
                sim.step(d_theta_rad, rpm as f64, load as f64);

                self.combustion_prev = self.combustion_next;
                // Use raw gauge pressure directly (like engine-sim's
                // `1600 × (P_runner - 1atm)`).  Scale to roughly
                // ±1 audio range: typical gauge oscillation is
                // ~50–300 kPa; dividing by 200 kPa maps the peak to
                // ~1.5 and the DC baseline to ~0.5.  The DC will be
                // stripped by the high-pass filter below.
                let raw_pa = sim.exhaust_pressure_pa();
                self.combustion_next = (raw_pa / 200_000.0) as f32;
            }
        }

        // ---- Linear interpolation to audio rate ----
        let t = self.combustion_phase as f32;
        let pressure_interp =
            self.combustion_prev + t * (self.combustion_next - self.combustion_prev);

        // ---- DC removal (10 Hz HPF) ----
        // Raw exhaust runner pressure has a large DC offset (the mean
        // manifold pressure).  The sound is in the AC oscillation
        // around that DC — each cylinder's blowdown pulse creates a
        // positive spike, and the inter-firing decay creates the dip.
        // Stripping the DC keeps only the audio-frequency content.
        let pressure_ac = self.combustion_dc_hp.process(pressure_interp);

        // ---- Gain + derivative for brightness ----
        // The raw AC exhaust pressure peaks at ~0.18 in our units
        // (gauge_Pa / 200 kPa).  Phase 7b's continuous sine stack
        // has RMS ~0.35; the pulsed combustion pressure has RMS ~0.019
        // before gain.  15× brings RMS to ~0.28, and tanh() then
        // compresses the peaks (0.18×15=2.7 → tanh=0.99) while
        // lifting the inter-pulse floor — effectively an engine-sim-
        // style leveling compressor.  The result balances against
        // road/wind noise which were tuned for Phase 7b's RMS level.
        let boosted = pressure_ac * 15.0;
        let derivative = boosted - self.combustion_last_out;
        self.combustion_last_out = boosted;
        let direct_signal =
            boosted * (1.0 - COMBUSTION_DERIVATIVE_MIX) + derivative * COMBUSTION_DERIVATIVE_MIX;

        // ---- Direct output (no exhaust comb / body resonators) ----
        //
        // The combustion sim's exhaust runner pressure already
        // contains physical acoustics (pipe resonance from gas
        // dynamics, per-cylinder blowdown timing).  The Phase 7b
        // exhaust comb and body resonator bank were designed to ADD
        // missing physics to a synthetic sine stack — applying them
        // on top of a physical sim double-processes the signal and
        // makes it sound thin/hollow.
        //
        // This path matches the WAV renderer: direct signal → soft
        // clip → output.  Noise voices are mixed in at reduced
        // level since the combustion signal itself carries much of
        // the broadband content that the noise voices were
        // compensating for in Phase 7b.
        // ---- Exhaust pipe resonance (feedback comb) ----
        // The combustion sim models the exhaust RUNNER (small volume
        // where cylinders dump gas).  The exhaust PIPE is a separate
        // 3–5 m tube downstream whose standing-wave resonance (~50 Hz
        // fundamental) the comb filter models.  This is NOT redundant
        // with the sim — they are different physical elements:
        //   Cylinder → Runner (sim) → Pipe (comb) → Tailpipe exit
        // The comb rings after each blowdown pulse, filling the
        // space between firings with sustained low-frequency energy.
        // ---- Exhaust pipe comb: full wet mix ----
        // The comb fundamental (~50 Hz) rings between firings,
        // producing the sustained bass "boom" that reads as weight.
        // Phase 7e tuned exhaust_wet = 0.65 for Phase 7b; use full
        // value here — the sim's runner pressure is a legitimate
        // exciter for the pipe resonance.
        let comb_out = self.exhaust_comb.process(direct_signal);
        let exhaust_wet = self.cfg.exhaust_wet.clamp(0.0, 1.0);
        let with_exhaust = direct_signal * (1.0 - exhaust_wet) + comb_out * exhaust_wet;

        // ---- Asymmetric waveshaper (even-harmonic warmth) ----
        // Phase 7e found that asymmetric soft-saturation adds the
        // "chest / body" perception that distinguishes a 2L from a
        // motorcycle (even-harmonic distortion = psychoacoustic
        // "warmth" per Sound on Sound enhancers primer).
        let sat_drive = self.cfg.waveshaper_asymmetry.max(0.0);
        let with_warmth = if sat_drive > 1e-6 {
            // W2: see the matching comment in `tick()` above.
            if self.cfg.waveshaper_oversample_4x {
                self.waveshaper_os.process(with_exhaust, |v| {
                    asymmetric_tanh(v * sat_drive, sat_drive) / sat_drive
                })
            } else {
                asymmetric_tanh(with_exhaust * sat_drive, sat_drive) / sat_drive
            }
        } else {
            with_exhaust
        };

        // ---- Body resonator bank (cabin structural modes) ----
        // Excitation level 0.7 (was 0.4): the body bank needs
        // strong driving from the pressure signal to produce the
        // 30–140 Hz structural boom that gives weight perception.
        let body_pink_sample = self.body_pink.next();
        let body_pink_excite = body_pink_sample * self.cfg.body_pink_excite_mix;
        let body_excite = with_warmth * 0.7 + body_pink_excite;
        let mut body_bank_out = 0.0_f32;
        for (bp, (_f, _q, mix)) in self
            .body_resonators
            .iter_mut()
            .zip(&self.cfg.body_resonances)
        {
            body_bank_out += bp.process(body_excite) * *mix;
        }

        // Subtle noise voices (reduced from Phase 7b levels)
        let span = (self.cfg.redline_rpm - self.cfg.idle_rpm).max(1.0);
        let rpm_norm = ((rpm - self.cfg.idle_rpm) / span).clamp(0.0, 1.0);

        let intake_pink = self.intake_pink.next();
        let intake_lp = self.intake_lpf.process(intake_pink);
        let intake = intake_lp * 0.08 * (0.20 + 0.80 * rpm_norm.sqrt()) * (0.35 + 0.65 * load);

        let mech_white = self.mech_rng.next_white();
        let mech_bp = self.mech_lpf.process(self.mech_hpf.process(mech_white));
        let mech = mech_bp * 0.05 * (0.10 + 0.90 * rpm_norm * rpm_norm);

        // ---- Structure-borne sub-bass ----
        // Real cars transmit engine vibration through motor mounts →
        // subframe → floor pan, producing a 20–60 Hz "body rumble"
        // felt in the chest.  This is NOT air-borne exhaust bass
        // (handled by the comb + body bank above) — it's the
        // structural path that makes the whole cabin vibrate.
        // Model as a low-passed copy of the pressure signal mixed
        // in directly, bypassing the body bank's narrow-Q modes.
        // The exhaust comb output is the sub-bass carrier: its
        // fundamental (~50 Hz) and first few harmonics ring between
        // firings and produce the "ズーン" body vibration feel.
        // Mixed in directly alongside the body bank output.
        let sub_bass = comb_out * 0.35;

        // ---- Mix → output gain → (no limiter) ----
        // The limiter belongs on the master bus (in main.rs) after
        // engine + road + wind are summed — NOT on the engine alone.
        // Limiting a single source before the master mix makes it
        // shrink relative to unlimitered sources at high levels.
        let mixed =
            with_warmth + body_bank_out * self.cfg.body_bank_gain * 1.5 + sub_bass + intake + mech;
        mixed * self.cfg.output_gain
    }
}
