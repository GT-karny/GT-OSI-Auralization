//! Tire / road noise sources.
//!
//! Phase 9 scope: a single [`RoadNoiseSource`] per wheel that produces
//! filtered broadband noise whose level scales with the vehicle speed.
//! Four instances (one per wheel) seeded with different PRNG states
//! give four decorrelated noise streams that the caller can spatialize
//! independently to produce a "four corners of the car" soundstage.
//!
//! # Physical model
//!
//! The audible spectrum is synthesised by mixing three parallel
//! noise-based voices, each fed by the same xorshift32 white noise
//! source:
//!
//! 1. **Brown-noise rumble**: a leaky integrator of the white noise
//!    gives a −6 dB/oct slope that dominates the low-frequency content
//!    — this is what stops the output sounding like surf / ocean and
//!    gives it a "rolling" quality instead. Stands in for the
//!    sidewall radial-mode family (A5 in Sandberg & Ejsmont 2002).
//! 2. **Tire cavity resonance**: a bandpass centred on the ~220 Hz
//!    standing wave inside a typical passenger-car tire (C2 in the
//!    same reference). Adds the tonal "drone" that is unmistakably
//!    tire-like.
//! 3. **Tread block impact train**: a time-domain pulse train that
//!    fires at `speed / tread_pitch_m` Hz — one impulse per tread
//!    block passing the contact patch — with per-impact amplitude
//!    and timing jitter and an 8-entry non-uniform pitch sequence
//!    (Sandberg & Ejsmont 2002 §4.4, "pitch sequence optimization").
//!    Each impulse pings a bandpass resonator at the first radial
//!    mode of the tire (≈350 Hz, Q≈7; Kropp et al. 2012; Andersson &
//!    Kropp 2008) so the ring time and spectral centre come out
//!    physically. This is the A1 "tread impact" mechanism in the
//!    Sandberg classification — the element that produces the
//!    rolling-rubber character that a stationary bandpass cannot.
//!    Rationale, literature pointers and design trade-offs in
//!    `docs/investigations/road-noise-rolling-rubber-character.md`.
//!
//! The three voices are then passed through a **cabin transmission-loss
//! low-pass** (2-pole Butterworth, ~500 Hz). Road noise is generated
//! outside the cabin and reaches the driver through the floor/wheel
//! wells, which act as a mass-law barrier: transmission loss rises by
//! roughly 6 dB per doubling of frequency above ~200 Hz (Harris & Allen
//! 1985; Rao 1998). Without this filter the tread-band bandpass (≈900
//! Hz) bled into the cabin at full outside amplitude and masked the
//! engine during 60–80 km/h cruise — a problem reported by the user in
//! 2026-04. The engine path does not share this filter because it is
//! already generated *inside* the cabin and has its own interior cabin
//! transfer function (the `cabin` crate).
//!
//! The mix is then scaled by a `speed^exponent` curve — roughly
//! linear for the broadband rumble, but exponent > 1 gives a more
//! believable "it balloons past 60 km/h" character. Below an onset
//! speed the source is fully silent so parked vehicles do not emit
//! residual noise just because the audio callback is still ticking.
//!
//! No attempt is made to model surface type, slip, or cornering here.
//! Phase 9 only aims at "obvious rolling-rumble that reacts to speed".
//!
//! # Real-time contract
//!
//! Allocation happens only in [`RoadNoiseSource::new`]. [`tick`] is a
//! pure hot path suitable for the audio callback thread.

use std::f32::consts::TAU;

// =====================================================================
// DSP primitives
// =====================================================================
//
// NOTE: This is the third crate in the workspace with its own local
// biquad implementation (powertrain / cabin / road). Once a dedicated
// `dsp-core` crate appears, these copies should be unified.

/// Direct-form biquad (second-order IIR).
#[derive(Debug, Clone, Copy)]
struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

impl Biquad {
    fn bandpass_0db(freq_hz: f32, q: f32, sample_rate: f32) -> Self {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let b0 = alpha;
        let b1 = 0.0;
        let b2 = -alpha;
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha;
        Self::normalize(b0, b1, b2, a0, a1, a2)
    }

    fn lowpass(freq_hz: f32, q: f32, sample_rate: f32) -> Self {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let one_minus_cos = 1.0 - cos_w0;
        let b0 = one_minus_cos * 0.5;
        let b1 = one_minus_cos;
        let b2 = one_minus_cos * 0.5;
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha;
        Self::normalize(b0, b1, b2, a0, a1, a2)
    }

    fn peaking_eq(freq_hz: f32, q: f32, gain_db: f32, sample_rate: f32) -> Self {
        let (cos_w0, sin_w0) = Self::prewarp(freq_hz, sample_rate);
        let a = 10.0_f32.powf(gain_db / 40.0);
        let alpha = sin_w0 / (2.0 * q.max(0.1));
        let b0 = 1.0 + alpha * a;
        let b1 = -2.0 * cos_w0;
        let b2 = 1.0 - alpha * a;
        let a0 = 1.0 + alpha / a;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha / a;
        Self::normalize(b0, b1, b2, a0, a1, a2)
    }

    fn prewarp(freq_hz: f32, sample_rate: f32) -> (f32, f32) {
        let f = freq_hz.clamp(10.0, sample_rate * 0.45);
        let w0 = TAU * f / sample_rate;
        (w0.cos(), w0.sin())
    }

    fn normalize(b0: f32, b1: f32, b2: f32, a0: f32, a1: f32, a2: f32) -> Self {
        Self {
            b0: b0 / a0,
            b1: b1 / a0,
            b2: b2 / a0,
            a1: a1 / a0,
            a2: a2 / a0,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    #[inline]
    fn process(&mut self, x0: f32) -> f32 {
        let y0 = self.b0 * x0 + self.b1 * self.x1 + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x0;
        self.y2 = self.y1;
        self.y1 = y0;
        y0
    }
}

/// Tiny xorshift32 PRNG for RT-safe cheap noise.
#[derive(Debug, Clone, Copy)]
struct XorShift32 {
    state: u32,
}

impl XorShift32 {
    const fn new(seed: u32) -> Self {
        // Guard against the forbidden zero state.
        let state = if seed == 0 { 0xDEAD_BEEF } else { seed };
        Self { state }
    }

    #[inline]
    fn next_white(&mut self) -> f32 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.state = x;
        (x as f32 / u32::MAX as f32) * 2.0 - 1.0
    }
}

// =====================================================================
// Tread pitch sequence
// =====================================================================

/// Fractional multipliers applied to [`RoadNoiseConfig::tread_pitch_m`]
/// on successive tread-block impacts. Real passenger tires use a
/// non-uniform pitch sequence of 5–8 different block lengths to avoid
/// concentrating tread-impact energy on a single tonal peak (Sandberg
/// & Ejsmont 2002 §4.4). The 8 values here average to 1.0 with a
/// ±13% spread and are ordered so adjacent pairs never repeat the
/// same length, which is the rule-of-thumb used by tire manufacturers
/// to suppress the "whine" that a perfectly periodic sequence would
/// produce.
const TREAD_PITCH_SEQUENCE: [f32; 8] = [0.93, 1.07, 0.90, 1.10, 0.97, 1.03, 0.87, 1.13];

// =====================================================================
// Public API
// =====================================================================

/// Static configuration for a single tire / road noise source.
#[derive(Debug, Clone)]
pub struct RoadNoiseConfig {
    /// Leaky-integrator pole for the brown-noise backbone. Values
    /// closer to 1.0 push more energy to low frequencies and
    /// effectively raise the "rumble" character.
    pub brown_leak: f32,
    /// Linear gain applied to each white-noise sample before the
    /// integrator. Keeps the integrator well-scaled.
    pub brown_input_gain: f32,
    /// Output normalisation of the brown state before mixing.
    pub brown_output_gain: f32,
    /// Mix level of the brown-noise voice in the final sum.
    pub brown_mix: f32,

    /// Centre frequency of the tire cavity bandpass (Hz). Typical
    /// passenger-car tires have their first cavity mode near 220 Hz.
    pub tire_cavity_hz: f32,
    /// Q of the tire cavity bandpass.
    pub tire_cavity_q: f32,
    /// Mix level of the cavity resonance in the final sum.
    pub tire_cavity_mix: f32,

    /// Mean tread block pitch length in metres. Block impacts fire
    /// at `speed / tread_pitch_m` Hz, i.e. 278 Hz at 30 km/h and
    /// 555 Hz at 60 km/h for the 30 mm default — the "rolling pitch"
    /// that listeners use to perceive speed. Typical passenger-car
    /// summer tires have block spacing in the 25–35 mm band
    /// (Sandberg & Ejsmont 2002, Table 4.2).
    pub tread_pitch_m: f32,
    /// Fractional amplitude jitter per impact, in `[0, 1]`. Models
    /// block-to-block contact-pressure variation and manufacturing
    /// tolerance. Typical 0.30 (±30%).
    pub tread_amp_jitter: f32,
    /// Fractional timing jitter per impact, in `[0, 1]`. Models
    /// road-surface irregularity and rubber deformation transients.
    /// Typical 0.05 (±5%).
    pub tread_timing_jitter: f32,
    /// Centre frequency of the tire radial-mode resonator (Hz).
    /// Each tread impact injects an impulse into this bandpass and
    /// the ring-down gives the body of the tread voice. Passenger
    /// tires have their first radial mode in the 250–450 Hz band
    /// (Kropp et al. 2012; Andersson & Kropp 2008). A single peak
    /// captures the perceptually dominant component — additional
    /// modes could be added later if needed.
    pub tread_resonator_hz: f32,
    /// Q of the tire radial-mode resonator. 5–10 is typical for a
    /// passenger tire (Kropp et al. 2012). Higher Q → longer ring
    /// (more "hum" at high speed), lower Q → shorter ring (more
    /// "pop" at low speed).
    pub tread_resonator_q: f32,
    /// Mix level of the tread impact voice in the final sum.
    pub tread_impact_mix: f32,

    /// Centre frequency of the horn-effect peaking EQ (Hz). The
    /// wedge-shaped gap between tire and road behaves as an acoustic
    /// horn that amplifies 700–2000 Hz by up to 15–20 dB (Ronneberger
    /// 1982; Graf et al. 2002 JSV 256(3) "On the horn effect of a
    /// tyre/road interface"). We apply a much gentler +6 dB peak
    /// here — anything closer to the physical value would need the
    /// cabin TL tuned tighter to prevent ringing. The horn stage
    /// runs **before** the cabin TL in the signal chain because the
    /// horn effect is physically produced outside the cabin.
    pub horn_effect_hz: f32,
    /// Q of the horn-effect peak. `1.5` gives a broad peak covering
    /// roughly 1000–2300 Hz at −3 dB relative to the boost.
    pub horn_effect_q: f32,
    /// Gain (dB) of the horn-effect peaking EQ. Positive to boost.
    pub horn_effect_gain_db: f32,

    /// Exponent applied to the `speed / reference_speed_mps` ratio
    /// before scaling the output level. `1.0` is linear, `1.3–1.7`
    /// approximates the subjective "it balloons past 60 km/h" shape.
    pub speed_exponent: f32,
    /// Reference speed at which the source outputs
    /// [`RoadNoiseConfig::level_at_reference`] peak amplitude.
    pub reference_speed_mps: f32,
    /// Peak output level at `reference_speed_mps`.
    pub level_at_reference: f32,
    /// Below this speed the source is muted.
    pub onset_speed_mps: f32,

    /// Cutoff (Hz) of the cabin transmission-loss low-pass applied
    /// after the mix. Road noise is generated **outside** the cabin
    /// and enters through the floor/wheel-well structure, which acts
    /// as a mass-law barrier (Harris & Allen 1985; Rao 1998):
    /// transmission loss rises roughly 6 dB per doubling of frequency
    /// above ~200 Hz, so a 2-pole Butterworth LP around 500 Hz is a
    /// reasonable proxy. Without it the tread-band bandpass (≈900 Hz)
    /// bleeds directly into the cabin at full outside amplitude and
    /// masks the engine during 60–80 km/h cruise. The engine path
    /// has its own interior cabin filter (EQ + reverb) and does not
    /// get this treatment — it is generated inside the cabin.
    pub cabin_tl_cutoff_hz: f32,
    /// Q of the cabin transmission-loss low-pass. `0.707` gives a
    /// Butterworth response (no resonant peak, −12 dB/oct in the
    /// stop-band). Lower values soften the knee further.
    pub cabin_tl_q: f32,
}

impl RoadNoiseConfig {
    /// "Generic compact car on dry asphalt" preset.
    pub fn compact_car() -> Self {
        Self {
            brown_leak: 0.985,
            brown_input_gain: 0.15,
            brown_output_gain: 2.2,
            brown_mix: 0.55,

            tire_cavity_hz: 220.0,
            tire_cavity_q: 6.0,
            tire_cavity_mix: 0.35,

            // 30 mm mean pitch → 555 Hz impact rate at 60 km/h,
            // 278 Hz at 30 km/h. ±30% amp / ±15% timing jitter
            // lines up with production-tire contact-pressure and
            // road-roughness variance reported in Sandberg &
            // Ejsmont (2002, §4.5, Table 4.3) and Andersson & Kropp
            // (2008). The 15% timing figure is high enough to
            // smear the impulse-train comb spectrum into a broad
            // body that the radial-mode resonator can pick up
            // monotonically as speed rises — a tighter jitter
            // creates speed-dependent comb holes where the impact
            // rate skips over the resonator passband.
            tread_pitch_m: 0.030,
            tread_amp_jitter: 0.30,
            tread_timing_jitter: 0.15,
            // First radial mode at 350 Hz, Q=7 → ring time ≈ 6 ms.
            // At 60 km/h (1.8 ms inter-impact) the rings overlap into
            // a continuous "hum"; at 20 km/h (5.4 ms) the individual
            // rings start to emerge as audible "pocks", which is the
            // speed dependence of the rolling-rubber character.
            tread_resonator_hz: 350.0,
            tread_resonator_q: 7.0,
            // Sum across brown / cavity / tread has to not clip when
            // level_at_reference kicks in — 0.18 leaves the tread
            // clearly audible without stomping on the brown rumble.
            tread_impact_mix: 0.18,

            speed_exponent: 1.4,
            reference_speed_mps: 25.0, // ≈ 90 km/h
            level_at_reference: 0.55,
            onset_speed_mps: 0.8,

            // +6 dB at 1500 Hz, Q=1.5. Sits in front of the cabin TL
            // so the boost is mostly removed again by the 500 Hz LP —
            // the audible residual is a small 1–2 kHz emphasis on the
            // impulse attack of each tread impact, which is what the
            // horn-effect literature reports as the perceptual sig.
            horn_effect_hz: 1500.0,
            horn_effect_q: 1.5,
            horn_effect_gain_db: 6.0,

            // 500 Hz / Q=0.707 Butterworth: at 900 Hz ≈ −5 dB,
            // at 1500 Hz ≈ −12 dB; 220 Hz cavity and 350 Hz tread
            // resonator essentially untouched. Pulls the cruise mix
            // out of the range where road was masking the engine.
            cabin_tl_cutoff_hz: 500.0,
            cabin_tl_q: 0.707,
        }
    }
}

/// A single wheel's road-noise source. Construct with
/// [`RoadNoiseSource::new`] supplying a per-wheel seed so that the four
/// wheels of a car sound decorrelated rather than phase-locked.
pub struct RoadNoiseSource {
    cfg: RoadNoiseConfig,
    rng: XorShift32,
    sample_rate: f32,

    brown_state: f32,
    cavity_bpf: Biquad,

    tread_resonator: Biquad,
    /// Normalisation applied to each impulse so the resonator's
    /// peak impulse-response amplitude is 1.0 regardless of the
    /// configured Q / frequency — keeps `tread_impact_mix` stable
    /// if those parameters are tuned later.
    impact_scale: f32,
    samples_until_next_impact: f32,
    pitch_idx: usize,

    horn_eq: Biquad,
    cabin_tl_lpf: Biquad,
}

impl RoadNoiseSource {
    pub fn new(cfg: RoadNoiseConfig, sample_rate: f32, seed: u32) -> Self {
        let cavity_bpf = Biquad::bandpass_0db(cfg.tire_cavity_hz, cfg.tire_cavity_q, sample_rate);
        let tread_resonator =
            Biquad::bandpass_0db(cfg.tread_resonator_hz, cfg.tread_resonator_q, sample_rate);
        let horn_eq = Biquad::peaking_eq(
            cfg.horn_effect_hz,
            cfg.horn_effect_q,
            cfg.horn_effect_gain_db,
            sample_rate,
        );
        let cabin_tl_lpf = Biquad::lowpass(cfg.cabin_tl_cutoff_hz, cfg.cabin_tl_q, sample_rate);

        // Probe the tread resonator with a single impulse and record
        // its peak response so we can scale real impacts to unit
        // peak amplitude. 4096 samples is enough for a Q≈7 BPF to
        // ring out several τ at any reasonable sample rate.
        let impact_scale = {
            let mut probe =
                Biquad::bandpass_0db(cfg.tread_resonator_hz, cfg.tread_resonator_q, sample_rate);
            let mut peak = 0.0_f32;
            let mut x = 1.0_f32;
            for _ in 0..4096 {
                let y = probe.process(x);
                x = 0.0;
                let abs_y = y.abs();
                if abs_y > peak {
                    peak = abs_y;
                }
            }
            if peak > 1e-6 {
                1.0 / peak
            } else {
                1.0
            }
        };

        Self {
            cfg,
            rng: XorShift32::new(seed),
            sample_rate,
            brown_state: 0.0,
            cavity_bpf,
            tread_resonator,
            impact_scale,
            samples_until_next_impact: 0.0,
            pitch_idx: 0,
            horn_eq,
            cabin_tl_lpf,
        }
    }

    pub fn config(&self) -> &RoadNoiseConfig {
        &self.cfg
    }

    /// Advance one audio sample at the given vehicle speed.
    ///
    /// `speed_mps` is clamped to `≥ 0`. Speeds below
    /// [`RoadNoiseConfig::onset_speed_mps`] produce exact silence, so
    /// stationary vehicles do not emit residual noise just because the
    /// audio callback is still ticking.
    #[inline]
    pub fn tick(&mut self, speed_mps: f32) -> f32 {
        let speed = speed_mps.max(0.0);
        if speed < self.cfg.onset_speed_mps {
            return 0.0;
        }

        let white = self.rng.next_white();

        // A5 sidewall structure / low-freq rumble — leaky integrator.
        self.brown_state =
            self.brown_state * self.cfg.brown_leak + white * self.cfg.brown_input_gain;
        let brown = self.brown_state * self.cfg.brown_output_gain;

        // C2 tire cavity standing wave — narrow bandpass on white.
        let cavity = self.cavity_bpf.process(white);

        // A1 tread block impact train — schedule the next impulse
        // from the current speed and the next entry in the non-
        // uniform pitch sequence, then ping the radial-mode
        // resonator. The resonator rings between impacts and the
        // rings overlap at high speed (quasi-continuous "hum") but
        // emerge as discrete pocks at low speed, which gives the
        // rolling-rubber character the Phase 9 bandpass-on-white
        // lacked. Rationale and literature in
        // `docs/investigations/road-noise-rolling-rubber-character.md`.
        self.samples_until_next_impact -= 1.0;
        let excitation = if self.samples_until_next_impact <= 0.0 {
            let pitch = self.cfg.tread_pitch_m * TREAD_PITCH_SEQUENCE[self.pitch_idx];
            self.pitch_idx = (self.pitch_idx + 1) % TREAD_PITCH_SEQUENCE.len();
            let period_samples = (pitch * self.sample_rate / speed).max(2.0);
            let timing_rand = self.rng.next_white() * self.cfg.tread_timing_jitter;
            self.samples_until_next_impact = period_samples * (1.0 + timing_rand);
            let amp_rand = self.rng.next_white() * self.cfg.tread_amp_jitter;
            self.impact_scale * (1.0 + amp_rand)
        } else {
            0.0
        };
        let tread_ring = self.tread_resonator.process(excitation);

        let mixed = brown * self.cfg.brown_mix
            + cavity * self.cfg.tire_cavity_mix
            + tread_ring * self.cfg.tread_impact_mix;

        // C1 horn effect — +6 dB at ~1.5 kHz before any cabin-side
        // attenuation (Graf et al. 2002). Emphasises the broadband
        // initial transient of each tread impact.
        let horn_boosted = self.horn_eq.process(mixed);

        // Mass-law cabin transmission loss — removes the tread-band
        // energy above ~500 Hz that was masking the engine at cruise.
        let transmitted = self.cabin_tl_lpf.process(horn_boosted);

        let ratio = speed / self.cfg.reference_speed_mps.max(1e-3);
        let level = ratio.powf(self.cfg.speed_exponent) * self.cfg.level_at_reference;

        transmitted * level
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    fn rms(samples: &[f32]) -> f64 {
        let mut acc = 0.0_f64;
        for s in samples {
            acc += (*s as f64) * (*s as f64);
        }
        (acc / samples.len() as f64).sqrt()
    }

    #[test]
    fn below_onset_speed_is_silent() {
        let mut src = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0xDEAD);
        for _ in 0..SR as usize {
            let s = src.tick(0.5); // below the 0.8 m/s onset
            assert_eq!(s, 0.0);
        }
    }

    #[test]
    fn reference_speed_produces_audible_output() {
        let mut src = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0xDEAD);
        // Warm up the filters so initial transients settle.
        for _ in 0..2048 {
            src.tick(25.0);
        }
        let mut buf = Vec::with_capacity(SR as usize);
        for _ in 0..SR as usize {
            buf.push(src.tick(25.0));
        }
        let r = rms(&buf);
        assert!(r > 0.03, "reference-speed RMS too low: {r:.4}");
    }

    #[test]
    fn output_level_rises_monotonically_with_speed() {
        let speeds = [5.0_f32, 10.0, 20.0, 40.0];
        let mut rms_values: Vec<f64> = Vec::new();
        for &v in &speeds {
            let mut src = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0xDEAD);
            // Warm-up
            for _ in 0..2048 {
                src.tick(v);
            }
            let mut buf = Vec::with_capacity((SR * 0.2) as usize);
            for _ in 0..(SR * 0.2) as usize {
                buf.push(src.tick(v));
            }
            rms_values.push(rms(&buf));
        }
        for window in rms_values.windows(2) {
            assert!(
                window[1] > window[0],
                "RMS did not grow with speed: {rms_values:?}"
            );
        }
    }

    #[test]
    fn tread_impact_train_produces_output_at_cruise() {
        // Mute brown and cavity so the measurement is purely the
        // tread impact train. At 60 km/h the ring should be audibly
        // non-zero; the exact number depends on the normalization
        // and preset mix level, so the bar is just "clearly above
        // the noise floor".
        let mut cfg = RoadNoiseConfig::compact_car();
        cfg.brown_mix = 0.0;
        cfg.tire_cavity_mix = 0.0;
        let mut src = RoadNoiseSource::new(cfg, SR, 0xFEED);
        for _ in 0..4096 {
            src.tick(16.67);
        }
        let mut buf = Vec::with_capacity(SR as usize);
        for _ in 0..SR as usize {
            buf.push(src.tick(16.67));
        }
        let r = rms(&buf);
        assert!(r > 0.005, "tread impact train RMS too low: {r:.5}");
    }

    #[test]
    fn cabin_transmission_loss_attenuates_tread_band() {
        // Push a 900 Hz sine (the tread-band centre) through the
        // cabin TL biquad from the default preset and verify the
        // response is at least 6 dB down — i.e. the tread-band
        // contribution is actually losing a real amount of energy,
        // not just being nominally filtered. 2-pole Butterworth at
        // 500 Hz gives roughly −10.6 dB at 900 Hz analytically, so
        // we give the assertion a generous margin.
        let cfg = RoadNoiseConfig::compact_car();
        let mut lpf = Biquad::lowpass(cfg.cabin_tl_cutoff_hz, cfg.cabin_tl_q, SR);
        let f = 900.0_f32;
        let inc = TAU * f / SR;
        let mut phase = 0.0_f32;
        // Warm-up
        for _ in 0..4096 {
            let _ = lpf.process(phase.sin());
            phase += inc;
            if phase >= TAU {
                phase -= TAU;
            }
        }
        let mut in_buf = Vec::with_capacity(SR as usize);
        let mut out_buf = Vec::with_capacity(SR as usize);
        for _ in 0..SR as usize {
            let x = phase.sin();
            in_buf.push(x);
            out_buf.push(lpf.process(x));
            phase += inc;
            if phase >= TAU {
                phase -= TAU;
            }
        }
        let r_in = rms(&in_buf);
        let r_out = rms(&out_buf);
        let ratio_db = 20.0 * (r_out / r_in).log10();
        assert!(
            ratio_db < -6.0,
            "cabin TL not attenuating 900 Hz enough: {ratio_db:.2} dB"
        );
    }

    #[test]
    fn different_seeds_produce_decorrelated_outputs() {
        // Two sources with different seeds should not produce identical
        // sample streams at the same input speed.
        let mut a = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0x1111_1111);
        let mut b = RoadNoiseSource::new(RoadNoiseConfig::compact_car(), SR, 0x2222_2222);
        let mut diff_sq = 0.0_f64;
        for _ in 0..4096 {
            let da = a.tick(20.0) as f64;
            let db = b.tick(20.0) as f64;
            diff_sq += (da - db) * (da - db);
        }
        assert!(diff_sq > 0.01, "two seeds produced near-identical output");
    }
}
