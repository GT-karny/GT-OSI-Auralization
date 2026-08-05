//! Spatial audio / binaural rendering.
//!
//! Phase 8a scope: expose a [`Spatializer`] trait and two
//! implementations that can sit between the mono engine chain and the
//! stereo [`audio_engine::AudioEngine`] output:
//!
//! - [`NullSpatializer`] — pass-through; copies the mono input to both
//!   L and R with no processing.
//! - [`SyntheticBinauralHrtf`] — a pure-math HRTF approximation using
//!   the Woodworth ITD formula and a first-order head-shadow ILD. No
//!   external data, no third-party license entanglement, suitable as
//!   the default fallback when a measured HRIR set is not available.
//!
//! Phase 8b will add a [`Spatializer`] impl backed by the HUTUBS HRIR
//! database (CC BY 4.0) via a preprocessed binary format.
//!
//! # Real-time contract
//!
//! Allocation is confined to constructors. `process` is a branchless
//! hot path suitable for the audio callback thread. `set_source_position`
//! can be called from the control thread; writes to the per-ear
//! parameters are single-word and read by the audio thread opportunistically
//! — within this crate the setter mutates `&mut self`, so in practice
//! the caller should invoke it on the same thread that owns the
//! spatializer (inside the generator closure or via interior
//! synchronisation in higher layers).

use std::f32::consts::{PI, TAU};

pub mod decorrelator;
pub use decorrelator::{interaural_coherence, VelvetDecorrelator, LEFT_SEED, RIGHT_SEED};

pub mod source {
    /// A spherical-coordinate source position expressed in the
    /// listener-local frame: `azimuth_rad == 0` is dead ahead with
    /// positive values going to the listener's right, `elevation_rad`
    /// is positive above the horizontal plane, and `distance_m` is the
    /// straight-line distance from the head centre.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct SourcePosition {
        pub azimuth_rad: f32,
        pub elevation_rad: f32,
        pub distance_m: f32,
    }

    impl SourcePosition {
        pub const FRONT: Self = Self {
            azimuth_rad: 0.0,
            elevation_rad: 0.0,
            distance_m: 1.0,
        };
    }
}

pub use source::SourcePosition;

/// Processes one mono input sample per call and produces one stereo
/// `(left, right)` frame. Implementations spatialize the input source
/// according to their current [`SourcePosition`].
pub trait Spatializer: Send {
    /// RT-safe: produce one output frame from one input sample.
    fn process(&mut self, input: f32) -> (f32, f32);

    /// Update the source position. May recompute cached coefficients.
    fn set_source_position(&mut self, pos: SourcePosition);
}

// =====================================================================
// NullSpatializer — bypass
// =====================================================================

/// Pass-through spatializer: the mono input appears identically on both
/// channels regardless of the source position. Useful as a bypass for
/// A/B testing and as a sensible default when no real spatialization
/// is desired.
#[derive(Debug, Default, Clone, Copy)]
pub struct NullSpatializer;

impl Spatializer for NullSpatializer {
    #[inline]
    fn process(&mut self, input: f32) -> (f32, f32) {
        (input, input)
    }

    fn set_source_position(&mut self, _pos: SourcePosition) {}
}

// =====================================================================
// SyntheticBinauralHrtf — Woodworth ITD + head-shadow ILD
// =====================================================================

/// Fractional delay line (linear interpolation) used for
/// interaural-time-difference simulation.
#[derive(Debug)]
struct FractionalDelay {
    buffer: Box<[f32]>,
    write_idx: usize,
    delay_samples: f32,
}

impl FractionalDelay {
    fn new(max_delay_samples: usize) -> Self {
        let n = max_delay_samples.max(4).next_power_of_two();
        Self {
            buffer: vec![0.0; n].into_boxed_slice(),
            write_idx: 0,
            delay_samples: 0.0,
        }
    }

    #[inline]
    fn set_delay(&mut self, samples: f32) {
        // Leave a 2-sample safety margin for the interpolator tail.
        let max = (self.buffer.len() - 2) as f32;
        self.delay_samples = samples.clamp(0.0, max);
    }

    #[inline]
    fn process(&mut self, input: f32) -> f32 {
        self.buffer[self.write_idx] = input;

        let len = self.buffer.len();
        let write_pos = self.write_idx as f32;
        let mut read_pos = write_pos - self.delay_samples;
        if read_pos < 0.0 {
            read_pos += len as f32;
        }
        let idx_int = read_pos.floor() as usize % len;
        let frac = read_pos - read_pos.floor();
        let idx_next = if idx_int + 1 >= len { 0 } else { idx_int + 1 };
        let out = self.buffer[idx_int] * (1.0 - frac) + self.buffer[idx_next] * frac;

        self.write_idx += 1;
        if self.write_idx >= len {
            self.write_idx = 0;
        }
        out
    }
}

/// First-order one-pole lowpass used as the head-shadow filter. The
/// cutoff is tunable so the filter can track the source angle without
/// re-allocating.
#[derive(Debug, Clone, Copy)]
struct OnePoleLpf {
    state: f32,
    alpha: f32,
    sample_rate: f32,
}

impl OnePoleLpf {
    fn new(cutoff_hz: f32, sample_rate: f32) -> Self {
        let mut s = Self {
            state: 0.0,
            alpha: 1.0,
            sample_rate,
        };
        s.set_cutoff(cutoff_hz);
        s
    }

    fn set_cutoff(&mut self, cutoff_hz: f32) {
        let f = cutoff_hz.clamp(20.0, self.sample_rate * 0.45);
        let dt = 1.0 / self.sample_rate;
        let rc = 1.0 / (TAU * f);
        self.alpha = dt / (rc + dt);
    }

    #[inline]
    fn process(&mut self, input: f32) -> f32 {
        self.state += (input - self.state) * self.alpha;
        self.state
    }
}

/// A purely parametric binaural renderer: no measured HRIRs, no
/// external data, just Woodworth's spherical-head ITD formula plus a
/// first-order head-shadow lowpass on the contralateral ear and a
/// 1/distance amplitude falloff.
///
/// The model is intentionally simple — at `azimuth_rad == 0` it is
/// effectively pass-through on both ears. Lateral displacement
/// produces audible delay and high-frequency attenuation on the
/// shadowed ear. Elevation is ignored for now.
pub struct SyntheticBinauralHrtf {
    sample_rate: f32,
    head_radius_m: f32,
    speed_of_sound: f32,

    left_delay: FractionalDelay,
    right_delay: FractionalDelay,
    left_shadow: OnePoleLpf,
    right_shadow: OnePoleLpf,

    position: SourcePosition,
    left_gain: f32,
    right_gain: f32,
}

impl SyntheticBinauralHrtf {
    pub fn new(sample_rate: f32) -> Self {
        Self::with_head(sample_rate, 0.0875, 343.0)
    }

    pub fn with_head(sample_rate: f32, head_radius_m: f32, speed_of_sound: f32) -> Self {
        // Woodworth max ITD is ~ (r/c) * (1 + π/2). Round up and use a
        // ring buffer big enough for at least that plus interpolation
        // slack.
        let max_itd_s = (head_radius_m / speed_of_sound) * (1.0 + PI / 2.0);
        let max_itd_samples = (max_itd_s * sample_rate).ceil() as usize + 4;

        let full_cutoff = 20_000.0_f32.min(sample_rate * 0.45);

        let mut s = Self {
            sample_rate,
            head_radius_m,
            speed_of_sound,
            left_delay: FractionalDelay::new(max_itd_samples),
            right_delay: FractionalDelay::new(max_itd_samples),
            left_shadow: OnePoleLpf::new(full_cutoff, sample_rate),
            right_shadow: OnePoleLpf::new(full_cutoff, sample_rate),
            position: SourcePosition::FRONT,
            left_gain: 1.0,
            right_gain: 1.0,
        };
        s.recompute();
        s
    }

    fn recompute(&mut self) {
        // Normalize azimuth into [-π, π] for stable branching.
        let az = self.position.azimuth_rad.rem_euclid(TAU);
        let az = if az > PI { az - TAU } else { az };

        // Woodworth ITD: Δt = (r/c)·(|az| + sin|az|) for the
        // contralateral ear.
        let abs_az = az.abs();
        let itd_s = (self.head_radius_m / self.speed_of_sound) * (abs_az + abs_az.sin());
        let itd_samples = itd_s * self.sample_rate;

        if az >= 0.0 {
            // Source to the right: left ear gets the delay, right ear
            // hears the direct path.
            self.left_delay.set_delay(itd_samples);
            self.right_delay.set_delay(0.0);
        } else {
            self.left_delay.set_delay(0.0);
            self.right_delay.set_delay(itd_samples);
        }

        // Head-shadow ILD: the contralateral ear loses HF energy as the
        // source moves laterally. Linear in |sin(az)| from a fully open
        // 20 kHz → a shadowed 900 Hz.
        let shadow = abs_az.sin().abs();
        let full_cutoff = 20_000.0_f32.min(self.sample_rate * 0.45);
        let shadowed_cutoff = 900.0_f32;
        let contra_cutoff = full_cutoff - shadow * (full_cutoff - shadowed_cutoff);
        let ipsi_cutoff = full_cutoff;

        if az >= 0.0 {
            self.left_shadow.set_cutoff(contra_cutoff);
            self.right_shadow.set_cutoff(ipsi_cutoff);
        } else {
            self.left_shadow.set_cutoff(ipsi_cutoff);
            self.right_shadow.set_cutoff(contra_cutoff);
        }

        // Distance attenuation: gentle 1/max(d, 0.5) so small distances
        // do not blow up (and 1 m is the reference distance).
        let d = self.position.distance_m.max(0.5);
        let dist_gain = 1.0 / d;

        // Additional ~−3 dB on the shadowed ear from head obstruction.
        let shadow_amp = 1.0 - 0.3 * shadow;
        if az >= 0.0 {
            self.left_gain = dist_gain * shadow_amp;
            self.right_gain = dist_gain;
        } else {
            self.left_gain = dist_gain;
            self.right_gain = dist_gain * shadow_amp;
        }
    }

    pub fn position(&self) -> SourcePosition {
        self.position
    }
}

impl Spatializer for SyntheticBinauralHrtf {
    #[inline]
    fn process(&mut self, input: f32) -> (f32, f32) {
        // ITD: fractional delay per ear.
        let l_itd = self.left_delay.process(input);
        let r_itd = self.right_delay.process(input);
        // ILD: head-shadow LPF per ear.
        let l = self.left_shadow.process(l_itd) * self.left_gain;
        let r = self.right_shadow.process(r_itd) * self.right_gain;
        (l, r)
    }

    fn set_source_position(&mut self, pos: SourcePosition) {
        if self.position != pos {
            self.position = pos;
            self.recompute();
        }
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
    fn null_spatializer_duplicates_mono() {
        let mut s = NullSpatializer;
        let (l, r) = s.process(0.5);
        assert_eq!(l, 0.5);
        assert_eq!(r, 0.5);
    }

    #[test]
    fn synthetic_hrtf_front_center_is_near_passthrough() {
        let mut s = SyntheticBinauralHrtf::new(SR);
        s.set_source_position(SourcePosition {
            azimuth_rad: 0.0,
            elevation_rad: 0.0,
            distance_m: 1.0,
        });

        // Feed a 1 kHz sine for ~50 ms and check that L ≈ R after the
        // very short filter warm-up (the one-pole LPF at 20 kHz barely
        // affects 1 kHz so the channels should match closely).
        let samples_n = (SR * 0.05) as usize;
        let mut l_buf = Vec::with_capacity(samples_n);
        let mut r_buf = Vec::with_capacity(samples_n);
        for i in 0..samples_n {
            let x = (TAU * 1000.0 * i as f32 / SR).sin() * 0.5;
            let (l, r) = s.process(x);
            l_buf.push(l);
            r_buf.push(r);
        }
        // Skip a short warm-up window.
        let tail_l = &l_buf[200..];
        let tail_r = &r_buf[200..];
        let lr = rms(tail_l);
        let rr = rms(tail_r);
        assert!(
            (lr - rr).abs() < 0.01,
            "front-center should be near-symmetric: L={lr:.4} R={rr:.4}"
        );
    }

    #[test]
    fn synthetic_hrtf_right_source_delays_left_ear() {
        // A 90° source (hard right) must delay and attenuate the LEFT
        // ear relative to the right ear.
        let mut s = SyntheticBinauralHrtf::new(SR);
        s.set_source_position(SourcePosition {
            azimuth_rad: PI / 2.0,
            elevation_rad: 0.0,
            distance_m: 1.0,
        });

        // Feed a brief impulse followed by silence; observe the
        // difference between the two channels.
        let (l0, r0) = s.process(1.0);
        let mut l_sq = (l0 * l0) as f64;
        let mut r_sq = (r0 * r0) as f64;
        for _ in 0..200 {
            let (l, r) = s.process(0.0);
            l_sq += (l * l) as f64;
            r_sq += (r * r) as f64;
        }
        // The right-ear path has higher energy (no delay, no shadowing).
        assert!(
            r_sq > l_sq,
            "right-side source: r_sq={r_sq:.6} should exceed l_sq={l_sq:.6}"
        );
    }

    #[test]
    fn synthetic_hrtf_distance_attenuates_both_ears() {
        let mut near = SyntheticBinauralHrtf::new(SR);
        near.set_source_position(SourcePosition {
            azimuth_rad: 0.0,
            elevation_rad: 0.0,
            distance_m: 1.0,
        });
        let mut far = SyntheticBinauralHrtf::new(SR);
        far.set_source_position(SourcePosition {
            azimuth_rad: 0.0,
            elevation_rad: 0.0,
            distance_m: 4.0,
        });

        let samples_n = (SR * 0.02) as usize;
        let mut near_buf = Vec::new();
        let mut far_buf = Vec::new();
        for i in 0..samples_n {
            let x = (TAU * 440.0 * i as f32 / SR).sin() * 0.5;
            let (_, r_near) = near.process(x);
            let (_, r_far) = far.process(x);
            near_buf.push(r_near);
            far_buf.push(r_far);
        }
        let near_rms = rms(&near_buf[100..]);
        let far_rms = rms(&far_buf[100..]);
        // 4× distance should attenuate by close to 4× (1/r law).
        assert!(
            near_rms > far_rms * 3.0,
            "expected ~4× amplitude ratio, got near={near_rms:.4} far={far_rms:.4}"
        );
    }
}
