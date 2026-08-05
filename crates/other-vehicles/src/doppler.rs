//! Distance-based variable delay line for Doppler pitch shifting.
//!
//! The delay is computed directly from the source distance: as the
//! source approaches, the propagation delay shrinks and the output
//! "speeds up" (pitch rises). As the source recedes, the delay grows
//! and the output slows (pitch drops). This produces the classical
//! Doppler frequency shift without the cumulative-drift problems of a
//! velocity-only variable-rate reader.

/// Ring-buffer length. Covers distances up to ~220 m at 48 kHz
/// (220 / 343 * 48000 ≈ 30,787 samples).
const BUFFER_LEN: usize = 32_000;

/// Doppler delay line with Hermite-interpolated distance-based delay.
///
/// Per-sample operation:
/// 1. Write input at the write head.
/// 2. Compute target delay from `distance / speed_of_sound * sr`.
/// 3. Smooth the delay via a 1-pole IIR to avoid clicks.
/// 4. Read from `write_head - delay` with cubic interpolation.
pub struct DopplerLine {
    buffer: Box<[f32; BUFFER_LEN]>,
    write_idx: usize,
    /// Total samples written (monotonically increasing).
    write_count: u64,
    /// Current smoothed delay in samples.
    delay: f64,
    /// Smoothing coefficient for delay changes.
    smooth_alpha: f64,
    /// `sample_rate / speed_of_sound` — cached multiplier.
    sr_over_c: f64,
}

impl DopplerLine {
    pub fn new(sample_rate: f32, speed_of_sound: f32) -> Self {
        // Smoothing time constant ~1ms for fast Doppler response
        // without clicks.
        let tau_samples = 0.001 * sample_rate as f64;
        let smooth_alpha = 1.0 - (-1.0 / tau_samples.max(1.0)).exp();

        Self {
            buffer: Box::new([0.0; BUFFER_LEN]),
            write_idx: 0,
            write_count: 0,
            delay: 2.0, // minimal initial delay
            smooth_alpha,
            sr_over_c: sample_rate as f64 / speed_of_sound as f64,
        }
    }

    /// Reset delay state for slot reassignment. Does NOT zero the
    /// buffer — the fade-in handles the transition, and clearing
    /// 128 KB on the audio thread would violate the RT contract.
    pub fn reset(&mut self) {
        self.delay = 2.0;
    }

    /// Process one sample through the Doppler delay.
    ///
    /// `distance_m` is the current source-to-listener distance.
    /// As the source approaches (distance shrinks), the output is
    /// pitched up; as it recedes (distance grows), pitched down.
    #[inline]
    pub fn process(&mut self, input: f32, distance_m: f32) -> f32 {
        // Write input to ring buffer
        self.buffer[self.write_idx] = input;
        self.write_idx = (self.write_idx + 1) % BUFFER_LEN;
        self.write_count += 1;

        // Target delay from propagation distance
        let target =
            (distance_m.max(0.0) as f64 * self.sr_over_c).clamp(2.0, (BUFFER_LEN - 4) as f64);

        // Smooth delay to avoid clicks
        self.delay += (target - self.delay) * self.smooth_alpha;

        // Read from ring buffer with Hermite interpolation
        let read_f = self.write_count as f64 - self.delay;
        let buf_pos = read_f.rem_euclid(BUFFER_LEN as f64);
        let idx = buf_pos as usize;
        let frac = (buf_pos - idx as f64) as f32;

        let im1 = self.buffer[(idx + BUFFER_LEN - 1) % BUFFER_LEN];
        let i0 = self.buffer[idx % BUFFER_LEN];
        let i1 = self.buffer[(idx + 1) % BUFFER_LEN];
        let i2 = self.buffer[(idx + 2) % BUFFER_LEN];

        // Hermite cubic interpolation
        let c0 = i0;
        let c1 = 0.5 * (i1 - im1);
        let c2 = im1 - 2.5 * i0 + 2.0 * i1 - 0.5 * i2;
        let c3 = 0.5 * (i2 - im1) + 1.5 * (i0 - i1);

        ((c3 * frac + c2) * frac + c1) * frac + c0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    /// Feed a sine at a fixed or changing distance, count zero
    /// crossings to estimate output frequency.
    fn measure_freq_distance(
        dl: &mut DopplerLine,
        freq: f32,
        sr: f32,
        distance_fn: impl Fn(usize) -> f32,
        warmup: usize,
        measure: usize,
    ) -> f32 {
        for i in 0..warmup {
            let t = i as f32 / sr;
            let s = (2.0 * std::f32::consts::PI * freq * t).sin();
            dl.process(s, distance_fn(i));
        }
        let mut prev = 0.0_f32;
        let mut crossings = 0u32;
        for i in warmup..(warmup + measure) {
            let t = i as f32 / sr;
            let s = (2.0 * std::f32::consts::PI * freq * t).sin();
            let out = dl.process(s, distance_fn(i));
            if out * prev < 0.0 {
                crossings += 1;
            }
            prev = out;
        }
        crossings as f32 / 2.0 / (measure as f32 / sr)
    }

    #[test]
    fn static_distance_preserves_frequency() {
        let mut dl = DopplerLine::new(SR, 343.0);
        // At 5m: delay ≈ 700 samples. Warmup 2000 is sufficient.
        let estimated = measure_freq_distance(&mut dl, 440.0, SR, |_| 5.0, 2000, 44_000);
        let error_pct = ((estimated - 440.0) / 440.0 * 100.0).abs();
        assert!(
            error_pct < 2.0,
            "static distance should preserve freq: got {estimated:.1} Hz ({error_pct:.1}% error)"
        );
    }

    #[test]
    fn approaching_source_raises_pitch() {
        let mut dl = DopplerLine::new(SR, 343.0);
        // Source approaching at 30 m/s from 50m.
        // At 50m: delay ≈ 7000 samples. Warmup 10000 is sufficient.
        let estimated = measure_freq_distance(
            &mut dl,
            440.0,
            SR,
            |i| (50.0 - 30.0 * (i as f32 / SR)).max(1.0),
            10_000,
            20_000,
        );
        assert!(
            estimated > 440.0 * 1.02,
            "approaching should raise pitch: got {estimated:.1} Hz"
        );
    }

    #[test]
    fn receding_source_lowers_pitch() {
        let mut dl = DopplerLine::new(SR, 343.0);
        // Source receding at 30 m/s from 5m.
        // At 5m: delay ≈ 700 samples. Warmup 2000 is sufficient.
        let estimated = measure_freq_distance(
            &mut dl,
            440.0,
            SR,
            |i| 5.0 + 30.0 * (i as f32 / SR),
            2000,
            20_000,
        );
        assert!(
            estimated < 440.0 * 0.98,
            "receding should lower pitch: got {estimated:.1} Hz"
        );
    }
}
