//! Phase 9 macro modulation: asymmetric soft clipper, crest-factor
//! floor, firing-onset rise, slow-AM envelope modulation, idle-hunt
//! firing-rate wobble, AR(1) per-cylinder jitter autocorrelation,
//! idle-gate suppression outside idle.

use super::*;

#[test]
fn asymmetric_clipper_adds_even_harmonics_to_a_sine() {
    // Run a pure 100 Hz sine through the asymmetric tanh helper
    // and use a single-bin DFT projection to measure the exact
    // magnitude at 200 Hz (2nd = even) and 300 Hz (3rd = odd).
    // Symmetric tanh produces strictly odd harmonics, so the
    // 200 Hz bin should be many orders of magnitude smaller
    // than 300 Hz. Asymmetry of 0.15 must lift the 200 Hz bin
    // to a clearly detectable level.
    let n = SR as usize;
    let drive = 0.9_f32;
    let f = 100.0_f32;

    let mut sym_samples = Vec::with_capacity(n);
    let mut asym_samples = Vec::with_capacity(n);
    for i in 0..n {
        let t = i as f32 / SR;
        let x = (TAU * f * t).sin() * drive;
        sym_samples.push(asymmetric_tanh(x, 0.0));
        asym_samples.push(asymmetric_tanh(x, 0.15));
    }

    let sym_2f = bin_magnitude(&sym_samples, 200.0, SR);
    let sym_3f = bin_magnitude(&sym_samples, 300.0, SR);
    let asym_2f = bin_magnitude(&asym_samples, 200.0, SR);
    let asym_3f = bin_magnitude(&asym_samples, 300.0, SR);

    // Symmetric tanh: 2nd harmonic is theoretically zero. The
    // observed residue is only rounding noise, so `sym_2f` must
    // be tiny next to `sym_3f`.
    assert!(
        sym_2f < sym_3f * 0.01,
        "symmetric tanh leaks into 2·f: sym_2f={sym_2f:.6} sym_3f={sym_3f:.6}"
    );
    // Asymmetric clip must lift 2·f by orders of magnitude.
    assert!(
        asym_2f > sym_2f * 100.0,
        "asymmetry failed to inject even harmonics: sym_2f={sym_2f:.6} asym_2f={asym_2f:.6}"
    );
    // Odd harmonics must remain — the asymmetry is additive.
    assert!(
        asym_3f > sym_3f * 0.5,
        "asymmetric path lost its odd-harmonic base: sym_3f={sym_3f:.6} asym_3f={asym_3f:.6}"
    );
}

#[test]
fn phase9_output_clears_impulsive_crest_factor_floor() {
    // Phase 9 Change 1 core success criterion: removing the post-mix
    // `asymmetric_tanh` must keep the output's crest factor far away
    // from the sine-wave/processed-music territory the memo estimated
    // it had collapsed into (~1.7 dB). This is a tripwire on
    // regressions that reintroduce a hard post-mix nonlinearity.
    //
    // The figure computed here is the **sustained** crest factor
    // (whole-buffer peak / whole-buffer RMS, broadband, unweighted) —
    // *not* the Starck & Pekkarinen (1987) instantaneous ≥ 15 dB
    // threshold this comment used to cite for it. The two are
    // different measurements; see `tests/crest_factor.rs` and
    // `docs/investigations/engine-order-am-roughness-t3.md` §12.
    //
    // CF-1: this used to check 900 rpm alone, which left the whole
    // rpm × load surface unguarded — §9.7 of that document. The grid
    // below spans idle to redline at both a light-cruise and a
    // full-throttle load. Floors are deliberately coarse tripwires,
    // not the shipped curve: the shipped curve and its degradation
    // guard live in `crest_factor::recorded_crest_factor_curve_has_not_degraded`.
    // 10 dB clears every measured point (the worst, 3000 rpm at WOT,
    // sits at 11.3 dB) while still being ~8 dB above the value a
    // reinstated bus tanh would produce.
    const FLOOR_DB: f64 = 10.0;
    // The original 900 rpm / zero-load point keeps its stricter
    // historical bar so this test is a strict superset of the one it
    // replaces.
    const IDLE_FLOOR_DB: f64 = 13.0;

    let grid: &[(f32, f32, f64)] = &[
        (900.0, 0.0, IDLE_FLOOR_DB),
        (800.0, 0.25, FLOOR_DB),
        (1200.0, 0.25, FLOOR_DB),
        (2000.0, 0.25, FLOOR_DB),
        (3000.0, 0.25, FLOOR_DB),
        (5000.0, 0.25, FLOOR_DB),
        (7000.0, 0.25, FLOOR_DB),
        (800.0, WOT, FLOOR_DB),
        (1200.0, WOT, FLOOR_DB),
        (2000.0, WOT, FLOOR_DB),
        (3000.0, WOT, FLOOR_DB),
        (5000.0, WOT, FLOOR_DB),
        (7000.0, WOT, FLOOR_DB),
    ];

    for &(rpm, load, floor_db) in grid {
        let mut synth = IceAdditiveSynth::new(IceConfig::i4_na(), SR);
        // Warm up past filter transients and the idle-mod gate rise
        // (≈ 1 s at 900 rpm / 0 load from a fresh detector).
        for _ in 0..((SR * 1.5) as usize) {
            synth.tick(rpm, load);
        }
        let buf: Vec<f32> = (0..SR as usize).map(|_| synth.tick(rpm, load)).collect();
        let peak = buf.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
        let rms = (buf.iter().map(|s| (*s as f64).powi(2)).sum::<f64>() / buf.len() as f64).sqrt();
        assert!(
            rms > 1e-4,
            "output is silent at rpm={rpm} load={load}: rms={rms:.6}"
        );
        let crest_db = 20.0 * ((peak as f64) / rms).log10();
        assert!(
            crest_db >= floor_db,
            "Phase 9: sustained crest factor at rpm={rpm} load={load} is {crest_db:.2} dB, \
             below the {floor_db:.1} dB floor (peak={peak:.4} rms={rms:.4})"
        );
    }
}

#[test]
fn phase9_firing_onset_rises_above_interfiring_floor() {
    // Phase 9 Change 4 success criterion: each firing event
    // must lift the amplitude envelope sharply above the
    // inter-firing floor. Rylander 2020 reports impulsiveness
    // annoyance starts at onset rate ≥ 15 dB/s; Caetano 2020
    // classifies attack times ≤ 10 ms as "percussive". At
    // 900 rpm I4 → f_fire = 30 Hz → firing period 33 ms, so
    // firings are well-separated and the 5 ms window
    // immediately after a firing event is almost entirely
    // driven by the Dirac body-bank excitation + pulse burst +
    // injector click. Silence every continuous voice so the
    // inter-firing "floor" is as low as possible; then measure
    // the ratio between the peak sample in the first 5 ms and
    // the RMS of the last 10 ms of the previous firing period
    // (the tail/baseline).
    let mut cfg = IceConfig::i4_na();
    cfg.intake_mix = 0.0;
    cfg.mech_mix = 0.0;
    cfg.combustion_noise_mix = 0.0;
    cfg.body_pink_excite_mix = 0.0;
    // Silence the continuous tonal voice by zeroing the
    // harmonic stack; the exhaust comb then has no drive
    // either, so the continuous bus is effectively zero. The
    // transient bus still fires through body-bank + burst +
    // click, which is exactly what the onset-rate measurement
    // wants to see.
    for a in cfg.harmonic_amplitudes.iter_mut() {
        *a = 0.0;
    }
    cfg.half_order_amplitudes.clear();
    // Macro modulation would drift firing timing across the
    // 5 ms window; disable it so the peak lands deterministically.
    cfg.idle_hunt_depth = 0.0;
    cfg.slow_am_depth = 0.0;

    let rpm = 900.0;
    // I4 at 900 rpm → firing period = 3200 samples @ 48 kHz.
    let firing_period = 3200_usize;
    let window_5ms = (SR * 0.005) as usize;
    let window_10ms = (SR * 0.010) as usize;

    let mut synth = IceAdditiveSynth::new(cfg, SR);
    // Warm up well past the limiter + body-bank transient response.
    for _ in 0..(SR as usize) {
        synth.tick(rpm, 0.0);
    }
    // Capture four firing periods.
    let buf: Vec<f32> = (0..firing_period * 4)
        .map(|_| synth.tick(rpm, 0.0))
        .collect();

    // Find the sample of maximum absolute amplitude — that is
    // the onset of whichever firing landed best. Walk 5 ms
    // forward from the start of its firing window to find the
    // peak, and 10 ms backward to sample the baseline.
    let (peak_idx, _) = buf
        .iter()
        .enumerate()
        .fold((0_usize, 0.0_f32), |(mi, mv), (i, &s)| {
            if s.abs() > mv {
                (i, s.abs())
            } else {
                (mi, mv)
            }
        });
    // Assume the firing window starts at most 5 ms before the peak.
    let onset_start = peak_idx.saturating_sub(window_5ms);
    let baseline_start = onset_start.saturating_sub(window_10ms);
    let baseline = &buf[baseline_start..onset_start];
    let onset = &buf[onset_start..(onset_start + window_5ms).min(buf.len())];
    let baseline_rms = (baseline.iter().map(|&s| (s as f64).powi(2)).sum::<f64>()
        / baseline.len().max(1) as f64)
        .sqrt();
    let onset_peak = onset.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
    let rise_db = 20.0 * ((onset_peak as f64) / baseline_rms.max(1e-9)).log10();
    assert!(
        rise_db >= 12.0,
        "Phase 9: firing onset rise {rise_db:.2} dB < 12 dB percussive floor \
         (onset_peak={onset_peak:.4} baseline_rms={baseline_rms:.4})"
    );
}

#[test]
fn phase9_slow_am_modulates_rms_envelope_in_fluctuation_band() {
    // Phase 9 Change 3: the slow-AM LFO at `slow_am_hz` must
    // inject visible 1–4 Hz amplitude modulation into the
    // output. Compare two synths: one with `slow_am_depth = 0`
    // (no LFO) and one with the preset default (m ≈ 0.22). Run
    // at steady idle so no other slow drift is present; compute
    // short-window RMS envelopes and measure their standard
    // deviation. The deeper envelope (AM on) should have a
    // clearly larger stdev / mean.
    let make = |depth: f32| {
        let mut cfg = IceConfig::i4_na();
        cfg.slow_am_depth = depth;
        cfg.idle_hunt_depth = 0.0;
        cfg.amp_jitter_ar1_coef = 0.0;
        // Phase 10 Step C raised freq_jitter_depth and the body
        // pink-noise excitation bed. Both add broadband envelope
        // variance to the RMS measurement that is unrelated to
        // the slow-AM LFO this test is trying to isolate. Zero
        // them here so `off_ratio` falls back to its pre-Step-C
        // "residual firing ripple only" baseline (< 0.1) and
        // the 1.5× on/off separation holds cleanly.
        cfg.freq_jitter_depth = 0.0;
        cfg.body_pink_excite_mix = 0.0;
        cfg
    };
    let mut off = IceAdditiveSynth::new(make(0.0), SR);
    let mut on = IceAdditiveSynth::new(make(0.30), SR);
    // Phase 9 (revised): the idle-mod gate needs ~0.5 s of
    // stable idle plus ~0.45 s of crossfade to fully open.
    // Warm up 1.5 s to guarantee the gate is at 1.0 before
    // the measurement starts.
    for _ in 0..((SR * 1.5) as usize) {
        off.tick(900.0, 0.0);
        on.tick(900.0, 0.0);
    }
    let n = (SR * 2.0) as usize;
    let off_buf: Vec<f32> = (0..n).map(|_| off.tick(900.0, 0.0)).collect();
    let on_buf: Vec<f32> = (0..n).map(|_| on.tick(900.0, 0.0)).collect();

    // 50 ms RMS envelope — short enough to track a 2.5 Hz LFO
    // but long enough to average out firing-rate ripple (900 rpm
    // I4 firing rate = 30 Hz → 30 ms period).
    let env_of = |buf: &[f32]| -> Vec<f64> {
        let win = (SR * 0.050) as usize;
        let mut env = Vec::with_capacity(buf.len() / win);
        for chunk in buf.chunks(win) {
            let rms = (chunk.iter().map(|&s| (s as f64).powi(2)).sum::<f64>() / chunk.len() as f64)
                .sqrt();
            env.push(rms);
        }
        env
    };
    let off_env = env_of(&off_buf);
    let on_env = env_of(&on_buf);
    let stats = |v: &[f64]| -> (f64, f64) {
        let mean = v.iter().sum::<f64>() / v.len() as f64;
        let var = v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / v.len() as f64;
        (mean, var.sqrt())
    };
    let (off_mean, off_std) = stats(&off_env);
    let (on_mean, on_std) = stats(&on_env);
    let off_ratio = off_std / off_mean.max(1e-9);
    let on_ratio = on_std / on_mean.max(1e-9);
    // The AM-on signal should have visibly more envelope swing
    // than the AM-off signal. 1.5× is a conservative floor —
    // at m = 0.30 the expected on_ratio is ≈ 0.30/√2 ≈ 0.21
    // (sine RMS / mean) while off_ratio is just the residual
    // firing ripple and random drift, typically < 0.08.
    assert!(
        on_ratio > off_ratio * 1.5,
        "Phase 9: slow-AM failed to deepen envelope — off_ratio={off_ratio:.3} on_ratio={on_ratio:.3}"
    );
}

#[test]
fn phase9_idle_hunt_lfo_wobbles_firing_rate() {
    // Phase 9 Change 3: the idle-hunting LFO must drift f_fire
    // at `idle_hunt_hz` by ±`idle_hunt_depth`. The cleanest
    // observable is the spread of *instantaneous* firing
    // periods — with the LFO off every period is exactly
    // `sample_rate / f_fire`, while with the LFO on
    // consecutive periods fluctuate by ±percent.
    //
    // The measurement must start from a known firing boundary
    // so the first "interval" is a full period — warm-up leaves
    // `firing_phase` at an arbitrary point inside the current
    // cycle, so starting measurement at i=0 gives a spurious
    // short first interval that dominates the variance. We
    // spin until we see the next firing, then count samples
    // between subsequent increments.
    let capture_intervals = |depth: f32| -> Vec<usize> {
        let mut cfg = IceConfig::i4_na();
        cfg.idle_hunt_depth = depth;
        cfg.freq_jitter_depth = 0.0;
        cfg.amp_jitter_depth = 0.0;
        cfg.amp_jitter_ar1_coef = 0.0;
        cfg.slow_am_depth = 0.0;
        let mut synth = IceAdditiveSynth::new(cfg, SR);
        let rpm = 900.0;
        // Phase 9 (revised): wait for the idle-mod gate to open.
        // 1.5 s covers the ~0.5 s stable-timer fill plus the
        // ~0.45 s gate crossfade with margin.
        for _ in 0..((SR * 1.5) as usize) {
            synth.tick(rpm, 0.0);
        }
        // Sync to the next firing boundary.
        let start_firings = synth.total_firings();
        loop {
            synth.tick(rpm, 0.0);
            if synth.total_firings() > start_firings {
                break;
            }
        }
        // Now count samples between successive firings.
        let want = 120_usize;
        let mut intervals = Vec::with_capacity(want);
        let mut samples_since = 0_usize;
        let mut prev_firings = synth.total_firings();
        while intervals.len() < want {
            synth.tick(rpm, 0.0);
            samples_since += 1;
            let f = synth.total_firings();
            if f != prev_firings {
                intervals.push(samples_since);
                samples_since = 0;
                prev_firings = f;
            }
        }
        intervals
    };
    let flat = capture_intervals(0.0);
    let hunted = capture_intervals(0.025);
    let stdev = |v: &[usize]| -> f64 {
        let mean = v.iter().map(|x| *x as f64).sum::<f64>() / v.len() as f64;
        (v.iter().map(|x| (*x as f64 - mean).powi(2)).sum::<f64>() / v.len() as f64).sqrt()
    };
    let flat_std = stdev(&flat);
    let hunt_std = stdev(&hunted);
    // At 900 rpm I4 → f_fire = 60 Hz → 800-sample period at
    // 48 kHz. With the LFO off, intervals sit within ±1 sample
    // of 800 (integer quantisation from the phase wrap), so
    // `flat_std` should be well under 1. With the LFO on at
    // ±2.5% rpm, intervals swing by ±20 samples, and the 0.7 Hz
    // LFO period (≈ 1.4 s) covers at least one full cycle
    // across the 120-firing capture, so `hunt_std` should be at
    // least ~10.
    assert!(
        flat_std < 2.0,
        "Phase 9: flat firing-interval stdev should be ≈0, got {flat_std:.2}"
    );
    assert!(
        hunt_std > 8.0 && hunt_std > flat_std * 5.0,
        "Phase 9: idle-hunt LFO failed to broaden firing-interval spread \
         (flat={flat_std:.2} hunted={hunt_std:.2})"
    );
}

#[test]
fn phase9_ar1_amp_jitter_produces_engine_cycle_autocorrelation() {
    // Phase 9 Change 3: switching the per-firing amp jitter from
    // iid to AR(1) per-cylinder must produce a positive peak in
    // the cycle-scale autocorrelation of the per-firing peak
    // amplitude sequence. Concretely: strip every voice except
    // the harmonic stack + pulse envelope, then measure the
    // lag-n_cyl autocorrelation of the per-firing peak series
    // with ρ = 0 (iid baseline) vs ρ = 0.8 (strong AR(1)).
    // The AR(1) version should have a clearly higher lag-n_cyl
    // autocorrelation because each cylinder's amp state drifts
    // slowly rather than jumping randomly each firing.
    let per_firing_peaks = |rho: f32| -> Vec<f32> {
        let mut cfg = IceConfig::i4_na();
        cfg.intake_mix = 0.0;
        cfg.mech_mix = 0.0;
        cfg.combustion_noise_mix = 0.0;
        cfg.pulse_burst_mix = 0.0;
        cfg.injector_click_mix = 0.0;
        cfg.exhaust_wet = 0.0;
        cfg.body_pink_excite_mix = 0.0;
        cfg.crackle_level = 0.0;
        cfg.idle_hunt_depth = 0.0;
        cfg.slow_am_depth = 0.0;
        cfg.freq_jitter_depth = 0.0;
        cfg.amp_jitter_depth = 0.10;
        cfg.amp_jitter_ar1_coef = rho;
        cfg.waveshaper_asymmetry = 0.0;
        // The safety-net limiter at threshold 1.62 would clamp
        // every firing peak to a constant, nullifying any
        // cyl_amp_mult variation. Disable it here — the test
        // measures the autocorrelation of per-firing peaks,
        // which requires the jitter to actually modulate the
        // output level.
        cfg.limiter_threshold = 1_000_000.0;
        for a in cfg.half_order_amplitudes.iter_mut() {
            *a = 0.0;
        }
        // Single harmonic so the per-firing peak is a clean
        // function of cyl_amp_mult · cyl_bias.
        for a in cfg.harmonic_amplitudes.iter_mut() {
            *a = 0.0;
        }
        cfg.harmonic_amplitudes[0] = 1.0;
        let mut synth = IceAdditiveSynth::new(cfg, SR);
        // Warm up past the AR(1) ramp-in.
        for _ in 0..(SR as usize / 2) {
            synth.tick(1200.0, WOT);
        }
        // Chunk by firing period (I4 1200 rpm → 1200 samples) and
        // record the peak of each chunk.
        let firings = 128_usize;
        let period = 1200_usize;
        let mut peaks = Vec::with_capacity(firings);
        for _ in 0..firings {
            let buf: Vec<f32> = (0..period).map(|_| synth.tick(1200.0, WOT)).collect();
            let peak = buf.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
            peaks.push(peak);
        }
        peaks
    };
    let autocorr_lag = |v: &[f32], lag: usize| -> f64 {
        let mean = v.iter().map(|x| *x as f64).sum::<f64>() / v.len() as f64;
        let centred: Vec<f64> = v.iter().map(|x| *x as f64 - mean).collect();
        let var = centred.iter().map(|x| x * x).sum::<f64>() / centred.len() as f64;
        let num = (lag..centred.len())
            .map(|i| centred[i] * centred[i - lag])
            .sum::<f64>()
            / (centred.len() - lag) as f64;
        num / var.max(1e-12)
    };
    let iid = per_firing_peaks(0.0);
    let ar1 = per_firing_peaks(0.85);
    // At n_cyl = 4 the per-firing series is `cyl0 cyl1 cyl2 cyl3
    // cyl0 cyl1 …`. Each cylinder's AR(1) state is independent
    // of the others, so the lag-4 autocorrelation is exactly
    // the AR(1) one-step coefficient (≈ 0.85 at ρ = 0.85). The
    // iid baseline has lag-4 autocorrelation ≈ 0 plus a small
    // residue from the fixed `cyl_bias` pattern that repeats
    // every 4 firings — this residue is identical in both
    // series, so it cancels in the comparison below.
    let iid_ac = autocorr_lag(&iid, 4);
    let ar1_ac = autocorr_lag(&ar1, 4);
    assert!(
        ar1_ac > iid_ac + 0.20,
        "Phase 9: AR(1) jitter failed to lift cycle-scale autocorrelation \
         (iid={iid_ac:.3} ar1={ar1_ac:.3})"
    );
}

#[test]
fn phase9_idle_gate_silences_macro_modulation_outside_idle() {
    // Phase 9 (revised) Change: the idle-mod gate must close the
    // slow-AM and idle-hunt LFOs whenever the synth is not in a
    // stable idle state. Compare the normalized envelope
    // variation of the output at (a) stable idle (900 rpm,
    // load 0) vs (b) cruising (3000 rpm, load 0.5) using the
    // *same* config. If the gate works, (a) shows visible 2.5
    // Hz AM envelope drift while (b) is effectively flat.
    let measure_env_ratio = |rpm: f32, load: f32| -> f64 {
        let cfg = IceConfig::i4_na();
        let mut synth = IceAdditiveSynth::new(cfg, SR);
        // Warm up 2 s so the idle detector and limiter both
        // reach steady state.
        for _ in 0..((SR * 2.0) as usize) {
            synth.tick(rpm, load);
        }
        let n = (SR * 2.0) as usize;
        let buf: Vec<f32> = (0..n).map(|_| synth.tick(rpm, load)).collect();
        let win = (SR * 0.050) as usize;
        let env: Vec<f64> = buf
            .chunks(win)
            .map(|chunk| {
                (chunk.iter().map(|&s| (s as f64).powi(2)).sum::<f64>() / chunk.len() as f64).sqrt()
            })
            .collect();
        let mean = env.iter().sum::<f64>() / env.len() as f64;
        let var = env.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / env.len() as f64;
        var.sqrt() / mean.max(1e-9)
    };
    let idle = measure_env_ratio(900.0, 0.0);
    let cruise = measure_env_ratio(3000.0, 0.5);
    // At idle with gate open, the slow-AM LFO of m = 0.13
    // gives envelope ratio ≈ 0.13 / √2 ≈ 0.09 on top of
    // whatever baseline the firing ripple contributes. At
    // cruise the gate is fully closed and the ratio should
    // collapse to pure firing-ripple levels (< 0.03 typical).
    // 1.6× margin catches any leakage through the gate without
    // being over-sensitive to noise.
    assert!(
        idle > cruise * 1.6,
        "Phase 9 (revised): idle gate failed to suppress AM at cruise — \
         idle_ratio={idle:.3} cruise_ratio={cruise:.3}"
    );
}
