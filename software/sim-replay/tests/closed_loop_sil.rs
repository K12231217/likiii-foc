//! 闭环物理 SIL 的行为门禁：收敛、消融、包线边界、故障分离与 CSV 往返。
use algorithms::TlsGateStatus;
use sim_replay::{
    classify_operating_regime, frames_from_csv, frames_to_csv, render_sim_params_json,
    replay_trace, run_closed_loop, verify_sim_params_json, ClosedLoopConfig, ClosedLoopReport,
    GainStep, OperatingRegime, SpeedMode, CONVERGENCE_PPM, T_PWM_S,
};
fn run(config: &ClosedLoopConfig) -> ClosedLoopReport {
    run_closed_loop(config).unwrap_or_else(|error| panic!("closed loop failed: {error}"))
}
fn tuned(rpm: f64, iq: f64) -> ClosedLoopConfig {
    let mut config = ClosedLoopConfig::nominal();
    config.record_frames = false;
    config.speed = SpeedMode::FixedMechRpm(rpm);
    config.iq_ref_a = iq;
    config
}
fn assert_finite(report: &ClosedLoopReport) {
    assert!(
        report.iq_mean_a.is_finite()
            && report.iq_rms_error_a.is_finite()
            && report.iq_h2_after_a.is_finite()
            && report.final_speed_mech_rpm.is_finite()
            && report.duty_peak.is_finite(),
        "non-finite metric: {report:?}"
    );
}
#[test]
fn nominal_closed_loop_converges_and_suppresses_second_harmonic() {
    let enabled = tuned(120.0, 0.7);
    let mut disabled = enabled;
    disabled.enable_tls = false;
    let with_tls = run(&enabled);
    let without_tls = run(&disabled);
    assert_finite(&with_tls);
    assert!(with_tls.promotions > 0, "{:?}", with_tls.status_counts);
    assert!(with_tls.max_gain_error_ppm <= CONVERGENCE_PPM);
    assert!(with_tls.convergence_tick.is_some());
    assert_eq!(with_tls.trip_count, 0);
    assert!(
        with_tls.iq_h2_after_a < 0.006 && with_tls.iq_h2_after_a < 0.4 * without_tls.iq_h2_after_a,
        "on={} off={}",
        with_tls.iq_h2_after_a,
        without_tls.iq_h2_after_a
    );
    assert!(without_tls.iq_h2_after_a > 0.005);
    assert!((with_tls.iq_mean_a - enabled.iq_ref_a).abs() < 0.05);
    let starved = run(&tuned(200.0, 0.9));
    assert_eq!(starved.promotions, 0);
    assert!(starved.three_of_three_ticks * 10 < starved.ticks);
    assert_eq!(
        classify_operating_regime(&starved),
        OperatingRegime::R3WindowOrSat
    );
}
#[test]
fn deadtime_and_tls_ablation_do_not_fight() {
    let mut results = Vec::new();
    for deadtime_comp in [false, true] {
        for enable_tls in [false, true] {
            let mut config = tuned(120.0, 0.7);
            config.deadtime_comp = deadtime_comp;
            config.enable_tls = enable_tls;
            config.preloaded_calibration = deadtime_comp && !enable_tls;
            let report = run(&config);
            assert_finite(&report);
            assert_eq!(report.trip_count, 0, "ablation tripped");
            if enable_tls {
                assert!(report.promotions > 0);
                assert!(
                    report.max_gain_error_ppm <= CONVERGENCE_PPM,
                    "deadtime_comp={deadtime_comp}"
                );
            }
            results.push(report);
        }
    }
    let (off_off, off_on) = (&results[0], &results[1]);
    let (on_off, on_on) = (&results[2], &results[3]);
    let distortion = |report: &ClosedLoopReport| {
        report.iq_h6_after_a + report.phase_h5_after_a + report.phase_h7_after_a
    };
    assert!(
        distortion(on_off) < 0.75 * distortion(off_off),
        "deadtime compensation did not reduce distortion"
    );
    for report in [off_on, on_on] {
        assert!(report.iq_h2_after_a < 0.5 * off_off.iq_h2_after_a);
        assert!(report.max_gain_error_ppm <= CONVERGENCE_PPM);
    }
}
#[test]
fn low_speed_pe_starvation_yields_no_promotion_and_no_trip() {
    let report = run(&tuned(30.0, 0.9));
    assert_finite(&report);
    assert_eq!(report.promotions, 0);
    assert_eq!(report.trip_count, 0);
    assert!(report.status_count(TlsGateStatus::InsufficientPe) > 0);
    assert_eq!(
        classify_operating_regime(&report),
        OperatingRegime::R2WeakPe
    );
}
#[test]
fn high_modulation_starves_windows_without_corrupting_calibration() {
    let report = run(&tuned(150.0, 1.6));
    assert_finite(&report);
    assert!(report.saturated_ticks > 0, "duty_peak={}", report.duty_peak);
    assert!(report.three_of_three_ticks < report.ticks);
    assert!(report.two_of_three_ticks + report.invalid_window_ticks > 0);
    assert_eq!(report.hw_window_violation_ticks, 0);
    assert_eq!(report.trip_count, 0);
    if report.promotions > 0 {
        assert!(report.final_gain_error_ppm <= CONVERGENCE_PPM);
    }
    assert_eq!(
        classify_operating_regime(&report),
        OperatingRegime::R3WindowOrSat
    );
}
#[test]
fn sensitivity_step_and_open_channel_are_separated_from_calibration() {
    for delta in [-0.25_f64, -0.095] {
        let mut config = tuned(120.0, 0.7);
        config.ticks = 6_000;
        config.gain_step = Some(GainStep {
            at_tick: 3_000,
            delta: [delta, 0.0, 0.0],
        });
        let report = run(&config);
        assert_finite(&report);
        assert!(
            report.last_promotion_tick.is_some_and(|tick| tick < 3_000) || report.trip_count > 0,
            "step {delta} was not separated"
        );
        assert!(
            report.final_gain_error_ppm <= CONVERGENCE_PPM,
            "step {delta} was absorbed"
        );
    }
    let mut open = ClosedLoopConfig::nominal();
    open.speed = SpeedMode::FixedMechRpm(120.0);
    open.iq_ref_a = 0.7;
    open.ticks = 6_000;
    open.open_phase_tick = Some(3_000);
    let report = run(&open);
    assert_finite(&report);
    assert!(report.trip_count > 0);
    assert!(report.trip_tick.is_some_and(|tick| tick >= 3_000));
    assert!(report
        .frames
        .iter()
        .any(|frame| frame.has_flag(contracts::motor::protocol_safety::FLAG_TRIPPED)));
    assert!(report.final_gain_error_ppm <= CONVERGENCE_PPM);
}
#[test]
fn dynamic_rotor_accelerates_and_converges() {
    let mut config = tuned(0.0, 0.7);
    config.ticks = 20_000;
    config.speed = SpeedMode::Dynamic {
        load_torque_nm: 0.12,
        viscous_b: 0.00342,
        initial_mech_rpm: 90.0,
    };
    let report = run(&config);
    assert_finite(&report);
    assert!(report.final_speed_mech_rpm > 105.0);
    assert!(report.promotions > 0, "{:?}", report.status_counts);
    assert!(report.max_gain_error_ppm <= CONVERGENCE_PPM);
    assert_eq!(report.trip_count, 0);
}
#[test]
fn csv_roundtrip_preserves_frames_and_replay_verdict() {
    let mut config = ClosedLoopConfig::nominal();
    config.speed = SpeedMode::FixedMechRpm(120.0);
    config.iq_ref_a = 0.7;
    config.ticks = 1_500;
    let report = run(&config);
    assert!(!report.frames.is_empty());
    let decoded = frames_from_csv(&frames_to_csv(&report.frames))
        .unwrap_or_else(|error| panic!("CSV decode failed: {error}"));
    assert_eq!(decoded, report.frames);
    assert_eq!(replay_trace(&decoded), replay_trace(&report.frames));
    assert!(frames_from_csv("tick,code_a,code_b,code_c,flags\n1,2,3,4\n").is_err());
    assert!(frames_from_csv("tick,code_a,code_b,code_c,flags\n1,70000,3,4,0\n").is_err());
}
#[test]
fn coast_after_trip_decays_current_without_short_circuit() {
    let mut config = ClosedLoopConfig::nominal();
    config.speed = SpeedMode::FixedMechRpm(120.0);
    config.iq_ref_a = 0.7;
    config.ticks = 6_000;
    config.open_phase_tick = Some(3_000);
    let report = run(&config);
    assert_finite(&report);
    assert!(report.trip_count > 0);
    assert!(report.iq_mean_a.abs() < 0.01, "mean={}", report.iq_mean_a);
}
fn correction_at(config: &ClosedLoopConfig, tick: u32) -> [f64; 3] {
    let seconds = f64::from(tick.saturating_sub(config.drift_start_tick)) * T_PWM_S;
    let [gain_a, gain_b, gain_c] = config.gains;
    let [drift_a, drift_b, drift_c] = config.drift_per_s;
    let [s_a, s_b, s_c] = [
        gain_a * (1.0 + drift_a * seconds),
        gain_b * (1.0 + drift_b * seconds),
        gain_c * (1.0 + drift_c * seconds),
    ];
    let [inverse_a, inverse_b, inverse_c] = [1.0 / s_a, 1.0 / s_b, 1.0 / s_c];
    let sum = inverse_a + inverse_b + inverse_c;
    [
        3.0 * inverse_a / sum,
        3.0 * inverse_b / sum,
        3.0 * inverse_c / sum,
    ]
}
#[test]
fn benign_thermal_drift_tracks_within_anchor_budget() {
    let mut config = tuned(120.0, 0.7);
    config.drift_start_tick = 3_000;
    config.drift_per_s = [0.002, 0.0, 0.0];
    let report = run(&config);
    assert_finite(&report);
    assert!(report.promotions > 0, "{:?}", report.status_counts);
    assert!(report.final_gain_error_ppm <= CONVERGENCE_PPM);
    assert!(report.final_tracking_error_ppm <= CONVERGENCE_PPM);
    assert!(report.last_promotion_tick.is_some_and(|tick| tick > 7_000));
    assert_eq!(report.trip_count, 0);
}
#[test]
fn excessive_thermal_drift_freezes_at_anchor_cap() {
    let mut config = tuned(120.0, 0.7);
    config.ticks = 60_000;
    config.drift_start_tick = 3_000;
    config.drift_per_s = [0.015, 0.0, 0.0];
    let report = run(&config);
    assert_finite(&report);
    assert!(report.promotions > 0, "{:?}", report.status_counts);
    assert!(report.status_count(TlsGateStatus::RateLimited) > 0);
    let Some(final_gain) = report.final_gain else {
        panic!("expected at least one published calibration");
    };
    let Some(anchor_tick) = report.convergence_tick else {
        panic!("expected a clean pre-drift convergence");
    };
    for (published, expected) in final_gain
        .iter()
        .zip(correction_at(&config, anchor_tick).iter())
    {
        assert!(
            (f64::from(*published) - expected).abs() <= 0.022,
            "tracked gain escaped the 2% anchor cap"
        );
    }
    assert!(report.final_tracking_error_ppm > 3_000.0);
    assert_eq!(report.trip_count, 0);
}
fn wrap_diff(a: f64, b: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    let mut diff = a - b;
    if diff > std::f64::consts::PI {
        diff -= tau;
    } else if diff < -std::f64::consts::PI {
        diff += tau;
    }
    diff
}

#[test]
fn encoder_zero_near_tau_boundary_stays_continuous_and_stable() {
    let mut config = tuned(120.0, 0.7);
    config.ticks = 6_000;
    config.record_waveform = true;
    config.enc_mech_zero_rad = std::f64::consts::TAU - 0.05;
    config.enc_dir = 1;
    config.phys_enc_dir = 1;
    let report = run(&config);
    assert_finite(&report);
    assert_eq!(report.trip_count, 0);
    assert!(report.promotions > 0, "{:?}", report.status_counts);
    assert!(report.max_gain_error_ppm <= CONVERGENCE_PPM);
    assert!((report.iq_mean_a - 0.7).abs() < 0.05);
    assert_eq!(report.waveform.len(), config.ticks as usize);
    let mut prev = report.waveform[0].theta_e_fb;
    let mut crossed = false;
    for sample in &report.waveform[1..] {
        let diff = wrap_diff(sample.theta_e_fb, prev);
        assert!(
            diff.abs() < 0.05,
            "theta_e_fb spike at tick {}: {} -> {} (diff={diff})",
            sample.tick,
            prev,
            sample.theta_e_fb
        );
        if prev > 6.0 && sample.theta_e_fb < 0.3 {
            crossed = true;
        }
        prev = sample.theta_e_fb;
    }
    assert!(crossed, "expected positive electrical wrap");
}

#[test]
fn encoder_zero_negative_speed_wrap_stays_stable() {
    let mut config = tuned(-120.0, 0.7);
    config.ticks = 6_000;
    config.record_waveform = true;
    config.enc_mech_zero_rad = 0.05;
    config.enc_dir = 1;
    config.phys_enc_dir = 1;
    let report = run(&config);
    assert_finite(&report);
    assert_eq!(report.trip_count, 0);
    assert!(report.promotions > 0, "{:?}", report.status_counts);
    assert!(
        report.final_gain_error_ppm <= CONVERGENCE_PPM,
        "final_gain_error_ppm={} max={} promotions={}",
        report.final_gain_error_ppm,
        report.max_gain_error_ppm,
        report.promotions
    );
    let mut prev = report.waveform[0].theta_e_fb;
    let mut crossed = false;
    for sample in &report.waveform[1..] {
        let diff = wrap_diff(sample.theta_e_fb, prev);
        assert!(
            diff.abs() < 0.05,
            "negative theta_e_fb spike at tick {}: {} -> {} (diff={diff})",
            sample.tick,
            prev,
            sample.theta_e_fb
        );
        if prev < 0.3 && sample.theta_e_fb > 6.0 {
            crossed = true;
        }
        prev = sample.theta_e_fb;
    }
    assert!(crossed, "expected negative electrical wrap");
}

fn polarity_config(phys_enc_dir: i8, enc_dir: i8) -> ClosedLoopConfig {
    let mut config = tuned(120.0, 0.7);
    config.ticks = 6_000;
    config.record_waveform = true;
    config.enc_mech_zero_rad = 1.23;
    config.phys_enc_dir = phys_enc_dir;
    config.enc_dir = enc_dir;
    config
}

#[test]
fn inverted_encoder_inverts_feedback_and_recovers_with_enc_dir_minus_one() {
    let bad = run(&polarity_config(-1, 1));
    assert_finite(&bad);
    let bad_mech = wrap_diff(bad.waveform[200].theta_mech, bad.waveform[100].theta_mech);
    let bad_elec = wrap_diff(bad.waveform[200].theta_e_fb, bad.waveform[100].theta_e_fb);
    assert!(
        bad_mech > 0.02,
        "fixture must rotate positively: {bad_mech}"
    );
    assert!(
        bad_elec < -0.02,
        "uncompensated polarity must invert: {bad_elec}"
    );
    let good = run(&polarity_config(-1, -1));
    assert_finite(&good);
    assert_eq!(good.trip_count, 0);
    assert!(good.promotions > 0, "{:?}", good.status_counts);
    assert!(good.max_gain_error_ppm <= CONVERGENCE_PPM);
    assert!((good.iq_mean_a - 0.7).abs() < 0.05);
    let good_mech = wrap_diff(good.waveform[200].theta_mech, good.waveform[100].theta_mech);
    let good_elec = wrap_diff(good.waveform[200].theta_e_fb, good.waveform[100].theta_e_fb);
    assert!(good_mech > 0.02);
    assert!(
        good_elec > 0.02,
        "compensated polarity must follow positive: {good_elec}"
    );
}

#[test]
fn inverted_encoder_dynamic_fails_to_accelerate_and_recovers_with_enc_dir_minus_one() {
    let base = tuned(0.0, 0.7);
    let dynamic = ClosedLoopConfig {
        ticks: 20_000,
        speed: SpeedMode::Dynamic {
            load_torque_nm: 0.12,
            viscous_b: 0.00342,
            initial_mech_rpm: 90.0,
        },
        ..base
    };
    let bad = run(&ClosedLoopConfig {
        enc_mech_zero_rad: 1.23,
        phys_enc_dir: -1,
        enc_dir: 1,
        ..dynamic
    });
    assert_finite(&bad);
    assert!(
        bad.trip_count > 0 || bad.final_speed_mech_rpm < 100.0,
        "uncompensated polarity unexpectedly accelerated: rpm={} trips={}",
        bad.final_speed_mech_rpm,
        bad.trip_count
    );
    let good = run(&ClosedLoopConfig {
        enc_mech_zero_rad: 1.23,
        phys_enc_dir: -1,
        enc_dir: -1,
        ..dynamic
    });
    assert_finite(&good);
    assert_eq!(good.trip_count, 0);
    assert!(
        good.final_speed_mech_rpm > 105.0,
        "rpm={}",
        good.final_speed_mech_rpm
    );
    assert!(good.promotions > 0, "{:?}", good.status_counts);
    assert!(good.max_gain_error_ppm <= CONVERGENCE_PPM);
}

#[test]
fn encoder_config_validation_rejects_bad_fields() {
    let base = ClosedLoopConfig::nominal();
    for dir in [0_i8, 2, -2] {
        assert!(ClosedLoopConfig {
            enc_dir: dir,
            ..base
        }
        .validate()
        .is_err());
        assert!(ClosedLoopConfig {
            phys_enc_dir: dir,
            ..base
        }
        .validate()
        .is_err());
    }
    for zero in [
        f64::NAN,
        -1.0e-6,
        std::f64::consts::TAU,
        1.0e9,
        f64::from_bits(0x8000_0000_0000_0000),
    ] {
        assert!(ClosedLoopConfig {
            enc_mech_zero_rad: zero,
            ..base
        }
        .validate()
        .is_err());
    }
    assert!(ClosedLoopConfig {
        enc_mech_zero_rad: 0.0,
        ..base
    }
    .validate()
    .is_ok());
    assert!(ClosedLoopConfig {
        enc_dir: -1,
        ..base
    }
    .validate()
    .is_ok());
}

#[test]
fn parameter_json_matches_compiled_constants() {
    let json = render_sim_params_json();
    assert_eq!(verify_sim_params_json(&json), Ok(()));
}
