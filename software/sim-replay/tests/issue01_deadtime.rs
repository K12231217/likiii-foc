//! Issue 01 固定离线验收：低速稳态相电流死区畸变消融。

use contracts::motor::config_hw as hw;
use sim_replay::{run_closed_loop, ClosedLoopConfig, ClosedLoopReport, SpeedMode};

const MECH_RPM: f64 = 30.0;
const IQ_REF_A: f64 = 0.9;
const TICKS: u32 = 40_000;
const WINDOW_TICKS: u32 = 20_000;
const HISTORIC_DEADTIME_S: f64 = 500.0e-9;
const SATURATED_IQ_REF_A: f64 = 1.9;
const SATURATED_TICKS: u32 = 4_000;

fn fixed_config(
    deadtime_s: f64,
    comp: bool,
    preloaded: bool,
    ticks: u32,
    iq_ref_a: f64,
) -> ClosedLoopConfig {
    let mut config = ClosedLoopConfig::nominal();
    config.ticks = ticks;
    config.metrics_window_ticks = WINDOW_TICKS.min(ticks);
    config.speed = SpeedMode::FixedMechRpm(MECH_RPM);
    config.iq_ref_a = iq_ref_a;
    config.deadtime_s = deadtime_s;
    config.deadtime_comp = comp;
    config.preloaded_calibration = preloaded;
    config.enable_tls = false;
    config.record_frames = false;
    config.record_waveform = true;
    config
}

fn run(config: &ClosedLoopConfig) -> ClosedLoopReport {
    run_closed_loop(config).unwrap_or_else(|error| panic!("closed loop failed: {error}"))
}

fn combined_distortion(report: &ClosedLoopReport) -> f64 {
    report.iq_h6_after_a + report.phase_h5_after_a + report.phase_h7_after_a
}

fn assert_finite(report: &ClosedLoopReport) {
    assert!(
        report.iq_mean_a.is_finite()
            && report.iq_rms_error_a.is_finite()
            && report.iq_h2_after_a.is_finite()
            && report.iq_h6_after_a.is_finite()
            && report.phase_h5_after_a.is_finite()
            && report.phase_h7_after_a.is_finite()
            && report.duty_peak.is_finite(),
        "non-finite metric: {report:?}"
    );
}

fn assert_safe(report: &ClosedLoopReport) {
    assert_finite(report);
    assert_eq!(report.trip_count, 0);
    assert_eq!(report.rail_clip_ticks, 0);
    assert_eq!(report.hw_window_violation_ticks, 0);
    assert!(
        report.duty_peak <= f64::from(hw::D_MAX) + 2.0 / 32_768.0,
        "duty_peak={} exceeds D_MAX={}",
        report.duty_peak,
        hw::D_MAX
    );
}

#[test]
fn low_speed_deadtime_compensation_reduces_phase_current_harmonics() {
    let hardware_deadtime_s = f64::from(hw::PWM_DEADTIME_NS) * 1.0e-9;
    for deadtime_s in [hardware_deadtime_s, HISTORIC_DEADTIME_S] {
        let baseline = fixed_config(deadtime_s, false, true, TICKS, IQ_REF_A);
        let compensated = fixed_config(deadtime_s, true, true, TICKS, IQ_REF_A);
        let off = run(&baseline);
        let on = run(&compensated);
        assert_safe(&off);
        assert_safe(&on);
        assert!((off.iq_mean_a - IQ_REF_A).abs() < 0.05);
        assert!((on.iq_mean_a - IQ_REF_A).abs() < 0.05);

        let combined_off = combined_distortion(&off);
        let combined_on = combined_distortion(&on);
        let phase_off = off.phase_h5_after_a + off.phase_h7_after_a;
        let phase_on = on.phase_h5_after_a + on.phase_h7_after_a;
        let reduction = 100.0 * (1.0 - combined_on / combined_off);
        println!(
            "issue01 deadtime={:.0}ns off: iq_h6={:.6} phase_h5={:.6} phase_h7={:.6} combined={:.6} phase_combined={:.6} rms={:.6} duty_peak={:.6} | on: iq_h6={:.6} phase_h5={:.6} phase_h7={:.6} combined={:.6} phase_combined={:.6} rms={:.6} duty_peak={:.6} reduction={:.1}%",
            deadtime_s * 1.0e9,
            off.iq_h6_after_a,
            off.phase_h5_after_a,
            off.phase_h7_after_a,
            combined_off,
            phase_off,
            off.iq_rms_error_a,
            off.duty_peak,
            on.iq_h6_after_a,
            on.phase_h5_after_a,
            on.phase_h7_after_a,
            combined_on,
            phase_on,
            on.iq_rms_error_a,
            on.duty_peak,
            reduction
        );
        assert!(
            combined_on < 0.35 * combined_off,
            "deadtime={deadtime_s}: combined on={combined_on} off={combined_off}"
        );
        assert!(
            phase_on < 0.35 * phase_off,
            "deadtime={deadtime_s}: phase on={phase_on} off={phase_off}"
        );
        assert!(on.iq_h6_after_a < 0.5 * off.iq_h6_after_a);
        assert!(on.phase_h5_after_a < 0.5 * off.phase_h5_after_a);
        assert!(on.phase_h7_after_a < 0.5 * off.phase_h7_after_a);

        let off_without_preload = run(&fixed_config(deadtime_s, false, false, TICKS, IQ_REF_A));
        assert_eq!(off.waveform, off_without_preload.waveform);
        assert_eq!(
            combined_distortion(&off),
            combined_distortion(&off_without_preload)
        );
        let unconverged_on = run(&fixed_config(deadtime_s, true, false, TICKS, IQ_REF_A));
        let unconverged_off = run(&fixed_config(deadtime_s, false, false, TICKS, IQ_REF_A));
        assert_eq!(unconverged_on.waveform, unconverged_off.waveform);
        assert_eq!(
            combined_distortion(&unconverged_on),
            combined_distortion(&unconverged_off)
        );
    }
}

#[test]
fn deadtime_compensation_respects_output_clamp_under_saturation() {
    let deadtime_s = f64::from(hw::PWM_DEADTIME_NS) * 1.0e-9;
    for comp in [false, true] {
        let config = fixed_config(deadtime_s, comp, true, SATURATED_TICKS, SATURATED_IQ_REF_A);
        let report = run(&config);
        assert_safe(&report);
        assert!(report.saturated_ticks > 0, "expected voltage-circle clamp");
    }
}
