//! 常驻 K1 离线验收：0 A 与 0.5 A 载流稳态噪声多种子检查（仅供离线验收）。
//!
//! 固定工况：20 kHz 锁轴、`sigma_amps=0.003`、200 ns 死区（不启死区补偿）、1 tick 延时；
//! 总长 0.80 s（16000 拍），稳态窗 `[0.20, 0.60) s` 共 8000 点，去均值后按样本标准差
//! （`ddof=1`）与冻结硬限值比较，逐种子记录并汇报最差结果。

use algorithms::motor::config_policy as policy;
use sim_replay::{run_closed_loop, ClosedLoopConfig, WaveSample, T_PWM_S};

const TICKS: u32 = 16_000;
const WINDOW_START: usize = 4_000;
const WINDOW_END: usize = 12_000;
const SIGMA_AMPS: f64 = 0.003;
const DEADTIME_S: f64 = 200.0e-9;
const SEEDS: [u64; 3] = [0x511A_0001, 0x511A_0002, 0x511A_0003];
const MODES: [(&str, f64); 2] = [("zero_0p0a", 0.0), ("load_0p5a", 0.5)];

#[derive(Clone, Copy)]
struct Stats {
    mean: f64,
    std: f64,
    rms_ac: f64,
}

fn stats(values: impl Iterator<Item = f64>) -> Stats {
    let collected: Vec<f64> = values.collect();
    let count = collected.len();
    assert!(count > 1, "stats need at least two samples");
    let mean = collected.iter().sum::<f64>() / count as f64;
    let sum_sq = collected
        .iter()
        .map(|value| {
            let diff = value - mean;
            diff * diff
        })
        .sum::<f64>();
    let std = (sum_sq / (count as f64 - 1.0)).sqrt();
    let rms_ac = (sum_sq / count as f64).sqrt();
    Stats { mean, std, rms_ac }
}

struct RunMetrics {
    mode: &'static str,
    target_a: f64,
    seed: u64,
    points: usize,
    duration_s: f64,
    iq_true_mean_a: f64,
    id_true_mean_a: f64,
    iq_fb_mean_a: f64,
    id_fb_mean_a: f64,
    vq_mean_v: f64,
    duty_mean: f64,
    iq_true_std_a: f64,
    id_true_std_a: f64,
    iq_fb_std_a: f64,
    id_fb_std_a: f64,
    vq_std_v: f64,
    duty_std: f64,
    iq_true_rms_ac_a: f64,
    id_true_rms_ac_a: f64,
    iq_fb_rms_ac_a: f64,
    id_fb_rms_ac_a: f64,
    vq_rms_ac_v: f64,
    duty_rms_ac: f64,
    steady_error_a: f64,
    limits_ok: bool,
    violations: Vec<String>,
}

fn config_for(target_a: f64, seed: u64) -> ClosedLoopConfig {
    let mut config = ClosedLoopConfig::nominal();
    config.ticks = TICKS;
    config.metrics_window_ticks = (WINDOW_END - WINDOW_START) as u32;
    config.speed = sim_replay::SpeedMode::FixedMechRpm(0.0);
    config.iq_ref_a = target_a;
    config.id_ref_a = 0.0;
    config.iq_sine = None;
    config.gains = [1.0; 3];
    config.sigma_amps = SIGMA_AMPS;
    config.enable_tls = false;
    config.preloaded_calibration = true;
    config.deadtime_comp = false;
    config.deadtime_s = DEADTIME_S;
    config.pwm_latency_ticks = 1;
    config.record_frames = false;
    config.record_waveform = true;
    config.seed = seed;
    config
}

fn check_limit(violations: &mut Vec<String>, name: &str, value: f64, limit: f64) {
    if !(value.is_finite() && value <= limit) {
        violations.push(format!("{name}={value:.9} > {limit:.9}"));
    }
}

fn measure(mode: &'static str, target_a: f64, seed: u64) -> RunMetrics {
    let config = config_for(target_a, seed);
    let report = run_closed_loop(&config).unwrap_or_else(|error| panic!("{mode}: {error}"));
    assert_eq!(report.trip_count, 0, "{mode} seed {seed} tripped");
    assert_eq!(
        report.hw_window_violation_ticks, 0,
        "{mode} seed {seed} window violation"
    );
    assert_eq!(report.rail_clip_ticks, 0, "{mode} seed {seed} rail clip");
    let window = &report.waveform[WINDOW_START..WINDOW_END];
    let (iq_true, id_true, iq_fb, id_fb, vq, duty) = (
        stats(window.iter().map(|row: &WaveSample| row.iq)),
        stats(window.iter().map(|row| row.id)),
        stats(window.iter().map(|row| row.iq_fb)),
        stats(window.iter().map(|row| row.id_fb)),
        stats(window.iter().map(|row| row.vq_v)),
        stats(window.iter().map(|row| row.duty_peak)),
    );
    let mut violations = Vec::new();
    check_limit(&mut violations, "iq_true_std", iq_true.std, 1.5e-3);
    check_limit(&mut violations, "id_true_std", id_true.std, 1.5e-3);
    check_limit(&mut violations, "iq_fb_std", iq_fb.std, 3.0e-3);
    check_limit(&mut violations, "id_fb_std", id_fb.std, 3.0e-3);
    check_limit(&mut violations, "vq_std", vq.std, 35.0e-3);
    check_limit(&mut violations, "duty_peak_std", duty.std, 0.00120);
    RunMetrics {
        mode,
        target_a,
        seed,
        points: window.len(),
        duration_s: report.waveform.len() as f64 * T_PWM_S,
        iq_true_mean_a: iq_true.mean,
        id_true_mean_a: id_true.mean,
        iq_fb_mean_a: iq_fb.mean,
        id_fb_mean_a: id_fb.mean,
        vq_mean_v: vq.mean,
        duty_mean: duty.mean,
        iq_true_std_a: iq_true.std,
        id_true_std_a: id_true.std,
        iq_fb_std_a: iq_fb.std,
        id_fb_std_a: id_fb.std,
        vq_std_v: vq.std,
        duty_std: duty.std,
        iq_true_rms_ac_a: iq_true.rms_ac,
        id_true_rms_ac_a: id_true.rms_ac,
        iq_fb_rms_ac_a: iq_fb.rms_ac,
        id_fb_rms_ac_a: id_fb.rms_ac,
        vq_rms_ac_v: vq.rms_ac,
        duty_rms_ac: duty.rms_ac,
        steady_error_a: iq_true.mean - target_a,
        limits_ok: violations.is_empty(),
        violations,
    }
}

fn json_escape(text: &str) -> String {
    text.replace('\\', "\\\\").replace('"', "\\\"")
}

fn render_report(runs: &[RunMetrics]) -> String {
    let mut out = String::new();
    out.push_str("{\"tool\":\"current_loop_noise\",\"mode\":\"offline_acceptance_only\",");
    out.push_str("\"bench_tag\":\"offline_only_not_hardware\",");
    out.push_str(&format!(
        "\"policy_bw_rad_s\":{:.6},\"expected_bw_rad_s\":{:.6},",
        f64::from(policy::CURRENT_BW_RAD_S),
        f64::from(policy::CURRENT_BW_RAD_S)
    ));
    out.push_str(&format!(
        "\"ticks\":{TICKS},\"window_start\":{WINDOW_START},\"window_end\":{WINDOW_END},\"sigma_amps\":{SIGMA_AMPS},\"deadtime_ns\":{},\"ddof\":1,",
        DEADTIME_S * 1.0e9
    ));
    out.push_str("\"limits\":{\"iq_true_std_a\":0.0015,\"id_true_std_a\":0.0015,\"iq_fb_std_a\":0.003,\"id_fb_std_a\":0.003,\"vq_std_v\":0.035,\"duty_peak_std\":0.0012},");
    out.push_str("\"runs\":[");
    for (index, run) in runs.iter().enumerate() {
        if index > 0 {
            out.push(',');
        }
        out.push_str(&format!(
            "{{\"mode\":\"{}\",\"target_a\":{:.3},\"seed\":{},\"points\":{},\"duration_s\":{:.6},\"iq_true_mean_a\":{:.9},\"id_true_mean_a\":{:.9},\"iq_fb_mean_a\":{:.9},\"id_fb_mean_a\":{:.9},\"vq_mean_v\":{:.9},\"duty_mean\":{:.9},\"iq_true_std_a\":{:.9},\"id_true_std_a\":{:.9},\"iq_fb_std_a\":{:.9},\"id_fb_std_a\":{:.9},\"vq_std_v\":{:.9},\"duty_std\":{:.9},\"iq_true_rms_ac_a\":{:.9},\"id_true_rms_ac_a\":{:.9},\"iq_fb_rms_ac_a\":{:.9},\"id_fb_rms_ac_a\":{:.9},\"vq_rms_ac_v\":{:.9},\"duty_rms_ac\":{:.9},\"steady_error_a\":{:.9},\"limits_ok\":{},\"violations\":[",
            json_escape(run.mode),
            run.target_a,
            run.seed,
            run.points,
            run.duration_s,
            run.iq_true_mean_a,
            run.id_true_mean_a,
            run.iq_fb_mean_a,
            run.id_fb_mean_a,
            run.vq_mean_v,
            run.duty_mean,
            run.iq_true_std_a,
            run.id_true_std_a,
            run.iq_fb_std_a,
            run.id_fb_std_a,
            run.vq_std_v,
            run.duty_std,
            run.iq_true_rms_ac_a,
            run.id_true_rms_ac_a,
            run.iq_fb_rms_ac_a,
            run.id_fb_rms_ac_a,
            run.vq_rms_ac_v,
            run.duty_rms_ac,
            run.steady_error_a,
            if run.limits_ok { "true" } else { "false" }
        ));
        for (violation_index, violation) in run.violations.iter().enumerate() {
            if violation_index > 0 {
                out.push(',');
            }
            out.push_str(&format!("\"{}\"", json_escape(violation)));
        }
        out.push_str("]}");
    }
    out.push_str("],\"worst\":{");
    let mut first_mode = true;
    for (mode, _) in MODES {
        let mode_runs: Vec<&RunMetrics> = runs.iter().filter(|run| run.mode == mode).collect();
        if mode_runs.is_empty() {
            continue;
        }
        if !first_mode {
            out.push(',');
        }
        first_mode = false;
        let max_of = |pick: fn(&RunMetrics) -> f64| {
            mode_runs
                .iter()
                .map(|run| pick(run))
                .fold(f64::NEG_INFINITY, f64::max)
        };
        out.push_str(&format!(
            "\"{mode}\":{{\"iq_true_std_a\":{:.9},\"id_true_std_a\":{:.9},\"iq_fb_std_a\":{:.9},\"id_fb_std_a\":{:.9},\"vq_std_v\":{:.9},\"duty_std\":{:.9},\"abs_steady_error_a\":{:.9},\"all_limits_ok\":{}}}",
            max_of(|run| run.iq_true_std_a),
            max_of(|run| run.id_true_std_a),
            max_of(|run| run.iq_fb_std_a),
            max_of(|run| run.id_fb_std_a),
            max_of(|run| run.vq_std_v),
            max_of(|run| run.duty_std),
            max_of(|run| run.steady_error_a.abs()),
            if mode_runs.iter().all(|run| run.limits_ok) {
                "true"
            } else {
                "false"
            }
        ));
    }
    out.push_str("},\"all_ok\":");
    out.push_str(if runs.iter().all(|run| run.limits_ok) {
        "true"
    } else {
        "false"
    });
    out.push('}');
    out
}

#[test]
fn zero_and_loaded_current_noise_multi_seed_offline_acceptance() {
    let mut runs = Vec::new();
    for (mode, target_a) in MODES {
        for seed in SEEDS {
            runs.push(measure(mode, target_a, seed));
        }
    }
    let report = render_report(&runs);
    println!("K1_NOISE_REPORT {report}");
    for run in &runs {
        println!(
            "K1_NOISE {} seed={} target={:.3} iq_true={:.3}mA id_true={:.3}mA iq_fb={:.3}mA id_fb={:.3}mA vq={:.2}mV duty={:.6} steady_err={:.3}mA ok={}",
            run.mode,
            run.seed,
            run.target_a,
            run.iq_true_std_a * 1.0e3,
            run.id_true_std_a * 1.0e3,
            run.iq_fb_std_a * 1.0e3,
            run.id_fb_std_a * 1.0e3,
            run.vq_std_v * 1.0e3,
            run.duty_std,
            run.steady_error_a * 1.0e3,
            run.limits_ok
        );
    }
    let failed: Vec<String> = runs
        .iter()
        .filter(|run| !run.limits_ok)
        .map(|run| {
            format!(
                "{} seed={}: {}",
                run.mode,
                run.seed,
                run.violations.join(", ")
            )
        })
        .collect();
    assert!(
        failed.is_empty(),
        "offline noise acceptance failed (offline only): {}",
        failed.join(" | ")
    );
}
