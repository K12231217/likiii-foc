//! WK4310H 20 kHz 电流环离线候选评估入口（同一 SIL 链路，可指定带宽）。
//!
//! 产出：
//! - `waves/`：所有扫频、阶跃、噪声与死区对照的原始逐拍 CSV；
//! - `frequency_response_*.csv`：LS/Hann 双估计频响与 d 轴耦合；
//! - `summary.json` / `summary.md`：参数与指标（由 `simulation/current_loop_validation/recompute.py`
//!   独立复算并核对）。
//!
//! 用法：`cargo run --release --locked --offline -p sim-replay --example current_loop_eval -- \
//!   --out <dir> [--bw <rad_s>] [--label <name>] [--deadtime-ns <ns>] [--latency <0|1>]`

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use algorithms::motor::config_motor::{L_H, R_OHM};
use algorithms::motor::config_policy as policy;
use contracts::motor::config_hw as hw;
use sim_replay::{
    run_closed_loop, ClosedLoopConfig, ClosedLoopReport, IqSineRef, SpeedMode, WaveSample, T_PWM_S,
    VBUS_V,
};

const WAVE_HEADER: &str = "tick,t_ms,iq_ref_a,id_ref_a,iq_fb_a,id_fb_a,iq_true_a,id_true_a,vq_v,duty_peak,theta_e_fb_rad,omega_mech_rpm";
const SWEEP_DISCARD: u32 = 2_000;
const SWEEP_TICKS: u32 = 10_000;
const STEP_TICKS: u32 = 4_000;
const NOISE_TICKS: u32 = 16_000;
const NOISE_WINDOW_START: usize = 4_000;
const NOISE_WINDOW_END: usize = 12_000;
const DEADTIME_TICKS: u32 = 40_000;
const DEADTIME_WINDOW: u32 = 20_000;
const NOISE_SIGMA: f64 = 0.003;
const NOISE_SEEDS: [u64; 3] = [0x511A_0001, 0x511A_0002, 0x511A_0003];
const NOISE_MODES: [(&str, f64); 2] = [("zero_0p0a", 0.0), ("load_0p5a", 0.5)];
const SWEEP_FREQS: [f64; 35] = [
    10.0, 50.0, 100.0, 110.0, 120.0, 130.0, 140.0, 150.0, 160.0, 170.0, 175.0, 180.0, 200.0, 300.0,
    400.0, 500.0, 600.0, 700.0, 800.0, 900.0, 1000.0, 1100.0, 1200.0, 1300.0, 1350.0, 1400.0,
    1450.0, 1500.0, 1600.0, 1700.0, 1800.0, 2000.0, 2200.0, 2500.0, 3000.0,
];
const SWEEP_AMP_HIGH: f64 = 0.4;
const SWEEP_AMP_LOW: f64 = 0.3;

struct Args {
    out_dir: PathBuf,
    bw_rad_s: f64,
    label: String,
    deadtime_ns: f64,
    latency_ticks: u8,
    amp_high: f64,
    amp_low: f64,
}

fn usage() -> &'static str {
    "current_loop_eval --out <dir> [--bw <rad_s>] [--label <name>] [--deadtime-ns <ns>] [--latency <0|1>] [--amp-high <A>] [--amp-low <A>]"
}

fn parse_args() -> Result<Args, String> {
    let mut out_dir = PathBuf::from("target/current_loop_eval");
    let mut bw_rad_s = f64::from(policy::CURRENT_BW_RAD_S);
    let mut label = String::from("candidate");
    let mut deadtime_ns = f64::from(hw::PWM_DEADTIME_NS);
    let mut latency_ticks = 1_u8;
    let mut amp_high = SWEEP_AMP_HIGH;
    let mut amp_low = SWEEP_AMP_LOW;
    let mut iter = std::env::args().skip(1);
    while let Some(flag) = iter.next() {
        let value = iter
            .next()
            .ok_or_else(|| format!("missing value after {flag}"))?;
        match flag.as_str() {
            "--out" => out_dir = PathBuf::from(value),
            "--bw" => bw_rad_s = parse_f64(&value, "--bw")?,
            "--label" => label = value,
            "--latency" => latency_ticks = parse_u8(&value, "--latency")?,
            "--deadtime-ns" => deadtime_ns = parse_f64(&value, "--deadtime-ns")?,
            "--amp-high" => amp_high = parse_f64(&value, "--amp-high")?,
            "--amp-low" => amp_low = parse_f64(&value, "--amp-low")?,
            other => return Err(format!("unknown argument `{other}`; try --help")),
        }
    }
    if bw_rad_s <= 0.0 {
        return Err("--bw must be finite and positive".to_string());
    }
    if deadtime_ns < 0.0 {
        return Err("--deadtime-ns must be finite and non-negative".to_string());
    }
    if latency_ticks > 1 {
        return Err("--latency must be 0 or 1".to_string());
    }
    if amp_high <= 0.0 || amp_low <= 0.0 {
        return Err("--amp-high/--amp-low must be finite and positive".to_string());
    }
    Ok(Args {
        out_dir,
        bw_rad_s,
        label,
        deadtime_ns,
        latency_ticks,
        amp_high,
        amp_low,
    })
}

fn parse_f64(raw: &str, flag: &str) -> Result<f64, String> {
    let value = raw
        .parse::<f64>()
        .map_err(|_| format!("invalid number for {flag}: {raw}"))?;
    if !value.is_finite() {
        return Err(format!("non-finite number for {flag}: {raw}"));
    }
    Ok(value)
}

fn parse_u8(raw: &str, flag: &str) -> Result<u8, String> {
    raw.parse::<u8>()
        .map_err(|_| format!("invalid integer for {flag}: {raw}"))
}

fn hop_rate(bw_rad_s: f64) -> (f64, f64) {
    let kp = f64::from(L_H) * bw_rad_s;
    let ki = f64::from(R_OHM) * bw_rad_s;
    (kp, ki)
}

fn v_max_v() -> f64 {
    (2.0 * f64::from(hw::D_MAX) - 1.0) / 3.0_f64.sqrt() * VBUS_V
}

fn duty_limit() -> f64 {
    f64::from(hw::D_MAX) + 2.0 / 32_768.0
}

fn base_config(bw_rad_s: f64, deadtime_s: f64, ticks: u32, latency_ticks: u8) -> ClosedLoopConfig {
    let mut cfg = ClosedLoopConfig::nominal();
    cfg.ticks = ticks;
    cfg.speed = SpeedMode::FixedMechRpm(0.0);
    cfg.id_ref_a = 0.0;
    cfg.iq_ref_a = 0.0;
    cfg.iq_sine = None;
    cfg.gains = [1.0; 3];
    cfg.boot_offset_code = [hw::ADC_MIDSCALE_CODE as u16; 3];
    cfg.sigma_amps = 0.0;
    cfg.enable_tls = false;
    cfg.preloaded_calibration = true;
    cfg.deadtime_comp = false;
    cfg.deadtime_s = deadtime_s;
    cfg.pwm_latency_ticks = latency_ticks;
    cfg.current_bw_rad_s = bw_rad_s;
    cfg.record_frames = false;
    cfg.record_waveform = true;
    cfg
}

fn write_wave(path: &Path, wave: &[WaveSample]) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)
            .map_err(|error| format!("cannot create {}: {error}", parent.display()))?;
    }
    let mut out = String::with_capacity(wave.len().saturating_mul(120));
    out.push_str(WAVE_HEADER);
    out.push('\n');
    for sample in wave {
        let _ = writeln!(
            out,
            "{},{:.6},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.6}",
            sample.tick,
            sample.t_ms,
            sample.iq_ref,
            sample.id_ref,
            sample.iq_fb,
            sample.id_fb,
            sample.iq,
            sample.id,
            sample.vq_v,
            sample.duty_peak,
            sample.theta_e_fb,
            sample.omega_mech_rpm
        );
    }
    fs::write(path, out).map_err(|error| format!("cannot write {}: {error}", path.display()))
}

fn check_safe(label: &str, report: &ClosedLoopReport) -> Result<(), String> {
    if report.trip_count != 0
        || report.hw_window_violation_ticks != 0
        || report.rail_clip_ticks != 0
    {
        return Err(format!(
            "{label}: trip={} hw_window={} rail_clip={}",
            report.trip_count, report.hw_window_violation_ticks, report.rail_clip_ticks
        ));
    }
    if report.duty_peak > duty_limit() {
        return Err(format!(
            "{label}: duty_peak={} exceeds {}",
            report.duty_peak,
            duty_limit()
        ));
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, Default)]
struct Response {
    gain: f64,
    phase_deg: f64,
}

#[derive(Clone, Copy, Debug, Default)]
struct SweepPoint {
    freq_hz: f64,
    amp_a: f64,
    ls: Response,
    hann: Response,
    fb_ls: Response,
    id_true_over_ref: f64,
    id_fb_over_ref: f64,
    vq_peak_v: f64,
    duty_peak: f64,
    saturated_ticks: u32,
    hann_vs_ls_gain_db: f64,
    hann_vs_ls_phase_deg: f64,
}

fn complex_ratio(y: (f64, f64), x: (f64, f64)) -> Response {
    let den = x.0 * x.0 + x.1 * x.1;
    if !den.is_finite() || den <= 0.0 {
        return Response {
            gain: f64::NAN,
            phase_deg: f64::NAN,
        };
    }
    let re = (y.0 * x.0 + y.1 * x.1) / den;
    let im = (y.1 * x.0 - y.0 * x.1) / den;
    Response {
        gain: re.hypot(im),
        phase_deg: im.atan2(re).to_degrees(),
    }
}

fn ls_complex(
    wave: &[WaveSample],
    freq_hz: f64,
    signal: impl Fn(&WaveSample) -> f64,
) -> Result<(f64, f64), String> {
    let omega = std::f64::consts::TAU * freq_hz;
    let (mut s11, mut s1c, mut s1s) = (0.0, 0.0, 0.0);
    let (mut scc, mut scs, mut sss) = (0.0, 0.0, 0.0);
    let (mut b1, mut bc, mut bs) = (0.0, 0.0, 0.0);
    for row in wave {
        let theta = omega * (f64::from(row.tick) * T_PWM_S);
        let (sin, cos) = theta.sin_cos();
        let value = signal(row);
        s11 += 1.0;
        s1c += cos;
        s1s += sin;
        scc += cos * cos;
        scs += cos * sin;
        sss += sin * sin;
        b1 += value;
        bc += cos * value;
        bs += sin * value;
    }
    let m = [[s11, s1c, s1s], [s1c, scc, scs], [s1s, scs, sss]];
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if !det.is_finite() || det.abs() <= 1.0e-18 {
        return Err("least-squares normal matrix is singular".to_string());
    }
    let det1 = m[0][0] * (bc * m[2][2] - m[1][2] * bs)
        - b1 * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * bs - bc * m[2][0]);
    let det2 = m[0][0] * (m[1][1] * bs - bc * m[2][1]) - m[0][1] * (m[1][0] * bs - bc * m[2][0])
        + b1 * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    Ok((det1 / det, -det2 / det))
}

fn hann_complex(
    wave: &[WaveSample],
    freq_hz: f64,
    signal: impl Fn(&WaveSample) -> f64,
) -> (f64, f64) {
    let count = wave.len();
    if count < 4 {
        return (f64::NAN, f64::NAN);
    }
    let mean = wave.iter().map(&signal).sum::<f64>() / count as f64;
    let omega = std::f64::consts::TAU * freq_hz;
    let span = (count - 1) as f64;
    let (mut real, mut imag, mut weight) = (0.0_f64, 0.0_f64, 0.0_f64);
    for (index, row) in wave.iter().enumerate() {
        let window = 0.5 - 0.5 * (std::f64::consts::TAU * index as f64 / span).cos();
        let theta = omega * (f64::from(row.tick) * T_PWM_S);
        let (sin, cos) = theta.sin_cos();
        let value = signal(row) - mean;
        real += window * value * cos;
        imag -= window * value * sin;
        weight += window;
    }
    if weight <= 0.0 {
        return (f64::NAN, f64::NAN);
    }
    (2.0 * real / weight, 2.0 * imag / weight)
}

fn wrap_phase_deg(angle: f64) -> f64 {
    let wrapped = (angle + 180.0).rem_euclid(360.0) - 180.0;
    if wrapped == -180.0 {
        180.0
    } else {
        wrapped
    }
}

fn sweep_point(
    wave: &[WaveSample],
    freq_hz: f64,
    amp_a: f64,
    report: &ClosedLoopReport,
) -> Result<SweepPoint, String> {
    let window = wave
        .get(SWEEP_DISCARD as usize..)
        .ok_or_else(|| format!("{freq_hz} Hz: sweep window shorter than discard"))?;
    let ref_c = ls_complex(window, freq_hz, |row| row.iq_ref)?;
    let true_c = ls_complex(window, freq_hz, |row| row.iq)?;
    let fb_c = ls_complex(window, freq_hz, |row| row.iq_fb)?;
    let id_true_c = ls_complex(window, freq_hz, |row| row.id)?;
    let id_fb_c = ls_complex(window, freq_hz, |row| row.id_fb)?;
    let input_amp = ref_c.0.hypot(ref_c.1);
    if !input_amp.is_finite() || input_amp <= 0.0 {
        return Err(format!(
            "{freq_hz} Hz: reference fit amplitude not positive"
        ));
    }
    let ls = complex_ratio(true_c, ref_c);
    let fb_ls = complex_ratio(fb_c, ref_c);
    let hann_ref = hann_complex(window, freq_hz, |row| row.iq_ref);
    let hann_true = hann_complex(window, freq_hz, |row| row.iq);
    let hann = complex_ratio(hann_true, hann_ref);
    Ok(SweepPoint {
        freq_hz,
        amp_a,
        ls,
        hann,
        fb_ls,
        id_true_over_ref: id_true_c.0.hypot(id_true_c.1) / input_amp,
        id_fb_over_ref: id_fb_c.0.hypot(id_fb_c.1) / input_amp,
        vq_peak_v: window
            .iter()
            .map(|row| row.vq_v.abs())
            .fold(0.0_f64, f64::max),
        duty_peak: window
            .iter()
            .map(|row| row.duty_peak)
            .fold(0.0_f64, f64::max),
        saturated_ticks: report.saturated_ticks,
        hann_vs_ls_gain_db: 20.0 * (hann.gain / ls.gain).log10(),
        hann_vs_ls_phase_deg: wrap_phase_deg(hann.phase_deg - ls.phase_deg),
    })
}

fn write_frequency_csv(path: &Path, points: &[SweepPoint], ref_hz: f64) -> Result<(), String> {
    let reference = points
        .iter()
        .find(|point| point.freq_hz == ref_hz)
        .ok_or_else(|| "reference frequency missing from sweep".to_string())?;
    let ref_ls_db = 20.0 * reference.ls.gain.log10();
    let ref_hann_db = 20.0 * reference.hann.gain.log10();
    let mut out = String::from(
        "freq_hz,amp_a,iq_true_gain_ls_db,iq_true_phase_ls_deg,iq_true_gain_hann_db,\
         iq_true_phase_hann_deg,iq_fb_gain_ls_db,iq_fb_phase_ls_deg,rel_gain_ls_db,\
         rel_phase_ls_deg,rel_gain_hann_db,rel_phase_hann_deg,id_true_over_iq_ref,\
         id_fb_over_iq_ref,vq_peak_v,duty_peak,hann_vs_ls_gain_db,hann_vs_ls_phase_deg,\
         saturated_ticks\n",
    );
    for point in points {
        let ls_db = 20.0 * point.ls.gain.log10();
        let hann_db = 20.0 * point.hann.gain.log10();
        let fb_db = 20.0 * point.fb_ls.gain.log10();
        let _ = writeln!(
            out,
            "{:.3},{:.3},{:.6},{:.4},{:.6},{:.4},{:.6},{:.4},{:.6},{:.4},{:.6},{:.4},\
             {:.6},{:.6},{:.6},{:.6},{:.6},{:.4},{}",
            point.freq_hz,
            point.amp_a,
            ls_db,
            point.ls.phase_deg,
            hann_db,
            point.hann.phase_deg,
            fb_db,
            point.fb_ls.phase_deg,
            ls_db - ref_ls_db,
            wrap_phase_deg(point.ls.phase_deg - reference.ls.phase_deg),
            hann_db - ref_hann_db,
            wrap_phase_deg(point.hann.phase_deg - reference.hann.phase_deg),
            point.id_true_over_ref,
            point.id_fb_over_ref,
            point.vq_peak_v,
            point.duty_peak,
            point.hann_vs_ls_gain_db,
            point.hann_vs_ls_phase_deg,
            point.saturated_ticks
        );
    }
    fs::write(path, out).map_err(|error| format!("cannot write {}: {error}", path.display()))
}

struct StepMetrics {
    target_a: f64,
    initial_a: f64,
    final_a: f64,
    peak_a: f64,
    rise_10_90_ms: Option<f64>,
    settle_2pct_ms: Option<f64>,
    overshoot_pct: f64,
    steady_error_ma: f64,
    vq_peak_v: f64,
    duty_peak: f64,
    saturated_ticks: u32,
    max_continuous_saturation_ms: f64,
    saturation_recovery_ms: Option<f64>,
}

fn crossing_ms(
    rows: &[WaveSample],
    signal: impl Fn(&WaveSample) -> f64,
    initial: f64,
    delta: f64,
    fraction: f64,
) -> Option<f64> {
    if delta.abs() <= 1.0e-12 {
        return None;
    }
    let level = initial + fraction * delta;
    let first = rows.first()?;
    let mut previous = signal(first);
    let mut previous_t = first.t_ms;
    for row in rows.iter().skip(1) {
        let current = signal(row);
        let crossed = if delta > 0.0 {
            previous < level && current >= level
        } else {
            previous > level && current <= level
        };
        let span = current - previous;
        if crossed && span.abs() > 1.0e-15 {
            let alpha = (level - previous) / span;
            return Some(previous_t + alpha * (row.t_ms - previous_t));
        }
        previous = current;
        previous_t = row.t_ms;
    }
    None
}

fn analyze_step(
    rows: &[WaveSample],
    target_a: f64,
    report: &ClosedLoopReport,
) -> Result<StepMetrics, String> {
    let first = rows.first().ok_or_else(|| "empty step trace".to_string())?;
    let initial_a = first.iq;
    let tail = rows.len().min(400);
    let tail_start = rows.len() - tail;
    let tail_rows = rows
        .get(tail_start..)
        .ok_or_else(|| "bad step tail window".to_string())?;
    let final_a = tail_rows.iter().map(|row| row.iq).sum::<f64>() / tail as f64;
    let delta = final_a - initial_a;
    let peak_a = rows
        .iter()
        .map(|row| row.iq)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_a = rows.iter().map(|row| row.iq).fold(f64::INFINITY, f64::min);
    let excursion = if delta >= 0.0 {
        peak_a - final_a
    } else {
        final_a - min_a
    };
    let overshoot_pct = if delta.abs() > 1.0e-12 {
        (excursion / delta.abs()).max(0.0) * 100.0
    } else {
        0.0
    };
    let rise_10_90_ms = match (
        crossing_ms(rows, |row| row.iq, initial_a, delta, 0.1),
        crossing_ms(rows, |row| row.iq, initial_a, delta, 0.9),
    ) {
        (Some(low), Some(high)) => Some(high - low),
        _ => None,
    };
    let band = 0.02 * delta.abs();
    let mut last_out = None;
    for (index, row) in rows.iter().enumerate() {
        if (row.iq - final_a).abs() > band {
            last_out = Some(index);
        }
    }
    let settle_2pct_ms = match last_out {
        None => Some(0.0),
        Some(index) => rows.get(index + 1).map(|row| row.t_ms),
    };
    let vmax = v_max_v();
    let mut saturated_run = 0.0_f64;
    let mut current_run = 0.0_f64;
    let mut last_sat_tick: Option<usize> = None;
    for (index, row) in rows.iter().enumerate() {
        if row.vq_v.abs() >= vmax - 0.01 {
            current_run += 1.0;
            saturated_run = saturated_run.max(current_run);
            last_sat_tick = Some(index);
        } else {
            current_run = 0.0;
        }
    }
    let max_continuous_saturation_ms = saturated_run * T_PWM_S * 1.0e3;
    let saturation_recovery_ms = match last_sat_tick {
        None => None,
        Some(last) => {
            let mut recover = None;
            for row in rows.iter().skip(last + 1) {
                if (row.iq - final_a).abs() <= band {
                    recover = Some(row.t_ms - rows[last].t_ms);
                    break;
                }
            }
            recover
        }
    };
    Ok(StepMetrics {
        target_a,
        initial_a,
        final_a,
        peak_a,
        rise_10_90_ms,
        settle_2pct_ms,
        overshoot_pct,
        steady_error_ma: (final_a - target_a) * 1.0e3,
        vq_peak_v: rows
            .iter()
            .map(|row| row.vq_v.abs())
            .fold(0.0_f64, f64::max),
        duty_peak: rows.iter().map(|row| row.duty_peak).fold(0.0_f64, f64::max),
        saturated_ticks: report.saturated_ticks,
        max_continuous_saturation_ms,
        saturation_recovery_ms,
    })
}

#[derive(Clone, Copy, Debug)]
struct NoiseMetrics {
    points: usize,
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
}

struct NoiseRun {
    mode: &'static str,
    target_a: f64,
    seed: u64,
    wave_csv: String,
    metrics: NoiseMetrics,
}

fn mean_std(win: &[WaveSample], signal: impl Fn(&WaveSample) -> f64) -> (f64, f64, f64) {
    let n = win.len() as f64;
    let mean = win.iter().map(&signal).sum::<f64>() / n;
    let sum_sq = win
        .iter()
        .map(|row| {
            let diff = signal(row) - mean;
            diff * diff
        })
        .sum::<f64>();
    let std = if win.len() > 1 {
        (sum_sq / (n - 1.0)).sqrt()
    } else {
        f64::NAN
    };
    let rms = (sum_sq / n).sqrt();
    (mean, std, rms)
}

fn noise_metrics(wave: &[WaveSample]) -> Result<NoiseMetrics, String> {
    let win = wave
        .get(NOISE_WINDOW_START..NOISE_WINDOW_END)
        .ok_or_else(|| "noise wave shorter than frozen window".to_string())?;
    let (iq_true_mean_a, iq_true_std_a, iq_true_rms_ac_a) = mean_std(win, |r| r.iq);
    let (id_true_mean_a, id_true_std_a, id_true_rms_ac_a) = mean_std(win, |r| r.id);
    let (iq_fb_mean_a, iq_fb_std_a, iq_fb_rms_ac_a) = mean_std(win, |r| r.iq_fb);
    let (id_fb_mean_a, id_fb_std_a, id_fb_rms_ac_a) = mean_std(win, |r| r.id_fb);
    let (vq_mean_v, vq_std_v, vq_rms_ac_v) = mean_std(win, |r| r.vq_v);
    let (duty_mean, duty_std, duty_rms_ac) = mean_std(win, |r| r.duty_peak);
    Ok(NoiseMetrics {
        points: win.len(),
        iq_true_mean_a,
        id_true_mean_a,
        iq_fb_mean_a,
        id_fb_mean_a,
        vq_mean_v,
        duty_mean,
        iq_true_std_a,
        id_true_std_a,
        iq_fb_std_a,
        id_fb_std_a,
        vq_std_v,
        duty_std,
        iq_true_rms_ac_a,
        id_true_rms_ac_a,
        iq_fb_rms_ac_a,
        id_fb_rms_ac_a,
        vq_rms_ac_v,
        duty_rms_ac,
    })
}

struct DeadtimeScenario {
    name: &'static str,
    iq_ref_a: f64,
    comp: bool,
    calibrated: bool,
}

const DEADTIME_SCENARIOS: [DeadtimeScenario; 6] = [
    DeadtimeScenario {
        name: "cal_pos_off",
        iq_ref_a: 0.9,
        comp: false,
        calibrated: true,
    },
    DeadtimeScenario {
        name: "cal_pos_on",
        iq_ref_a: 0.9,
        comp: true,
        calibrated: true,
    },
    DeadtimeScenario {
        name: "cal_neg_off",
        iq_ref_a: -0.9,
        comp: false,
        calibrated: true,
    },
    DeadtimeScenario {
        name: "cal_neg_on",
        iq_ref_a: -0.9,
        comp: true,
        calibrated: true,
    },
    DeadtimeScenario {
        name: "uncal_low_off",
        iq_ref_a: 0.05,
        comp: false,
        calibrated: false,
    },
    DeadtimeScenario {
        name: "uncal_low_on",
        iq_ref_a: 0.05,
        comp: true,
        calibrated: false,
    },
];

fn deadtime_config(
    bw_rad_s: f64,
    deadtime_s: f64,
    latency_ticks: u8,
    scenario: &DeadtimeScenario,
) -> ClosedLoopConfig {
    let mut cfg = ClosedLoopConfig::nominal();
    cfg.ticks = DEADTIME_TICKS;
    cfg.metrics_window_ticks = DEADTIME_WINDOW;
    cfg.speed = SpeedMode::FixedMechRpm(30.0);
    cfg.iq_ref_a = scenario.iq_ref_a;
    cfg.id_ref_a = 0.0;
    cfg.iq_sine = None;
    cfg.enable_tls = false;
    cfg.preloaded_calibration = scenario.calibrated;
    cfg.deadtime_comp = scenario.comp;
    cfg.deadtime_s = deadtime_s;
    cfg.pwm_latency_ticks = latency_ticks;
    cfg.current_bw_rad_s = bw_rad_s;
    cfg.record_frames = false;
    cfg.record_waveform = true;
    cfg
}

fn opt_ms(value: Option<f64>) -> String {
    value.map_or_else(|| "null".to_string(), |v| format!("{v:.4}"))
}

fn run_sweeps(
    args: &Args,
    out: &Path,
    waves: &Path,
    deadtime_s: f64,
) -> Result<Vec<Vec<SweepPoint>>, String> {
    let mut sweep_points = Vec::new();
    for amp in [args.amp_high, args.amp_low] {
        let mut points = Vec::with_capacity(SWEEP_FREQS.len());
        for &freq in &SWEEP_FREQS {
            let mut cfg = base_config(args.bw_rad_s, deadtime_s, SWEEP_TICKS, args.latency_ticks);
            cfg.iq_sine = Some(IqSineRef {
                bias_a: 0.0,
                amplitude_a: amp,
                freq_hz: freq,
                start_tick: 0,
            });
            let report = run_closed_loop(&cfg)
                .map_err(|error| format!("sweep {freq} Hz: closed loop failed: {error}"))?;
            check_safe(&format!("sweep {freq} Hz"), &report)?;
            let wave_path = waves.join(format!("sine_{amp:.3}a_{freq:.0}hz.csv"));
            write_wave(&wave_path, &report.waveform)?;
            let point = sweep_point(&report.waveform, freq, amp, &report)?;
            if point.saturated_ticks != 0 {
                return Err(format!(
                    "sweep {freq} Hz: saturated_ticks={}",
                    point.saturated_ticks
                ));
            }
            points.push(point);
        }
        let csv_path = out.join(format!("frequency_response_{amp:.3}a.csv"));
        write_frequency_csv(&csv_path, &points, 10.0)?;
        sweep_points.push(points);
    }
    Ok(sweep_points)
}

fn run_steps(args: &Args, waves: &Path, deadtime_s: f64) -> Result<Vec<StepMetrics>, String> {
    let mut step_metrics = Vec::new();
    for target in [0.1_f64, 0.9_f64] {
        let mut cfg = base_config(args.bw_rad_s, deadtime_s, STEP_TICKS, args.latency_ticks);
        cfg.iq_ref_a = target;
        let report =
            run_closed_loop(&cfg).map_err(|error| format!("step {target} A failed: {error}"))?;
        check_safe(&format!("step {target} A"), &report)?;
        let wave_path = waves.join(format!("step_{target:.1}a.csv"));
        write_wave(&wave_path, &report.waveform)?;
        let metrics = analyze_step(&report.waveform, target, &report)?;
        step_metrics.push(metrics);
    }
    Ok(step_metrics)
}

fn run_noise(args: &Args, waves: &Path, deadtime_s: f64) -> Result<Vec<NoiseRun>, String> {
    let mut runs = Vec::new();
    for (mode_name, target) in NOISE_MODES {
        for (seed_index, seed) in NOISE_SEEDS.iter().enumerate() {
            let mut cfg = base_config(args.bw_rad_s, deadtime_s, NOISE_TICKS, args.latency_ticks);
            cfg.iq_ref_a = target;
            cfg.iq_sine = None;
            cfg.sigma_amps = NOISE_SIGMA;
            cfg.seed = *seed;
            let report = run_closed_loop(&cfg)
                .map_err(|error| format!("noise {mode_name} seed {seed} failed: {error}"))?;
            check_safe(&format!("noise {mode_name} seed {seed}"), &report)?;
            let file_name = format!("noise_{mode_name}_seed{}.csv", seed_index + 1);
            write_wave(&waves.join(&file_name), &report.waveform)?;
            runs.push(NoiseRun {
                mode: mode_name,
                target_a: target,
                seed: *seed,
                wave_csv: format!("waves/{file_name}"),
                metrics: noise_metrics(&report.waveform)?,
            });
        }
    }
    Ok(runs)
}

fn run_deadtime(args: &Args, waves: &Path, deadtime_s: f64) -> Result<bool, String> {
    for scenario in &DEADTIME_SCENARIOS {
        let cfg = deadtime_config(args.bw_rad_s, deadtime_s, args.latency_ticks, scenario);
        let report = run_closed_loop(&cfg)
            .map_err(|error| format!("deadtime {} failed: {error}", scenario.name))?;
        check_safe(&format!("deadtime {}", scenario.name), &report)?;
        write_wave(
            &waves.join(format!("deadtime_{}.csv", scenario.name)),
            &report.waveform,
        )?;
    }
    let uncal_off = fs::read(waves.join("deadtime_uncal_low_off.csv"))
        .map_err(|error| format!("cannot read uncal off wave: {error}"))?;
    let uncal_on = fs::read(waves.join("deadtime_uncal_low_on.csv"))
        .map_err(|error| format!("cannot read uncal on wave: {error}"))?;
    let strict_zero_change = uncal_off == uncal_on;
    if !strict_zero_change {
        return Err("uncalibrated deadtime compensation changed the waveform".to_string());
    }
    Ok(strict_zero_change)
}

fn write_summary(
    args: &Args,
    out: &Path,
    step_metrics: &[StepMetrics],
    noise_runs: &[NoiseRun],
    strict_zero_change: bool,
) -> Result<(), String> {
    let (kp, ki) = hop_rate(args.bw_rad_s);
    let mut json = String::new();
    let _ = writeln!(json, "{{");
    let _ = writeln!(json, "  \"label\": \"{}\",", args.label);
    let _ = writeln!(json, "  \"bw_rad_s\": {:.6},", args.bw_rad_s);
    let _ = writeln!(
        json,
        "  \"design_hz\": {:.6},",
        args.bw_rad_s / std::f64::consts::TAU
    );
    let _ = writeln!(json, "  \"kp_v_per_a\": {kp:.6},");
    let _ = writeln!(json, "  \"ki_v_per_a_s\": {ki:.6},");
    let _ = writeln!(json, "  \"deadtime_ns\": {:.1},", args.deadtime_ns);
    let _ = writeln!(json, "  \"deadtime_comp\": false,");
    let _ = writeln!(json, "  \"pwm_latency_ticks\": {},", args.latency_ticks);
    let _ = writeln!(json, "  \"sweep_ticks\": {SWEEP_TICKS},");
    let _ = writeln!(json, "  \"sweep_discard\": {SWEEP_DISCARD},");
    let _ = writeln!(json, "  \"sweep_amp_high_a\": {},", args.amp_high);
    let _ = writeln!(json, "  \"sweep_amp_low_a\": {},", args.amp_low);
    let _ = writeln!(json, "  \"noise_sigma_amps\": {NOISE_SIGMA},");
    let _ = writeln!(json, "  \"noise_ticks\": {NOISE_TICKS},");
    let _ = writeln!(json, "  \"noise_window_start\": {NOISE_WINDOW_START},");
    let _ = writeln!(json, "  \"noise_window_end\": {NOISE_WINDOW_END},");
    let seeds = NOISE_SEEDS
        .iter()
        .map(|seed| seed.to_string())
        .collect::<Vec<_>>()
        .join(", ");
    let _ = writeln!(json, "  \"noise_seeds\": [{seeds}],");
    let _ = writeln!(json, "  \"d_max\": {:.4},", hw::D_MAX);
    let _ = writeln!(json, "  \"v_max_v\": {:.6},", v_max_v());
    let _ = writeln!(json, "  \"steps\": [");
    for (index, step) in step_metrics.iter().enumerate() {
        let comma = if index + 1 == step_metrics.len() {
            ""
        } else {
            ","
        };
        let _ = writeln!(
            json,
            "    {{\"target_a\": {:.4}, \"initial_a\": {:.6}, \"final_a\": {:.6}, \"peak_a\": {:.6}, \"rise_10_90_ms\": {}, \"settle_2pct_ms\": {}, \"overshoot_pct\": {:.6}, \"steady_error_ma\": {:.6}, \"vq_peak_v\": {:.6}, \"duty_peak\": {:.6}, \"saturated_ticks\": {}, \"max_continuous_saturation_ms\": {:.6}, \"saturation_recovery_ms\": {}}}{comma}",
            step.target_a,
            step.initial_a,
            step.final_a,
            step.peak_a,
            opt_ms(step.rise_10_90_ms),
            opt_ms(step.settle_2pct_ms),
            step.overshoot_pct,
            step.steady_error_ma,
            step.vq_peak_v,
            step.duty_peak,
            step.saturated_ticks,
            step.max_continuous_saturation_ms,
            opt_ms(step.saturation_recovery_ms)
        );
    }
    let _ = writeln!(json, "  ],");
    let _ = writeln!(json, "  \"noise_runs\": [");
    for (index, run) in noise_runs.iter().enumerate() {
        let m = run.metrics;
        let comma = if index + 1 == noise_runs.len() {
            ""
        } else {
            ","
        };
        let _ = writeln!(
            json,
            "    {{\"mode\": \"{}\", \"target_a\": {:.3}, \"seed\": {}, \"wave_csv\": \"{}\", \"points\": {}, \"iq_true_mean_a\": {:.9}, \"id_true_mean_a\": {:.9}, \"iq_fb_mean_a\": {:.9}, \"id_fb_mean_a\": {:.9}, \"vq_mean_v\": {:.9}, \"duty_mean\": {:.9}, \"iq_true_std_a\": {:.9}, \"id_true_std_a\": {:.9}, \"iq_fb_std_a\": {:.9}, \"id_fb_std_a\": {:.9}, \"vq_std_v\": {:.9}, \"duty_std\": {:.9}, \"iq_true_rms_ac_a\": {:.9}, \"id_true_rms_ac_a\": {:.9}, \"iq_fb_rms_ac_a\": {:.9}, \"id_fb_rms_ac_a\": {:.9}, \"vq_rms_ac_v\": {:.9}, \"duty_rms_ac\": {:.9}}}{comma}",
            run.mode,
            run.target_a,
            run.seed,
            run.wave_csv,
            m.points,
            m.iq_true_mean_a,
            m.id_true_mean_a,
            m.iq_fb_mean_a,
            m.id_fb_mean_a,
            m.vq_mean_v,
            m.duty_mean,
            m.iq_true_std_a,
            m.id_true_std_a,
            m.iq_fb_std_a,
            m.id_fb_std_a,
            m.vq_std_v,
            m.duty_std,
            m.iq_true_rms_ac_a,
            m.id_true_rms_ac_a,
            m.iq_fb_rms_ac_a,
            m.id_fb_rms_ac_a,
            m.vq_rms_ac_v,
            m.duty_rms_ac
        );
    }
    let _ = writeln!(json, "  ],");
    let _ = writeln!(json, "  \"uncal_equal\": {strict_zero_change},");
    let _ = writeln!(json, "  \"sweep_frequencies_hz\": [");
    let freqs = SWEEP_FREQS
        .iter()
        .map(|freq| format!("{freq}"))
        .collect::<Vec<_>>()
        .join(", ");
    let _ = writeln!(json, "    {freqs}");
    let _ = writeln!(json, "  ]");
    let _ = writeln!(json, "}}");
    fs::write(out.join("summary.json"), json)
        .map_err(|error| format!("cannot write summary.json: {error}"))?;

    let mut md = String::new();
    let _ = writeln!(md, "# Current loop evaluation `{}`", args.label);
    let _ = writeln!(md);
    let _ = writeln!(
        md,
        "- bw={:.3} rad/s (design {:.3} Hz), Kp={kp:.4} V/A, Ki={ki:.2} V/(A*s), deadtime={:.0} ns, comp=false, latency={} tick",
        args.bw_rad_s,
        args.bw_rad_s / std::f64::consts::TAU,
        args.deadtime_ns,
        args.latency_ticks
    );
    let _ = writeln!(
        md,
        "- sweep amplitudes: {} A and {} A peak",
        args.amp_high, args.amp_low
    );
    let _ = writeln!(md, "\n## Steps");
    let _ = writeln!(
        md,
        "| target A | final A | peak A | rise ms | ts2 ms | OS % | SSE mA | vq pk V | duty pk | sat ticks | max cont sat ms | recovery ms |"
    );
    let _ = writeln!(
        md,
        "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"
    );
    for step in step_metrics {
        let _ = writeln!(
            md,
            "| {:.1} | {:.6} | {:.6} | {} | {} | {:.4} | {:.4} | {:.4} | {:.5} | {} | {:.4} | {} |",
            step.target_a,
            step.final_a,
            step.peak_a,
            step.rise_10_90_ms
                .map_or_else(|| "n/a".to_string(), |v| format!("{v:.3}")),
            step.settle_2pct_ms
                .map_or_else(|| "n/a".to_string(), |v| format!("{v:.3}")),
            step.overshoot_pct,
            step.steady_error_ma,
            step.vq_peak_v,
            step.duty_peak,
            step.saturated_ticks,
            step.max_continuous_saturation_ms,
            step.saturation_recovery_ms
                .map_or_else(|| "n/a".to_string(), |v| format!("{v:.3}"))
        );
    }
    let _ = writeln!(
        md,
        "\n## Frozen noise window [0.20, 0.60] s (8000 points, ddof=1)"
    );
    for run in noise_runs {
        let m = run.metrics;
        let _ = writeln!(
            md,
            "- {} seed={}: iq_true {:.3}/{:.3} mA, id_true {:.3}/{:.3} mA, iq_fb {:.3}/{:.3} mA, id_fb {:.3}/{:.3} mA, vq {:.2}/{:.2} mV, duty {:.6}/{:.6} (mean/std)",
            run.mode,
            run.seed,
            m.iq_true_mean_a * 1e3,
            m.iq_true_std_a * 1e3,
            m.id_true_mean_a * 1e3,
            m.id_true_std_a * 1e3,
            m.iq_fb_mean_a * 1e3,
            m.iq_fb_std_a * 1e3,
            m.id_fb_mean_a * 1e3,
            m.id_fb_std_a * 1e3,
            m.vq_mean_v * 1e3,
            m.vq_std_v * 1e3,
            m.duty_mean,
            m.duty_std
        );
    }
    let _ = writeln!(
        md,
        "\n## Deadtime switch study (30 rpm mech)\n- uncalibrated low-current strict zero change: {strict_zero_change}"
    );
    fs::write(out.join("summary.md"), md)
        .map_err(|error| format!("cannot write summary.md: {error}"))?;
    Ok(())
}

fn run(args: &Args) -> Result<(), String> {
    let out = &args.out_dir;
    let waves = out.join("waves");
    fs::create_dir_all(&waves)
        .map_err(|error| format!("cannot create {}: {error}", waves.display()))?;
    let deadtime_s = args.deadtime_ns * 1.0e-9;
    let sweep_points = run_sweeps(args, out, &waves, deadtime_s)?;
    let step_metrics = run_steps(args, &waves, deadtime_s)?;
    let noise_runs = run_noise(args, &waves, deadtime_s)?;
    let strict_zero_change = run_deadtime(args, &waves, deadtime_s)?;
    write_summary(args, out, &step_metrics, &noise_runs, strict_zero_change)?;
    let (kp, ki) = hop_rate(args.bw_rad_s);
    let noise_summary = noise_runs
        .iter()
        .map(|run| {
            format!(
                "{}:seed={}:iq={:.3}mA,id={:.3}mA,fb_q={:.3}mA,fb_d={:.3}mA,vq={:.2}mV,duty={:.6}",
                run.mode,
                run.seed,
                run.metrics.iq_true_std_a * 1e3,
                run.metrics.id_true_std_a * 1e3,
                run.metrics.iq_fb_std_a * 1e3,
                run.metrics.id_fb_std_a * 1e3,
                run.metrics.vq_std_v * 1e3,
                run.metrics.duty_std
            )
        })
        .collect::<Vec<_>>()
        .join(" | ");
    println!(
        "eval {} done: Kp={kp:.4} Ki={ki:.2} sweep_points={} | {noise_summary} | uncal_equal={strict_zero_change}",
        args.label,
        sweep_points.iter().map(Vec::len).sum::<usize>()
    );
    Ok(())
}

fn main() -> ExitCode {
    if std::env::args().any(|a| a == "--help" || a == "-h") {
        println!("{}", usage());
        return ExitCode::SUCCESS;
    }
    match parse_args() {
        Ok(args) => match run(&args) {
            Ok(()) => ExitCode::SUCCESS,
            Err(error) => {
                eprintln!("current_loop_eval: {error}");
                ExitCode::FAILURE
            }
        },
        Err(error) => {
            eprintln!("current_loop_eval: {error}\n{}", usage());
            ExitCode::from(2)
        }
    }
}
