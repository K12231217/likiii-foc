//! 饱和期电阻压降跟踪抗饱和回归：线性零改动、正/负饱和、换向、R−15% 失配、BEMF 解耦。

use contracts::motor::protocol_types::DqTarget;
use foc_fast_core::motor::service_math::INV_SQRT3;
use foc_fast_core::{CurrentLoop, Dq, MotorParams};

const R_OHM: f32 = 5.16;
const L_H: f32 = 2.38e-3;
const FLUX_WB: f32 = 0.23 / (1.5 * 14.0);
const DT_S: f32 = 50e-6;
const VBUS_V: f32 = 24.0;
const VBUS_LOW_V: f32 = 12.0;
const BW: f32 = 5_500.0;

fn params(r_ohm: f32, l_h: f32) -> MotorParams {
    MotorParams {
        r_ohm,
        ld_h: l_h,
        lq_h: l_h,
        flux_wb: FLUX_WB,
    }
}

fn voltage_limit(vbus_v: f32) -> f32 {
    (2.0 * 0.80 - 1.0) * INV_SQRT3 * vbus_v
}

fn new_loop(bw: f32) -> CurrentLoop {
    let Some(current_loop) = CurrentLoop::new(params(R_OHM, L_H), bw) else {
        panic!("valid motor parameters rejected");
    };
    current_loop
}

fn plant_rl_step(current_a: f32, voltage_v: f32, r_ohm: f32, l_h: f32) -> f32 {
    let decay = (-r_ohm * DT_S / l_h).exp();
    let gain = (1.0 - decay) / r_ohm;
    decay * current_a + gain * voltage_v
}

fn simulate_q(
    r_plant: f32,
    l_plant: f32,
    vbus_v: f32,
    pre_ticks: usize,
    pre_target: f32,
    post_target: f32,
    ticks: usize,
) -> Vec<f32> {
    let mut current_loop = new_loop(BW);
    let mut current_a = 0.0_f32;
    let mut trace = Vec::with_capacity(ticks);
    for tick in 0..ticks {
        let target = if tick < pre_ticks {
            pre_target
        } else {
            post_target
        };
        let volts = current_loop.current_loop(
            Dq {
                d_amps: 0.0,
                q_amps: current_a,
            },
            DqTarget {
                d_amps: 0.0,
                q_amps: target,
            },
            0.0,
            vbus_v,
            DT_S,
        );
        current_a = plant_rl_step(current_a, volts.q_v, r_plant, l_plant);
        trace.push(current_a);
    }
    trace
}

fn settle_ticks(trace: &[f32], start: usize, target: f32, tol: f32) -> Option<usize> {
    let mut last_violation = None;
    for (offset, value) in trace.iter().enumerate().skip(start) {
        if (value - target).abs() > tol {
            last_violation = Some(offset - start + 1);
        }
    }
    let elapsed = last_violation?;
    if start + elapsed >= trace.len() {
        None
    } else {
        Some(elapsed)
    }
}

fn peak_overshoot_pct(trace: &[f32], start: usize, target: f32) -> f32 {
    let tail = &trace[start..];
    if target > 0.0 {
        let peak = tail.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        (peak - target).max(0.0) / target * 100.0
    } else if target < 0.0 {
        let trough = tail.iter().copied().fold(f32::INFINITY, f32::min);
        (target - trough).max(0.0) / target.abs() * 100.0
    } else {
        0.0
    }
}

#[test]
fn linear_region_preserves_backward_euler_pi() {
    let kp = L_H * BW;
    let ki = R_OHM * BW;
    let mut current_loop = new_loop(BW);
    let mut integral_v = 0.0_f32;
    let mut current_a = 0.0_f32;
    let vbus_v = 48.0;
    let limit_v = voltage_limit(vbus_v);
    for tick in 0..128_usize {
        let target = if tick % 2 == 0 { 0.1 } else { -0.08 };
        let error = target - current_a;
        let p_v = kp * error;
        let candidate_v = integral_v + ki * error * DT_S;
        let expected_v = p_v + candidate_v;
        assert!(
            expected_v.abs() < limit_v,
            "test sequence unexpectedly saturated at tick {tick}: {expected_v}"
        );
        let volts = current_loop.current_loop(
            Dq {
                d_amps: 0.0,
                q_amps: current_a,
            },
            DqTarget {
                d_amps: 0.0,
                q_amps: target,
            },
            0.0,
            vbus_v,
            DT_S,
        );
        assert_eq!(volts.q_v.to_bits(), expected_v.to_bits(), "tick {tick}");
        assert_eq!(volts.d_v.to_bits(), 0.0_f32.to_bits(), "tick {tick}");
        integral_v = expected_v - p_v;
        current_a = plant_rl_step(current_a, volts.q_v, R_OHM, L_H);
    }
}

#[test]
fn positive_saturation_tracks_resistive_equilibrium_and_settles_fast() {
    let trace = simulate_q(R_OHM, L_H, VBUS_V, 0, 0.0, 0.9, 200);
    let settle = settle_ticks(&trace, 0, 0.9, 0.018);
    assert!(
        settle.is_some_and(|ticks| ticks <= 27),
        "settle={settle:?} baseline would need 29 ticks"
    );
    assert!(peak_overshoot_pct(&trace, 0, 0.9) <= 1.0);
    assert!((trace[199] - 0.9).abs() < 1.0e-3);
}

#[test]
fn negative_saturation_is_symmetric_and_settles_fast() {
    let trace = simulate_q(R_OHM, L_H, VBUS_V, 0, 0.0, -0.9, 200);
    let settle = settle_ticks(&trace, 0, -0.9, 0.018);
    assert!(
        settle.is_some_and(|ticks| ticks <= 27),
        "settle={settle:?} baseline would need 29 ticks"
    );
    assert!(peak_overshoot_pct(&trace, 0, -0.9) <= 1.0);
    assert!((trace[199] + 0.9).abs() < 1.0e-3);
}

#[test]
fn d_axis_positive_saturation_uses_the_same_resistive_tracking() {
    let mut current_loop = new_loop(BW);
    let mut current_a = 0.0_f32;
    let mut trace = Vec::with_capacity(200);
    for _ in 0..200 {
        let volts = current_loop.current_loop(
            Dq {
                d_amps: current_a,
                q_amps: 0.0,
            },
            DqTarget {
                d_amps: 0.9,
                q_amps: 0.0,
            },
            0.0,
            VBUS_V,
            DT_S,
        );
        current_a = plant_rl_step(current_a, volts.d_v, R_OHM, L_H);
        trace.push(current_a);
    }
    let settle = settle_ticks(&trace, 0, 0.9, 0.018);
    assert!(
        settle.is_some_and(|ticks| ticks <= 27),
        "d-axis settle={settle:?}"
    );
    assert!(peak_overshoot_pct(&trace, 0, 0.9) <= 1.0);
    assert!((trace[199] - 0.9).abs() < 1.0e-3);
}

#[test]
fn full_reversal_is_faster_and_not_ringing() {
    let trace = simulate_q(R_OHM, L_H, VBUS_V, 200, 0.9, -0.9, 400);
    let settle = settle_ticks(&trace, 200, -0.9, 0.018);
    assert!(
        settle.is_some_and(|ticks| ticks <= 32),
        "reversal settle={settle:?} baseline would need 39 ticks"
    );
    let overshoot = peak_overshoot_pct(&trace, 200, -0.9);
    assert!(overshoot <= 1.0, "overshoot={overshoot}%");
    let tail = &trace[300..];
    let tail_max = tail
        .iter()
        .map(|value| (value + 0.9).abs())
        .fold(0.0_f32, f32::max);
    assert!(tail_max < 1.0e-3, "tail error={tail_max}");
}

#[test]
fn cold_copper_r_minus_15_percent_low_voltage_is_damped() {
    let r_plant = 0.85 * R_OHM;
    let trace = simulate_q(r_plant, L_H, VBUS_LOW_V, 0, 0.0, 0.9, 200);
    let settle = settle_ticks(&trace, 0, 0.9, 0.018);
    assert!(
        settle.is_some_and(|ticks| ticks <= 32),
        "R-15% settle={settle:?} baseline would need 35 ticks"
    );
    let overshoot = peak_overshoot_pct(&trace, 0, 0.9);
    assert!(overshoot <= 2.5, "R-15% overshoot={overshoot}%");
    let tail = &trace[120..];
    let tail_min = tail.iter().copied().fold(f32::INFINITY, f32::min);
    let tail_max = tail.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    assert!(
        tail_max - tail_min < 3.0e-3,
        "R-15% tail ringing={}",
        tail_max - tail_min
    );
    assert!((trace[199] - 0.9).abs() < 2.0e-3);
}

fn dq_derivative(state: (f32, f32), voltage: (f32, f32), omega_e: f32) -> (f32, f32) {
    let (i_d, i_q) = state;
    let (v_d, v_q) = voltage;
    (
        (v_d - R_OHM * i_d + omega_e * L_H * i_q) / L_H,
        (v_q - R_OHM * i_q - omega_e * (L_H * i_d + FLUX_WB)) / L_H,
    )
}

fn plant_dq_step(i_d: f32, i_q: f32, v_d: f32, v_q: f32, omega_e: f32) -> (f32, f32) {
    let mut state = (i_d, i_q);
    let voltage = (v_d, v_q);
    let h = DT_S / 4.0;
    for _ in 0..4 {
        let (k1_d, k1_q) = dq_derivative(state, voltage, omega_e);
        let (k2_d, k2_q) = dq_derivative(
            (state.0 + 0.5 * h * k1_d, state.1 + 0.5 * h * k1_q),
            voltage,
            omega_e,
        );
        let (k3_d, k3_q) = dq_derivative(
            (state.0 + 0.5 * h * k2_d, state.1 + 0.5 * h * k2_q),
            voltage,
            omega_e,
        );
        let (k4_d, k4_q) =
            dq_derivative((state.0 + h * k3_d, state.1 + h * k3_q), voltage, omega_e);
        state.0 += h / 6.0 * (k1_d + 2.0 * k2_d + 2.0 * k3_d + k4_d);
        state.1 += h / 6.0 * (k1_q + 2.0 * k2_q + 2.0 * k3_q + k4_q);
    }
    state
}

#[test]
fn back_emf_decoupling_with_omega_500_tracks_without_d_axis_disturbance() {
    let omega_e = 500.0_f32;
    let mut current_loop = new_loop(BW);
    let mut i_d = 0.0_f32;
    let mut i_q = 0.0_f32;
    let mut max_i_d = 0.0_f32;
    let limit_v = voltage_limit(VBUS_V);
    let mut trace = Vec::with_capacity(200);
    for _ in 0..200 {
        let volts = current_loop.current_loop(
            Dq {
                d_amps: i_d,
                q_amps: i_q,
            },
            DqTarget {
                d_amps: 0.0,
                q_amps: 0.5,
            },
            omega_e,
            VBUS_V,
            DT_S,
        );
        let magnitude = volts.d_v * volts.d_v + volts.q_v * volts.q_v;
        assert!(
            magnitude <= limit_v * limit_v + 1.0e-3,
            "voltage circle violated: {magnitude}"
        );
        (i_d, i_q) = plant_dq_step(i_d, i_q, volts.d_v, volts.q_v, omega_e);
        max_i_d = max_i_d.max(i_d.abs());
        trace.push(i_q);
    }
    let settle = settle_ticks(&trace, 0, 0.5, 0.010);
    assert!(
        settle.is_some_and(|ticks| ticks <= 28),
        "omega=500 settle={settle:?} baseline would need 38 ticks"
    );
    assert!(max_i_d < 0.02, "max |id|={max_i_d}");
    assert!((trace[199] - 0.5).abs() < 1.0e-2);
}
