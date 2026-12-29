//! 生产 `FastLoop` 死区补偿路径回归：单次施加、未标定逐点零改动、正反转对称。

use contracts::joint::protocol_wire::modulation_to_duty_norm;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::ActiveCalibration;
use contracts::motor::protocol_types::{ClampedModulation, DqTarget, PhaseCurrent, Q15};
use foc_fast_core::motor::chain_foc::{clarke, park_with};
use foc_fast_core::motor::chain_sense::currents;
use foc_fast_core::{
    apply_deadtime_comp, DeadtimeCompConfig, DeadtimeCompState, FastInput, FastLoop, FastOutput,
    MotorParams, SenseParams, SinCos,
};

const MOTOR: MotorParams = MotorParams {
    r_ohm: 0.1,
    ld_h: 1e-4,
    lq_h: 1e-4,
    flux_wb: 0.01,
};

const BW: f32 = 1_000.0;
const DT: f32 = 50e-6;
const CFG: DeadtimeCompConfig = DeadtimeCompConfig {
    dt_duty: 0.01,
    i_hyst_amps: 0.01,
};

fn calibrated_loop(generation: u32) -> FastLoop {
    let Some(mut loop_) = FastLoop::new(SenseParams::nominal(), MOTOR, BW) else {
        panic!("valid motor params rejected");
    };
    let cal = ActiveCalibration::new(generation, [1.0; 3], [hw::ADC_MIDSCALE_CODE; 3]);
    loop_.set_calibration(&cal);
    loop_
}

fn assert_same_bits(left: &FastOutput, right: &FastOutput) {
    for (l, r) in left.duty.iter().zip(right.duty.iter()) {
        assert_eq!(l.get().raw(), r.get().raw());
    }
    assert_eq!(left.i_dq.d_amps.to_bits(), right.i_dq.d_amps.to_bits());
    assert_eq!(left.i_dq.q_amps.to_bits(), right.i_dq.q_amps.to_bits());
    assert_eq!(left.v_dq.d_v.to_bits(), right.v_dq.d_v.to_bits());
    assert_eq!(left.v_dq.q_v.to_bits(), right.v_dq.q_v.to_bits());
}

fn duty_differs(left: &FastOutput, right: &FastOutput) -> bool {
    left.duty
        .iter()
        .zip(right.duty.iter())
        .any(|(l, r)| l.get().raw() != r.get().raw())
}

#[test]
fn deadtime_compensation_is_applied_once_on_the_production_step_path() {
    let Some(mut plain) = FastLoop::new(SenseParams::nominal(), MOTOR, BW) else {
        panic!("plain loop rejected");
    };
    let mut production = calibrated_loop(1);
    let mut manual = calibrated_loop(1);
    assert_eq!(production.calibration_generation(), 1);
    assert_eq!(plain.calibration_generation(), 0);
    let frame = SinCos { sin: 0.0, cos: 1.0 };
    let mut manual_state = DeadtimeCompState::default();
    let mut double_state = DeadtimeCompState::default();
    for step in 0..32_u32 {
        let theta = (step as f32) * 0.01;
        let input = FastInput {
            code: [2_300, 1_800, 1_900],
            theta_e_rad: theta,
            omega_e_rad_s: 0.0,
            target: DqTarget {
                d_amps: 0.0,
                q_amps: 0.0,
            },
            vbus_v: 24.0,
            inv_vbus: 1.0 / 24.0,
            dt_s: DT,
        };
        let Some(plain_out) = plain.step_with_frame(input, frame) else {
            panic!("plain step rejected");
        };
        let Some(production_out) = production.step_with_frame_deadtime(input, frame, CFG, true)
        else {
            panic!("production step rejected");
        };
        let Some(mut manual_out) = manual.step_with_frame(input, frame) else {
            panic!("manual step rejected");
        };
        let phase_i = remove_zero_sequence(currents(&manual.sense(), input.code));
        manual_out.duty =
            apply_deadtime_comp(manual_out.duty, phase_i, CFG, &mut manual_state, true);
        assert_same_bits(&production_out, &manual_out);
        assert!(
            duty_differs(&plain_out, &production_out),
            "compensated duty must differ from uncompensated"
        );
        let double_duty =
            apply_deadtime_comp(manual_out.duty, phase_i, CFG, &mut double_state, true);
        assert!(
            production_out
                .duty
                .iter()
                .zip(double_duty.iter())
                .any(|(once, twice)| once.get().raw() != twice.get().raw()),
            "production path must apply deadtime compensation exactly once"
        );
    }
}

#[test]
fn uncalibrated_and_invalid_calibration_are_pointwise_zero_change() {
    let Some(mut plain) = FastLoop::new(SenseParams::nominal(), MOTOR, BW) else {
        panic!("plain loop rejected");
    };
    let Some(mut uncalibrated) = FastLoop::new(SenseParams::nominal(), MOTOR, BW) else {
        panic!("uncalibrated loop rejected");
    };
    assert_eq!(uncalibrated.calibration_generation(), 0);
    let Some(mut invalid) = FastLoop::new(SenseParams::nominal(), MOTOR, BW) else {
        panic!("invalid loop rejected");
    };
    let mut tampered = ActiveCalibration::new(3, [1.0; 3], [hw::ADC_MIDSCALE_CODE; 3]);
    tampered.crc ^= 1;
    invalid.set_calibration(&tampered);
    assert_eq!(invalid.calibration_generation(), 0);
    for step in 0..64_u32 {
        let theta = (step as f32) * 0.03;
        let (sin, cos) = theta.sin_cos();
        let frame = SinCos { sin, cos };
        let input = FastInput {
            code: [2_100, 2_020, 2_010],
            theta_e_rad: theta,
            omega_e_rad_s: 12.0,
            target: DqTarget {
                d_amps: 0.0,
                q_amps: 0.0,
            },
            vbus_v: 24.0,
            inv_vbus: 1.0 / 24.0,
            dt_s: DT,
        };
        let Some(plain_out) = plain.step_with_frame(input, frame) else {
            panic!("plain step rejected");
        };
        let Some(uncal_out) = uncalibrated.step_with_frame_deadtime(input, frame, CFG, false)
        else {
            panic!("uncalibrated step rejected");
        };
        assert_same_bits(&plain_out, &uncal_out);
        let Some(invalid_out) = invalid.step_with_frame_deadtime(
            input,
            frame,
            CFG,
            invalid.calibration_generation() != 0,
        ) else {
            panic!("invalid-cal step rejected");
        };
        assert_same_bits(&plain_out, &invalid_out);
    }
}

fn duty_delta(left: &FastOutput, right: &FastOutput) -> [f32; 3] {
    let mut delta = [0.0_f32; 3];
    for (slot, (l, r)) in delta
        .iter_mut()
        .zip(left.duty.iter().zip(right.duty.iter()))
    {
        *slot = modulation_to_duty_norm(*l) - modulation_to_duty_norm(*r);
    }
    delta
}

const RAMP_CFG: DeadtimeCompConfig = DeadtimeCompConfig {
    dt_duty: 0.004,
    i_hyst_amps: 0.02,
};

fn modulation_from_duty(duty: f32) -> ClampedModulation {
    ClampedModulation::new_clamped(Q15::from_ratio(2.0 * duty - 1.0))
}

fn phase(a: f32, b: f32, c: f32) -> PhaseCurrent {
    PhaseCurrent {
        a_amps: a,
        b_amps: b,
        c_amps: c,
    }
}

fn remove_zero_sequence(current: PhaseCurrent) -> PhaseCurrent {
    let common = (current.a_amps + current.b_amps + current.c_amps) * (1.0 / 3.0);
    PhaseCurrent {
        a_amps: current.a_amps - common,
        b_amps: current.b_amps - common,
        c_amps: current.c_amps - common,
    }
}

fn duty_d_volts(duty: [ClampedModulation; 3], vbus_v: f32) -> f32 {
    let [d_a, d_b, d_c] = duty.map(modulation_to_duty_norm);
    (2.0 * d_a - d_b - d_c) * vbus_v / 3.0
}

fn duty_norm(m: ClampedModulation) -> f32 {
    modulation_to_duty_norm(m)
}

#[test]
fn zero_band_linear_ramp_eliminates_negative_latch_bias() {
    let base = [
        modulation_from_duty(0.5),
        modulation_from_duty(0.45),
        modulation_from_duty(0.55),
    ];
    let base_a = duty_norm(base[0]);
    let mut state = DeadtimeCompState::default();
    let warm = apply_deadtime_comp(base, phase(-0.5, 0.5, -0.5), RAMP_CFG, &mut state, true);
    assert_eq!(state.sign, [-1, 1, -1]);
    assert!(
        duty_norm(warm[0]) < base_a - 0.003,
        "negative history must still shift saturated A by -dt"
    );

    let zero = apply_deadtime_comp(base, phase(0.0, 0.5, -0.5), RAMP_CFG, &mut state, true);
    assert_eq!(
        state.sign,
        [-1, 1, -1],
        "hysteresis sign observation must be preserved"
    );
    assert!(
        (duty_norm(zero[0]) - base_a).abs() < 1.0e-9,
        "zero current must produce strictly zero A-phase offset"
    );

    let pos = apply_deadtime_comp(base, phase(0.002, 0.5, -0.5), RAMP_CFG, &mut state, true);
    let neg = apply_deadtime_comp(base, phase(-0.002, 0.5, -0.5), RAMP_CFG, &mut state, true);
    let delta_pos = duty_norm(pos[0]) - base_a;
    let delta_neg = duty_norm(neg[0]) - base_a;
    let expected = 0.1 * RAMP_CFG.dt_duty;
    assert!(
        delta_pos > 0.0 && delta_pos < RAMP_CFG.dt_duty,
        "zero-band ramp must not jump to full dt: delta_pos={delta_pos}"
    );
    assert!(
        (delta_pos - expected).abs() < 2.0 / 32768.0,
        "delta_pos={delta_pos} expected={expected}"
    );
    assert!(
        (delta_pos + delta_neg).abs() < 2.0 / 32768.0,
        "odd-symmetric ramp violated: pos={delta_pos} neg={delta_neg}"
    );
    let delta_b = duty_norm(pos[1]) - duty_norm(base[1]);
    let delta_c = duty_norm(pos[2]) - duty_norm(base[2]);
    assert!(
        (delta_b - RAMP_CFG.dt_duty).abs() < 2.0 / 32768.0,
        "delta_b={delta_b}"
    );
    assert!(
        (delta_c + RAMP_CFG.dt_duty).abs() < 2.0 / 32768.0,
        "delta_c={delta_c}"
    );
}

#[test]
fn zero_phase_a_produces_zero_d_axis_disturbance() {
    let base = [
        modulation_from_duty(0.5),
        modulation_from_duty(0.45),
        modulation_from_duty(0.55),
    ];
    let histories = [None, Some(-0.5), Some(0.5)];
    for history in histories {
        let mut state = DeadtimeCompState::default();
        if let Some(i_a_hist) = history {
            let _ =
                apply_deadtime_comp(base, phase(i_a_hist, 0.5, -0.5), RAMP_CFG, &mut state, true);
        }
        let out = apply_deadtime_comp(base, phase(0.0, 0.5, -0.5), RAMP_CFG, &mut state, true);
        let da = duty_norm(out[0]) - duty_norm(base[0]);
        let db = duty_norm(out[1]) - duty_norm(base[1]);
        let dc = duty_norm(out[2]) - duty_norm(base[2]);
        let d_axis = 2.0 * da - db - dc;
        assert!(
            d_axis.abs() < 1.0e-4,
            "history={history:?} d_axis={d_axis} delta=[{da},{db},{dc}]"
        );
    }
}

const PROD_CFG: DeadtimeCompConfig = DeadtimeCompConfig::from_timing(55.0e-9, DT, 0.02);

#[test]
fn common_mode_kcl_offset_is_removed_before_deadtime_comp() {
    let frame = SinCos { sin: 0.0, cos: 1.0 };
    let sense = SenseParams::nominal();
    let code = [2_053, 1_861, 2_245];
    let raw_i = currents(&sense, code);
    let common = (raw_i.a_amps + raw_i.b_amps + raw_i.c_amps) * (1.0 / 3.0);
    assert!(
        (common + 0.0115).abs() < 0.001,
        "injected common offset={common}"
    );
    let balanced = remove_zero_sequence(raw_i);
    assert!(
        balanced.a_amps.abs() < 1.0e-6,
        "balanced ia={}",
        balanced.a_amps
    );
    assert!((balanced.b_amps + balanced.c_amps).abs() < 1.0e-6);
    assert!(((raw_i.b_amps - raw_i.a_amps) - (balanced.b_amps - balanced.a_amps)).abs() < 1.0e-6);
    let i_dq = park_with(frame, clarke(raw_i));
    assert!(i_dq.d_amps.abs() < 1.0e-6, "id={}", i_dq.d_amps);
    assert!((i_dq.q_amps - 0.5).abs() < 0.005, "iq={}", i_dq.q_amps);

    let input = FastInput {
        code,
        theta_e_rad: 0.0,
        omega_e_rad_s: 0.0,
        target: DqTarget {
            d_amps: 0.0,
            q_amps: i_dq.q_amps,
        },
        vbus_v: 24.0,
        inv_vbus: 1.0 / 24.0,
        dt_s: DT,
    };
    let Some(mut plain) = FastLoop::new(sense, MOTOR, BW) else {
        panic!("plain loop rejected");
    };
    let Some(mut uncalibrated) = FastLoop::new(sense, MOTOR, BW) else {
        panic!("uncalibrated loop rejected");
    };
    let mut production = calibrated_loop(1);
    let Some(base_out) = plain.step_with_frame(input, frame) else {
        panic!("plain step rejected");
    };
    let Some(prod_out) = production.step_with_frame_deadtime(input, frame, PROD_CFG, true) else {
        panic!("production step rejected");
    };
    let Some(uncal_out) = uncalibrated.step_with_frame_deadtime(input, frame, PROD_CFG, false)
    else {
        panic!("uncalibrated step rejected");
    };
    assert_eq!(prod_out.v_dq.d_v, 0.0);
    let v_d_cmd = prod_out.v_dq.d_v;
    let v_d_prod = duty_d_volts(prod_out.duty, 24.0) - v_d_cmd;
    assert_eq!(
        v_d_prod, 0.0,
        "zero-sequence removal must leave strictly zero d-axis duty residual"
    );

    let mut raw_state = DeadtimeCompState::default();
    let raw_duty = apply_deadtime_comp(base_out.duty, raw_i, PROD_CFG, &mut raw_state, true);
    let v_d_raw = duty_d_volts(raw_duty, 24.0) - v_d_cmd;
    assert!(
        (-0.012..-0.008).contains(&v_d_raw),
        "raw common-mode d-axis leak={v_d_raw}"
    );
    let mut manual_state = DeadtimeCompState::default();
    let manual_duty =
        apply_deadtime_comp(base_out.duty, balanced, PROD_CFG, &mut manual_state, true);
    for (got, want) in prod_out.duty.iter().zip(manual_duty.iter()) {
        assert_eq!(got.get().raw(), want.get().raw());
    }
    for (got, want) in base_out.duty.iter().zip(uncal_out.duty.iter()) {
        assert_eq!(got.get().raw(), want.get().raw());
    }
    assert_eq!(base_out.v_dq, uncal_out.v_dq);
    assert_eq!(base_out.i_dq, uncal_out.i_dq);
}

#[test]
fn calibrated_deadtime_forward_and_reverse_waveforms_are_opposite() {
    let frame = SinCos { sin: 0.0, cos: 1.0 };
    let pos_input = FastInput {
        code: [2_300, 1_800, 1_900],
        theta_e_rad: 0.0,
        omega_e_rad_s: 0.0,
        target: DqTarget {
            d_amps: 0.0,
            q_amps: 0.0,
        },
        vbus_v: 24.0,
        inv_vbus: 1.0 / 24.0,
        dt_s: DT,
    };
    let neg_input = FastInput {
        code: [1_800, 2_300, 2_200],
        ..pos_input
    };
    let Some(mut plain_pos) = FastLoop::new(SenseParams::nominal(), MOTOR, BW) else {
        panic!("plain pos rejected");
    };
    let Some(mut plain_neg) = FastLoop::new(SenseParams::nominal(), MOTOR, BW) else {
        panic!("plain neg rejected");
    };
    let mut cal_pos = calibrated_loop(1);
    let mut cal_neg = calibrated_loop(1);
    let Some(base_pos) = plain_pos.step_with_frame(pos_input, frame) else {
        panic!("base pos rejected");
    };
    let Some(base_neg) = plain_neg.step_with_frame(neg_input, frame) else {
        panic!("base neg rejected");
    };
    let Some(comp_pos) = cal_pos.step_with_frame_deadtime(pos_input, frame, CFG, true) else {
        panic!("comp pos rejected");
    };
    let Some(comp_neg) = cal_neg.step_with_frame_deadtime(neg_input, frame, CFG, true) else {
        panic!("comp neg rejected");
    };
    let delta_pos = duty_delta(&comp_pos, &base_pos);
    let delta_neg = duty_delta(&comp_neg, &base_neg);
    let [dp_a, dp_b, dp_c] = delta_pos;
    let [dn_a, dn_b, dn_c] = delta_neg;
    assert!(
        dp_a < -0.005 && dp_b > 0.005 && dp_c > 0.005,
        "{delta_pos:?}"
    );
    assert!(
        dn_a > 0.005 && dn_b < -0.005 && dn_c < -0.005,
        "{delta_neg:?}"
    );
    for (pos, neg) in delta_pos.iter().zip(delta_neg.iter()) {
        assert!((*pos + *neg).abs() < 0.002, "pos={pos} neg={neg}");
    }
}
