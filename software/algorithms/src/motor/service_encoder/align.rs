//! 电零点/极性一次性对齐的纯状态估算：稳态窗、单电周期极对数/方向、回零一致性。

use core::f32::consts::{PI, TAU};

use contracts::motor::config_hw as hw;
use foc_fast_core::motor::service_math::wrap_tau;

use crate::motor::config_motor::POLE_PAIRS;

pub const ALIGN_STILL_COUNTS: f32 = 4.0;
/// 4 个 MT6701 计数换算的机械角阈值。
pub const ALIGN_STILL_RAD: f32 = ALIGN_STILL_COUNTS * TAU / hw::ENC_COUNTS_PER_REV as f32;
pub const ALIGN_HOLD_US: u32 = 100_000;
pub const ALIGN_POLE_PAIRS_TOLERANCE: f32 = 0.25;
pub const ALIGN_SEGMENT_COUNT: u8 = 4;
pub const ALIGN_FIRST_FRAME_GRACE_US: u32 = 100_000;
pub const ALIGN_SAMPLE_MAX_AGE_US: u32 = 5_000;
pub const ALIGN_SWEEP_MAX_DELTA_RAD: f32 = 1.5 * (TAU / POLE_PAIRS as f32);

const _: () = assert!(ALIGN_STILL_COUNTS > 0.0);
const _: () = assert!(ALIGN_HOLD_US > 0);
const _: () = assert!(ALIGN_SEGMENT_COUNT >= 2);
const _: () = assert!(POLE_PAIRS <= u8::MAX as u32);
const _: () = assert!(ALIGN_FIRST_FRAME_GRACE_US > 0);
const _: () = assert!(ALIGN_SAMPLE_MAX_AGE_US > 0);
const _: () = assert!(ALIGN_SWEEP_MAX_DELTA_RAD > ALIGN_STILL_RAD);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AlignFault {
    Unstable,
    Signal,
    Direction,
    PolePairs,
    ReturnMismatch,
}

/// 对齐采样状态：启动宽限内尚无首帧为 `Pending`，故障/超龄为 `Fault`。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AlignSample {
    Angle(f32),
    Pending,
    Fault,
}

/// 区分启动宽限与已收到帧后的故障/超龄；`flags == 0` 是快照未发布哨兵。
pub fn classify_align_sample(
    frame: Option<(u32, f32, u32)>,
    now_us: u32,
    start_us: u32,
    ok_flag: u32,
    fault_flags: u32,
) -> AlignSample {
    let elapsed = now_us.wrapping_sub(start_us);
    let pending = elapsed < ALIGN_FIRST_FRAME_GRACE_US;
    let Some((t_us, theta_rad, flags)) = frame else {
        return if pending {
            AlignSample::Pending
        } else {
            AlignSample::Fault
        };
    };
    if flags == 0 {
        return if pending {
            AlignSample::Pending
        } else {
            AlignSample::Fault
        };
    }
    if flags & ok_flag == 0 || flags & fault_flags != 0 || !theta_rad.is_finite() {
        return AlignSample::Fault;
    }
    if now_us.wrapping_sub(t_us) > ALIGN_SAMPLE_MAX_AGE_US {
        return AlignSample::Fault;
    }
    AlignSample::Angle(theta_rad)
}

impl AlignFault {
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::Unstable => 1,
            Self::Signal => 2,
            Self::Direction => 3,
            Self::PolePairs => 4,
            Self::ReturnMismatch => 5,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AlignEstimate {
    pub zero_rad: f32,
    pub dir: i8,
    pub pole_pairs_est: f32,
}

/// 连续 `ALIGN_HOLD_US` 内相对首个样本的圆距不超过 `ALIGN_STILL_RAD` 才输出零点。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoldTracker {
    start_us: u32,
    anchor_rad: f32,
    active: bool,
}

impl Default for HoldTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl HoldTracker {
    pub const fn new() -> Self {
        Self {
            start_us: 0,
            anchor_rad: 0.0,
            active: false,
        }
    }
    pub fn reset(&mut self) {
        self.active = false;
    }
    pub fn push(&mut self, now_us: u32, theta_rad: f32) -> Option<f32> {
        if !theta_rad.is_finite() {
            self.reset();
            return None;
        }
        let theta = wrap_tau(theta_rad);
        if !self.active {
            self.active = true;
            self.start_us = now_us;
            self.anchor_rad = theta;
            return None;
        }
        if circular_abs(theta - self.anchor_rad) > ALIGN_STILL_RAD {
            self.start_us = now_us;
            self.anchor_rad = theta;
            return None;
        }
        (now_us.wrapping_sub(self.start_us) >= ALIGN_HOLD_US).then_some(theta)
    }
}

/// 单电周期扫描估算器：每个分段累计有符号机械角增量，四段必须同向。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweepEstimator {
    zero_rad: f32,
    prev_rad: Option<f32>,
    segments: [f32; ALIGN_SEGMENT_COUNT as usize],
    total: f32,
    sampled: bool,
    invalid: bool,
}

impl SweepEstimator {
    pub const fn new(zero_rad: f32) -> Self {
        Self {
            zero_rad,
            prev_rad: None,
            segments: [0.0; ALIGN_SEGMENT_COUNT as usize],
            total: 0.0,
            sampled: false,
            invalid: false,
        }
    }
    pub fn push(&mut self, theta_rad: f32, segment: u8) -> Result<(), AlignFault> {
        if !theta_rad.is_finite() || !self.zero_rad.is_finite() {
            self.invalid = true;
            return Err(AlignFault::Signal);
        }
        let theta = wrap_tau(theta_rad);
        self.sampled = true;
        let seg = usize::from(segment.min(ALIGN_SEGMENT_COUNT.saturating_sub(1)));
        let delta = self
            .prev_rad
            .map_or(0.0, |previous| signed_delta(theta - previous));
        self.prev_rad = Some(theta);
        if let Some(slot) = self.segments.get_mut(seg) {
            *slot += delta;
        }
        self.total += delta;
        if self.total.abs() > ALIGN_SWEEP_MAX_DELTA_RAD {
            self.invalid = true;
            return Err(AlignFault::PolePairs);
        }
        Ok(())
    }
    pub fn finish(self) -> Result<AlignEstimate, AlignFault> {
        if self.invalid || !self.sampled || self.prev_rad.is_none() {
            return Err(AlignFault::Signal);
        }
        let all_positive = self.segments.iter().all(|delta| *delta > 0.0);
        let all_negative = self.segments.iter().all(|delta| *delta < 0.0);
        if !(all_positive || all_negative) {
            return Err(AlignFault::Direction);
        }
        let total = self.total;
        if !total.is_finite() || total == 0.0 {
            return Err(AlignFault::Signal);
        }
        let pole_pairs_est = TAU / total.abs();
        if !pole_pairs_est.is_finite()
            || (pole_pairs_est - POLE_PAIRS as f32).abs() > ALIGN_POLE_PAIRS_TOLERANCE
        {
            return Err(AlignFault::PolePairs);
        }
        let zero_rad = wrap_tau(self.zero_rad);
        if zero_rad.is_finite() {
            Ok(AlignEstimate {
                zero_rad,
                dir: if total > 0.0 { 1 } else { -1 },
                pole_pairs_est,
            })
        } else {
            Err(AlignFault::Signal)
        }
    }
}

pub fn check_return(theta_rad: f32, zero_rad: f32) -> Result<(), AlignFault> {
    if !theta_rad.is_finite() || !zero_rad.is_finite() {
        return Err(AlignFault::Signal);
    }
    if circular_abs(wrap_tau(theta_rad) - wrap_tau(zero_rad)) <= ALIGN_STILL_RAD {
        Ok(())
    } else {
        Err(AlignFault::ReturnMismatch)
    }
}

fn signed_delta(diff: f32) -> f32 {
    let wrapped = wrap_tau(diff);
    if wrapped > PI {
        wrapped - TAU
    } else {
        wrapped
    }
}

fn circular_abs(diff: f32) -> f32 {
    signed_delta(diff).abs()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sweep_samples(pole_pairs: f32, dir: f32, zero_rad: f32) -> Vec<(f32, u8)> {
        let mut samples = Vec::new();
        for index in 0..=400_i32 {
            let fraction = index as f32 / 400.0;
            let command = fraction * TAU;
            let segment = ((fraction * 4.0) as u8).min(3);
            let mech = zero_rad + dir * command / pole_pairs;
            samples.push((mech, segment));
        }
        samples
    }

    #[test]
    fn hold_tracker_requires_still_window_and_rejects_drift() {
        let mut tracker = HoldTracker::new();
        assert_eq!(tracker.push(0, 0.5), None);
        assert_eq!(tracker.push(40_000, 0.5 + ALIGN_STILL_RAD * 0.5), None);
        assert_eq!(
            tracker.push(100_000, 0.5 + ALIGN_STILL_RAD * 0.9),
            Some(wrap_tau(0.5 + ALIGN_STILL_RAD * 0.9))
        );
        tracker.reset();
        assert_eq!(tracker.push(0, 0.5), None);
        assert_eq!(tracker.push(50_000, 0.5 + ALIGN_STILL_RAD * 1.1), None);
        assert_eq!(tracker.push(100_000, 0.5 + ALIGN_STILL_RAD * 1.1), None);
        assert_eq!(
            tracker.push(150_000, 0.5 + ALIGN_STILL_RAD * 1.1),
            Some(wrap_tau(0.5 + ALIGN_STILL_RAD * 1.1))
        );
        assert_eq!(tracker.push(250_000, f32::NAN), None);
    }

    #[test]
    fn sweep_accepts_14_both_directions_and_rejects_other_pole_pairs() {
        for dir in [1.0_f32, -1.0] {
            for zero in [0.0_f32, TAU - 1.0e-4, 0.37] {
                let mut estimator = SweepEstimator::new(zero);
                for (theta, segment) in sweep_samples(14.0, dir, zero) {
                    assert_eq!(estimator.push(theta, segment), Ok(()));
                }
                let Ok(estimate) = estimator.finish() else {
                    panic!("14 pole pairs accepted");
                };
                assert!((estimate.pole_pairs_est - 14.0).abs() <= 0.01);
                assert_eq!(estimate.dir, if dir > 0.0 { 1 } else { -1 });
                assert_eq!(check_return(estimate.zero_rad, zero), Ok(()));
            }
        }
        for pole_pairs in [13.0_f32, 15.0, 28.0, 20.0] {
            let mut estimator = SweepEstimator::new(0.0);
            for (theta, segment) in sweep_samples(pole_pairs, 1.0, 0.0) {
                assert_eq!(estimator.push(theta, segment), Ok(()));
            }
            assert_eq!(
                estimator.finish(),
                Err(AlignFault::PolePairs),
                "pp={pole_pairs}"
            );
        }
    }

    #[test]
    fn sweep_rejects_reversal_signal_loss_and_return_mismatch() {
        let mut reversal = SweepEstimator::new(0.0);
        for (index, (theta, segment)) in sweep_samples(14.0, 1.0, 0.0).into_iter().enumerate() {
            let theta = if index > 200 { 0.1 } else { theta };
            assert_eq!(reversal.push(theta, segment), Ok(()));
        }
        assert_eq!(reversal.finish(), Err(AlignFault::Direction));

        let mut empty = SweepEstimator::new(0.0);
        assert_eq!(empty.push(f32::NAN, 0), Err(AlignFault::Signal));
        assert_eq!(empty.finish(), Err(AlignFault::Signal));

        let mut zero_motion = SweepEstimator::new(0.0);
        for _ in 0..8 {
            assert_eq!(zero_motion.push(0.1, 0), Ok(()));
        }
        assert_eq!(zero_motion.finish(), Err(AlignFault::Direction));

        assert_eq!(check_return(0.0, 0.0), Ok(()));
        assert_eq!(check_return(ALIGN_STILL_RAD, 0.0), Ok(()));
        assert_eq!(
            check_return(2.0 * ALIGN_STILL_RAD, 0.0),
            Err(AlignFault::ReturnMismatch)
        );
        assert_eq!(check_return(TAU - 1.0e-5, 0.0), Ok(()));
        assert_eq!(check_return(f32::NAN, 0.0), Err(AlignFault::Signal));
    }

    #[test]
    fn sweep_aborts_on_excessive_travel_before_accepting_estimate() {
        let mut estimator = SweepEstimator::new(0.0);
        assert_eq!(estimator.push(0.0, 0), Ok(()));
        let jump = ALIGN_SWEEP_MAX_DELTA_RAD + 0.01;
        assert_eq!(estimator.push(jump, 0), Err(AlignFault::PolePairs));
        assert_eq!(estimator.finish(), Err(AlignFault::Signal));

        let mut boundary = SweepEstimator::new(0.0);
        assert_eq!(boundary.push(0.0, 0), Ok(()));
        assert_eq!(boundary.push(ALIGN_SWEEP_MAX_DELTA_RAD, 0), Ok(()));
        assert!((ALIGN_SWEEP_MAX_DELTA_RAD - 1.5 * TAU / 14.0).abs() <= 1.0e-6);
    }

    #[test]
    fn smooth_7_pole_pair_sweep_aborts_on_push_before_finish() {
        let step = (TAU / 7.0) / 400.0;
        assert!(step < ALIGN_SWEEP_MAX_DELTA_RAD);
        let mut estimator = SweepEstimator::new(0.0);
        let mut fault_at = None;
        for (index, (theta, segment)) in sweep_samples(7.0, 1.0, 0.0).into_iter().enumerate() {
            if let Err(fault) = estimator.push(theta, segment) {
                fault_at = Some((index, fault));
                break;
            }
        }
        let Some((index, fault)) = fault_at else {
            panic!("7 pole-pair sweep must abort mid-sweep");
        };
        assert_eq!(fault, AlignFault::PolePairs);
        assert!(index < 400, "abort index={index}");
        assert_eq!(estimator.finish(), Err(AlignFault::Signal));
    }

    #[test]
    fn sample_fault_and_stale_abort_immediately() {
        let start = 1_000_000_u32;
        let ok = 1_u32;
        let faults = 2 | 4 | 8;
        assert_eq!(
            classify_align_sample(None, start + 1, start, ok, faults),
            AlignSample::Pending
        );
        assert_eq!(
            classify_align_sample(Some((start, 0.2, 0)), start + 1, start, ok, faults),
            AlignSample::Pending
        );
        assert_eq!(
            classify_align_sample(None, start + ALIGN_FIRST_FRAME_GRACE_US, start, ok, faults),
            AlignSample::Fault
        );
        for flags in [2, 4, 8, 16] {
            assert_eq!(
                classify_align_sample(Some((start, 0.2, flags)), start + 1, start, ok, faults),
                AlignSample::Fault
            );
        }
        assert_eq!(
            classify_align_sample(Some((start, 0.2, ok | 2)), start + 1, start, ok, faults),
            AlignSample::Fault
        );
        assert_eq!(
            classify_align_sample(
                Some((start, 0.2, ok)),
                start + ALIGN_SAMPLE_MAX_AGE_US + 1,
                start,
                ok,
                faults
            ),
            AlignSample::Fault
        );
        assert_eq!(
            classify_align_sample(
                Some((start, 0.2, ok)),
                start + ALIGN_SAMPLE_MAX_AGE_US,
                start,
                ok,
                faults
            ),
            AlignSample::Angle(0.2)
        );
    }

    #[test]
    fn still_threshold_matches_four_encoder_counts() {
        let expected = 4.0 * TAU / 16_384.0;
        assert!((ALIGN_STILL_RAD - expected).abs() <= 1.0e-9);
        assert_eq!(ALIGN_HOLD_US, 100_000);
        assert_eq!(ALIGN_POLE_PAIRS_TOLERANCE, 0.25);
        assert_eq!(ALIGN_FIRST_FRAME_GRACE_US, 100_000);
        assert_eq!(ALIGN_SAMPLE_MAX_AGE_US, 5_000);
    }
}
