//! HIL 实验构型辅助：CAN 状态探针、开环统计记录与开环报告。
//!
//! 默认构型编译为空模块；只有 `hil-*` 构型含实现。

#[cfg(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww",
    feature = "hil-enc-align"
))]
pub(crate) fn can_state_hil_probe(state: &crate::CanState) {
    let _ = (
        state.can.is_none(),
        state.session_gen,
        state.rx_active,
        state.last_rx_us,
    );
}

#[cfg(feature = "hil-open-loop")]
mod ol {
    use crate::{diagnostics, trace};
    use core::sync::atomic::{AtomicU32, Ordering};
    use embassy_stm32::pac::TIM1 as TIM1_REGS;

    pub(crate) const OL_V_TARGET_V: f32 = 6.2;
    pub(crate) const OL_RAMP_TICKS: u32 = 4_000;
    pub(crate) const OL_FREEZE_TICK: u32 = 30_000;
    pub(crate) const OL_STOP_TICK: u32 = 60_000;
    pub(crate) const OL_DTHETA_RAD: f32 = core::f32::consts::TAU * 78.125 / 20_000.0;

    struct OpenLoopDiag {
        tls_status: AtomicU32,
        gain_ppm: [AtomicU32; 3],
        min: [AtomicU32; 3],
        max: [AtomicU32; 3],
        spike_n: AtomicU32,
        spike_cnt: AtomicU32,
        spike_max_kcl: AtomicU32,
        status_hist: [AtomicU32; 7],
    }

    static OL_DIAG: OpenLoopDiag = OpenLoopDiag {
        tls_status: AtomicU32::new(0),
        gain_ppm: [const { AtomicU32::new(0) }; 3],
        min: [const { AtomicU32::new(4_095) }; 3],
        max: [const { AtomicU32::new(0) }; 3],
        spike_n: AtomicU32::new(0),
        spike_cnt: AtomicU32::new(0),
        spike_max_kcl: AtomicU32::new(0),
        status_hist: [const { AtomicU32::new(0) }; 7],
    };

    #[inline(always)]
    pub(crate) fn store_gain_ppm(gain: [f32; 3]) {
        for (slot, g) in OL_DIAG.gain_ppm.iter().zip(gain) {
            slot.store((g * 1_000_000.0) as u32, Ordering::Relaxed);
        }
    }

    #[inline(always)]
    pub(crate) fn track_open_loop_extremes(code: [u16; 3]) {
        for (i, c) in code.iter().enumerate() {
            let v = u32::from(*c);
            if v < OL_DIAG.min[i].load(Ordering::Relaxed) {
                OL_DIAG.min[i].store(v, Ordering::Relaxed);
            }
            if v > OL_DIAG.max[i].load(Ordering::Relaxed) {
                OL_DIAG.max[i].store(v, Ordering::Relaxed);
            }
        }
    }

    #[inline(always)]
    pub(crate) fn record_spike(kcl_lsb: u32, tim1_cnt: u16) {
        if OL_DIAG.spike_n.fetch_add(1, Ordering::Relaxed) == 0 {
            let dir = u32::from(TIM1_REGS.cr1().read().dir() as u8);
            OL_DIAG
                .spike_cnt
                .store((dir << 16) | u32::from(tim1_cnt), Ordering::Relaxed);
        }
        if kcl_lsb > OL_DIAG.spike_max_kcl.load(Ordering::Relaxed) {
            OL_DIAG.spike_max_kcl.store(kcl_lsb, Ordering::Relaxed);
        }
    }

    #[inline(always)]
    pub(crate) fn record_tls_status(status: u8) {
        let idx = status as usize;
        OL_DIAG.tls_status.store(idx as u32, Ordering::Relaxed);
        if let Some(slot) = OL_DIAG.status_hist.get(idx) {
            slot.fetch_add(1, Ordering::Relaxed);
        }
    }

    pub(crate) fn report_open_loop(sec: u32) {
        trace::BLACKBOX.seal_if_pending();
        let h = OL_DIAG
            .status_hist
            .each_ref()
            .map(|a| a.load(Ordering::Relaxed));
        let g = OL_DIAG
            .gain_ppm
            .each_ref()
            .map(|a| a.load(Ordering::Relaxed));
        defmt::info!(
            "open_loop sec={=u32} promo={=u32} g_ppm={=u32},{=u32},{=u32} spk_n={=u32} hist=PE:{=u32},FLT:{=u32},RL:{=u32},HO:{=u32},CP:{=u32},RDY:{=u32}",
            sec, diagnostics::promotions(), g[0], g[1], g[2],
            OL_DIAG.spike_n.load(Ordering::Relaxed), h[1], h[2], h[3], h[4], h[5], h[6]
        );
    }
}

#[cfg(feature = "hil-open-loop")]
pub(crate) use ol::*;

#[cfg(feature = "hil-enc-align")]
mod align {
    use core::sync::atomic::{AtomicU32, Ordering};

    use algorithms::motor::config_policy as policy;
    use algorithms::motor::service_encoder::{
        check_return, classify_align_sample, AlignEstimate, AlignFault, AlignSample, HoldTracker,
        SweepEstimator, ALIGN_SEGMENT_COUNT,
    };
    use algorithms::motor::service_gate::CalibStore;
    use bsp::motor::service_timebase;
    use contracts::joint::config_budget::ISR_PERIOD_US;
    use contracts::motor::config_hw;
    use contracts::motor::protocol_types::{DqTarget, Duty};
    use defmt::info;
    use foc_fast_core::motor::chain_fast::{FastInput, FastLoop};
    use foc_fast_core::motor::chain_foc::{sin_cos, SinCos};
    use rtic_monotonics::fugit::ExtU32;
    use rtic_monotonics::systick::prelude::*;

    use crate::calibration;
    use crate::ipc;
    use crate::{Mono, ENC_FLAG_LATCHED, ENC_FLAG_MAG_WARN, ENC_FLAG_OK, ENC_FLAG_REJECTED};

    const I_ALIGN_AMPS: f32 = 0.25;
    const MAX_ALIGN_AMPS: f32 = 0.30;
    const RAMP_US: u32 = 100_000;
    const PREHOLD_US: u32 = 300_000;
    const SWEEP_US: u32 = 2_000_000;
    const RETURN_SETTLE_US: u32 = 300_000;
    const TIMEOUT_US: u32 = 6_000_000;
    const TICK_US: u32 = 2_000;
    const CLEAR_ALIGN_FAULT: u32 = ENC_FLAG_MAG_WARN | ENC_FLAG_REJECTED | ENC_FLAG_LATCHED;

    static ACTIVE: AtomicU32 = AtomicU32::new(0);
    static THETA_BITS: AtomicU32 = AtomicU32::new(0);
    static D_AMPS_BITS: AtomicU32 = AtomicU32::new(0);
    static ABORTED: AtomicU32 = AtomicU32::new(0);

    pub(crate) fn init() {
        THETA_BITS.store(0.0_f32.to_bits(), Ordering::Relaxed);
        D_AMPS_BITS.store(0.0_f32.to_bits(), Ordering::Relaxed);
        ABORTED.store(0, Ordering::Release);
        ACTIVE.store(1, Ordering::Release);
    }

    fn set_drive(theta_rad: f32, d_amps: f32) {
        THETA_BITS.store(theta_rad.to_bits(), Ordering::Relaxed);
        D_AMPS_BITS.store(d_amps.to_bits(), Ordering::Relaxed);
        ACTIVE.store(1, Ordering::Release);
    }

    fn request_stop() {
        ACTIVE.store(0, Ordering::Release);
    }

    fn abort_drive() {
        ABORTED.store(1, Ordering::Release);
        ACTIVE.store(0, Ordering::Release);
    }

    pub(crate) fn step_align(fast: &mut FastLoop, code: [u16; 3], vbus_raw: u16) -> Option<Duty> {
        if ACTIVE.load(Ordering::Acquire) == 0 {
            return None;
        }
        let theta = f32::from_bits(THETA_BITS.load(Ordering::Relaxed));
        let d_amps = f32::from_bits(D_AMPS_BITS.load(Ordering::Relaxed));
        let vbus_v = f32::from(vbus_raw) * config_hw::VBUS_MV_PER_LSB * 0.001;
        if !theta.is_finite()
            || !d_amps.is_finite()
            || !(0.0..=MAX_ALIGN_AMPS).contains(&d_amps)
            || vbus_raw < policy::VBUS_UVLO_RAW
        {
            abort_drive();
            return None;
        }
        let (sin, cos) = sin_cos(theta);
        let input = FastInput {
            code,
            theta_e_rad: theta,
            omega_e_rad_s: 0.0,
            target: DqTarget {
                d_amps,
                q_amps: 0.0,
            },
            vbus_v,
            inv_vbus: 1.0 / vbus_v,
            dt_s: (ISR_PERIOD_US as f32) * 1e-6,
        };
        let Some(out) = fast.step_with_frame(input, SinCos { sin, cos }) else {
            abort_drive();
            return None;
        };
        Some(Duty::Pwm {
            a: out.duty[0],
            b: out.duty[1],
            c: out.duty[2],
        })
    }

    #[derive(Clone, Copy)]
    enum Stage {
        Hold {
            start_us: u32,
            tracker: HoldTracker,
        },
        Sweep {
            start_us: u32,
            estimator: SweepEstimator,
        },
        Return {
            start_us: u32,
            tracker: HoldTracker,
        },
    }

    fn sample_angle(now_us: u32, start_us: u32) -> AlignSample {
        let frame = ipc::read_enc_frame().map(|f| (f.t_us, f.theta_e_rad, f.health_flags));
        classify_align_sample(frame, now_us, start_us, ENC_FLAG_OK, CLEAR_ALIGN_FAULT)
    }

    fn run_aborted() -> bool {
        ABORTED.load(Ordering::Acquire) != 0
            || ipc::interlock_latched()
            || ipc::supervisor_faulted()
            || !calibration::bridge_armed()
    }

    fn tick_hold(
        now_us: u32,
        start_us: u32,
        tracker: &mut HoldTracker,
        angle: Option<f32>,
    ) -> Option<f32> {
        let elapsed = now_us.wrapping_sub(start_us);
        let ramp = elapsed.min(RAMP_US) as f32 / RAMP_US as f32;
        set_drive(0.0, I_ALIGN_AMPS * ramp);
        if elapsed < RAMP_US + PREHOLD_US {
            return None;
        }
        match angle {
            Some(theta) => tracker.push(now_us, theta),
            None => {
                tracker.reset();
                None
            }
        }
    }

    fn tick_sweep(
        now_us: u32,
        start_us: u32,
        estimator: &mut SweepEstimator,
        angle: Option<f32>,
    ) -> Result<Option<AlignEstimate>, AlignFault> {
        let elapsed = now_us.wrapping_sub(start_us);
        let progress = (elapsed as f32 / SWEEP_US as f32).min(1.0);
        let Some(theta) = angle else {
            set_drive(0.0, I_ALIGN_AMPS);
            return Err(AlignFault::Signal);
        };
        let segment = ((progress * ALIGN_SEGMENT_COUNT as f32) as u8)
            .min(ALIGN_SEGMENT_COUNT.saturating_sub(1));
        if let Err(fault) = estimator.push(theta, segment) {
            set_drive(0.0, I_ALIGN_AMPS);
            return Err(fault);
        }
        if elapsed >= SWEEP_US {
            set_drive(0.0, I_ALIGN_AMPS);
            return estimator.finish().map(Some);
        }
        set_drive(core::f32::consts::TAU * progress, I_ALIGN_AMPS);
        Ok(None)
    }

    fn tick_return(
        now_us: u32,
        start_us: u32,
        tracker: &mut HoldTracker,
        angle: Option<f32>,
        estimate: AlignEstimate,
    ) -> Result<bool, AlignFault> {
        let Some(theta) = angle else {
            return Err(AlignFault::Signal);
        };
        set_drive(0.0, I_ALIGN_AMPS);
        if now_us.wrapping_sub(start_us) < RETURN_SETTLE_US {
            return Ok(false);
        }
        let Some(final_angle) = tracker.push(now_us, theta) else {
            return Ok(false);
        };
        check_return(final_angle, estimate.zero_rad).map(|()| true)
    }

    pub(crate) async fn run(store: &mut CalibStore) {
        let start_us = service_timebase::now_us();
        let mut stage = Stage::Hold {
            start_us,
            tracker: HoldTracker::new(),
        };
        let mut estimate: Option<AlignEstimate> = None;
        let mut fault = run_aborted().then_some(AlignFault::Signal);
        while fault.is_none() {
            let now_us = service_timebase::now_us();
            if run_aborted() {
                fault = Some(AlignFault::Signal);
                break;
            }
            if now_us.wrapping_sub(start_us) > TIMEOUT_US {
                fault = Some(AlignFault::Unstable);
                break;
            }
            let angle = match sample_angle(now_us, start_us) {
                AlignSample::Angle(theta) => Some(theta),
                AlignSample::Pending => None,
                AlignSample::Fault => {
                    fault = Some(AlignFault::Signal);
                    break;
                }
            };
            match stage {
                Stage::Hold {
                    start_us,
                    mut tracker,
                } => {
                    if let Some(zero) = tick_hold(now_us, start_us, &mut tracker, angle) {
                        stage = Stage::Sweep {
                            start_us: now_us,
                            estimator: SweepEstimator::new(zero),
                        };
                    } else {
                        stage = Stage::Hold { start_us, tracker };
                    }
                }
                Stage::Sweep {
                    start_us,
                    mut estimator,
                } => match tick_sweep(now_us, start_us, &mut estimator, angle) {
                    Ok(Some(result)) => {
                        estimate = Some(result);
                        stage = Stage::Return {
                            start_us: now_us,
                            tracker: HoldTracker::new(),
                        };
                    }
                    Ok(None) => {
                        stage = Stage::Sweep {
                            start_us,
                            estimator,
                        };
                    }
                    Err(error) => {
                        fault = Some(error);
                        break;
                    }
                },
                Stage::Return {
                    start_us,
                    mut tracker,
                } => {
                    let Some(result) = estimate else {
                        fault = Some(AlignFault::Signal);
                        break;
                    };
                    match tick_return(now_us, start_us, &mut tracker, angle, result) {
                        Ok(true) => break,
                        Ok(false) => stage = Stage::Return { start_us, tracker },
                        Err(error) => {
                            fault = Some(error);
                            break;
                        }
                    }
                }
            }
            Mono::delay(TICK_US.micros()).await;
        }
        request_stop();
        Mono::delay(TICK_US.micros()).await;
        match (estimate, fault) {
            (Some(result), None) => {
                let outcome = calibration::persist_enc_align(store, result.zero_rad, result.dir);
                crate::diagnostics::log_persist(&outcome);
                info!(
                    "enc_align ok=1 zero={} dir={=i8} pole_pairs={} wrote={} fault={=u8} slot={=u8} seq={=u32}",
                    result.zero_rad,
                    result.dir,
                    result.pole_pairs_est,
                    outcome.wrote,
                    outcome.fault,
                    outcome.slot,
                    outcome.seq
                );
            }
            _ => {
                info!(
                    "enc_align ok=0 fault={=u8}",
                    fault.map_or(0, |error| error.as_u8())
                );
            }
        }
    }
}

#[cfg(feature = "hil-enc-align")]
pub(crate) use align::{init as align_init, run as run_align, step_align};
