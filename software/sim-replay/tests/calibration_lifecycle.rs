//! 标定生命周期五态主机回归：`active_gen` / `cal_snapshot` / `CalibrationBank` / `FastLoop` 一致性。
//!
//! 覆盖：① 上电加载有效 Flash 标定；② 上电无标定；③ 首次在线 TLS 晋升；
//! ④ trip/fault/ latch/rearm 与标定失效；⑤ 重启（有/无 Flash 标定）。

use algorithms::motor::config_policy::CURRENT_BW_RAD_S;
use algorithms::WK4310H;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::{ActiveCalibration, TripReason};
use foc_fast_core::motor::chain_fast::FastLoop;
use foc_fast_core::motor::chain_sense::SenseParams;
use motor_safety::{CalibrationBank, RawSafetyInput, SafetyInterlock, SafetySupervisor};

struct Running {
    bank: CalibrationBank,
    interlock: SafetyInterlock,
    fast: FastLoop,
    active_gen: u32,
    cal_snapshot: ActiveCalibration,
    promo_gen: u32,
    safety: SafetySupervisor,
}

fn fresh_loop() -> FastLoop {
    let Some(loop_) = FastLoop::new(SenseParams::nominal(), WK4310H, CURRENT_BW_RAD_S) else {
        panic!("WK4310H rejected");
    };
    loop_
}

fn boot(flash: Option<ActiveCalibration>) -> Running {
    let bank = CalibrationBank::new();
    let interlock = SafetyInterlock::new();
    let mut fast = fresh_loop();
    let (mut active_gen, mut cal_snapshot, mut promo_gen) =
        (0_u32, ActiveCalibration::default(), 0_u32);
    if let Some(cal) = flash {
        let Some(permit) = interlock.authorize_promotion(&cal) else {
            panic!("boot calibration not authorized");
        };
        assert!(bank.publish(cal, permit), "boot calibration publish failed");
        fast.set_calibration(&cal);
        active_gen = fast.calibration_generation();
        cal_snapshot = if active_gen == 0 {
            ActiveCalibration::default()
        } else {
            cal
        };
        promo_gen = active_gen;
    }
    Running {
        bank,
        interlock,
        fast,
        active_gen,
        cal_snapshot,
        promo_gen,
        safety: SafetySupervisor::with_boot_offset([hw::ADC_MIDSCALE_CODE; 3]),
    }
}

fn bank_snapshot(running: &Running) -> Option<ActiveCalibration> {
    running.bank.snapshot()
}

fn publish_tls(running: &mut Running, gains: [f32; 3]) -> bool {
    let next_gen = running.promo_gen.wrapping_add(1);
    let active = ActiveCalibration::new(next_gen, gains, [hw::ADC_MIDSCALE_CODE; 3]);
    let Some(permit) = running.interlock.authorize_promotion(&active) else {
        return false;
    };
    if !running.bank.publish(active, permit) {
        return false;
    }
    running.promo_gen = next_gen;
    true
}

fn sync_like_isr(running: &mut Running) -> bool {
    if running
        .bank
        .snapshot_if_newer_into(running.active_gen, &mut running.cal_snapshot)
    {
        running.active_gen = running.cal_snapshot.generation;
        running.fast.set_calibration(&running.cal_snapshot);
        true
    } else {
        false
    }
}

fn deadtime_gate_open(running: &Running) -> bool {
    running.active_gen != 0
        && running.fast.calibration_generation() == running.active_gen
        && running.cal_snapshot.generation == running.active_gen
        && running.cal_snapshot.is_valid()
}

fn assert_consistent(running: &Running, expected_gen: u32) {
    assert_eq!(running.active_gen, expected_gen);
    assert_eq!(running.fast.calibration_generation(), expected_gen);
    assert_eq!(running.cal_snapshot.generation, expected_gen);
    assert_eq!(running.promo_gen, expected_gen);
    if expected_gen == 0 {
        assert!(bank_snapshot(running).is_none());
        assert_eq!(running.cal_snapshot, ActiveCalibration::default());
        assert!(!deadtime_gate_open(running));
    } else {
        let Some(snapshot) = bank_snapshot(running) else {
            panic!("bank snapshot missing for generation {expected_gen}");
        };
        assert_eq!(snapshot, running.cal_snapshot);
        assert!(snapshot.is_valid());
        assert!(deadtime_gate_open(running));
    }
}

#[test]
fn boot_loaded_valid_flash_calibration_opens_gate_and_syncs_snapshot() {
    let cal = ActiveCalibration::new(1, [1.01, 0.99, 1.0], [hw::ADC_MIDSCALE_CODE; 3]);
    let mut running = boot(Some(cal));
    assert_consistent(&running, 1);
    assert_eq!(bank_snapshot(&running), Some(cal));
    assert!(!sync_like_isr(&mut running));
    assert_consistent(&running, 1);
}

#[test]
fn boot_without_flash_calibration_keeps_gate_closed() {
    let running = boot(None);
    assert_consistent(&running, 0);
    assert!(bank_snapshot(&running).is_none());
}

#[test]
fn first_online_tls_promotion_advances_generation_once() {
    let mut running = boot(None);
    assert_consistent(&running, 0);
    assert!(publish_tls(&mut running, [1.02, 0.98, 1.0]));
    assert_eq!(running.active_gen, 0, "isr has not synced yet");
    assert_eq!(bank_snapshot(&running).map(|cal| cal.generation), Some(1));
    assert!(sync_like_isr(&mut running));
    assert_consistent(&running, 1);
    assert!(
        !sync_like_isr(&mut running),
        "same generation must not reapply"
    );
}

#[test]
fn trip_latch_blocks_new_promotion_and_rearm_resumes_same_calibration() {
    let cal = ActiveCalibration::new(1, [1.01, 0.99, 1.0], [hw::ADC_MIDSCALE_CODE; 3]);
    let mut running = boot(Some(cal));
    assert_consistent(&running, 1);
    let verdict = running.safety.evaluate_raw(RawSafetyInput {
        code: [hw::ADC_MIDSCALE_CODE as u16; 3],
        window_ok: true,
        adc_ok: false,
        tick: 1,
    });
    assert!(verdict.is_tripped());
    assert_eq!(running.safety.reason(), Some(TripReason::AdcTimeout));
    let _ = running.safety.latch();
    running.interlock.latch();
    assert!(running.interlock.is_latched());
    assert!(!publish_tls(&mut running, [1.02, 0.98, 1.0]));
    assert_consistent(&running, 1);
    assert!(running.safety.rearm_checked(true, true));
    running.interlock.rearm();
    assert!(!running.interlock.is_latched());
    assert_consistent(&running, 1);
    assert!(publish_tls(&mut running, [1.02, 0.98, 1.0]));
    assert!(sync_like_isr(&mut running));
    assert_consistent(&running, 2);
}

#[test]
fn invalid_calibration_and_cal_invalid_fault_keep_gate_closed() {
    let mut running = boot(None);
    let mut tampered = ActiveCalibration::new(2, [1.0; 3], [hw::ADC_MIDSCALE_CODE; 3]);
    tampered.crc ^= 1;
    running.fast.set_calibration(&tampered);
    assert_eq!(running.fast.calibration_generation(), 0);
    assert_consistent(&running, 0);
    let mut fatal_running = boot(None);
    let _ = fatal_running.safety.trip(TripReason::CalInvalid);
    let _ = fatal_running.safety.latch();
    assert_eq!(fatal_running.safety.reason(), Some(TripReason::CalInvalid));
    assert!(!fatal_running.safety.rearm_checked(true, true));
    assert_consistent(&fatal_running, 0);
}

#[test]
fn reboot_restores_flash_calibration_or_stays_uncalibrated() {
    let cal = ActiveCalibration::new(1, [1.01, 0.99, 1.0], [hw::ADC_MIDSCALE_CODE; 3]);
    let reloaded = boot(Some(cal));
    assert_consistent(&reloaded, 1);
    let clean = boot(None);
    assert_consistent(&clean, 0);
}
