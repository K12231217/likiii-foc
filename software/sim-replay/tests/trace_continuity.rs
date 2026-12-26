//! Sim-to-Real evaluation requires independently contiguous tick segments.

use contracts::motor::protocol_safety::RawTraceFrame;
use sim_replay::sim_to_real::{
    evaluate_idle, evaluate_rotating, parse_capture_csv, EvalMode, EvalReport, ResidualBudget,
    SimToRealVerdict,
};

const ELECTRICAL_HZ: f64 = 28.0;

fn frames_from_ticks(start: u32, count: usize) -> Vec<RawTraceFrame> {
    (0..count)
        .map(|index| RawTraceFrame {
            tick: start.wrapping_add(index as u32),
            code: [2048, 2048, 2048],
            flags: 0,
        })
        .collect()
}

fn evaluate(
    mode: EvalMode,
    hw: &[RawTraceFrame],
    sim: &[RawTraceFrame],
) -> Result<EvalReport, String> {
    let budget = ResidualBudget::default();
    match mode {
        EvalMode::IdleNoise => evaluate_idle(hw, sim, &budget),
        EvalMode::RotatingFoc => evaluate_rotating(hw, sim, ELECTRICAL_HZ, &budget),
    }
}

#[test]
fn contiguous_segments_may_start_differently_and_wrap() {
    let hw = frames_from_ticks(u32::MAX - 2, 8);
    let sim = frames_from_ticks(42, 8);
    for mode in [EvalMode::IdleNoise, EvalMode::RotatingFoc] {
        let report = evaluate(mode, &hw, &sim).expect("wrapped contiguous traces are valid");
        assert_eq!(report.mode, mode);
        assert_eq!(report.hw.frames, 8);
        assert_eq!(report.sim.frames, 8);
        assert_eq!(report.verdict, SimToRealVerdict::ModelSufficient);
    }
}

#[test]
fn gap_repeat_and_reverse_fail_in_both_modes_and_segments() {
    let valid = frames_from_ticks(10, 6);
    for (anomaly, next_tick) in [("gap", 14), ("repeat", 12), ("reverse", 11)] {
        let mut broken = valid.clone();
        broken[3].tick = next_tick;
        broken[5].tick = 0;
        for mode in [EvalMode::IdleNoise, EvalMode::RotatingFoc] {
            let hw_error = evaluate(mode, &broken, &valid)
                .expect_err(&format!("{anomaly} hardware trace must be rejected"));
            assert!(hw_error.contains("hardware (hw)"), "{hw_error}");
            assert!(
                hw_error.contains("frame indices 2 and 3"),
                "{hw_error}"
            );
            assert!(hw_error.contains("tick 12 ->"), "{hw_error}");
            assert!(
                hw_error.contains(&format!("-> {next_tick}")),
                "{hw_error}"
            );
            assert!(hw_error.contains("expected 13"), "{hw_error}");

            let sim_error = evaluate(mode, &valid, &broken)
                .expect_err(&format!("{anomaly} simulator trace must be rejected"));
            assert!(sim_error.contains("simulator (sim)"), "{sim_error}");
            assert!(sim_error.contains("tick 12 ->"), "{sim_error}");
            assert!(
                sim_error.contains(&format!("-> {next_tick}")),
                "{sim_error}"
            );
        }
    }
}

#[test]
fn csv_gap_stays_parseable_but_evaluation_rejects_it() {
    let csv = "tick,code_a,code_b,code_c,flags\n10,2048,2048,2048,0\n11,2048,2048,2048,0\n13,2048,2048,2048,0\n";
    let frames = parse_capture_csv(csv).expect("export compatibility keeps gap rows readable");
    let ticks: Vec<u32> = frames.iter().map(|frame| frame.tick).collect();
    assert_eq!(ticks, vec![10, 11, 13]);
    let sim = frames_from_ticks(10, 3);
    for mode in [EvalMode::IdleNoise, EvalMode::RotatingFoc] {
        let error = evaluate(mode, &frames, &sim)
            .expect_err("a CSV tick gap cannot produce a model verdict");
        assert!(error.contains("hardware (hw)"), "{error}");
        assert!(error.contains("frame indices 1 and 2"), "{error}");
        assert!(error.contains("tick 11 -> 13"), "{error}");
    }
}

#[test]
fn empty_and_unequal_traces_do_not_produce_verdicts() {
    let valid = frames_from_ticks(0, 3);
    assert!(evaluate(EvalMode::IdleNoise, &[], &[]).is_err());
    assert!(evaluate(EvalMode::RotatingFoc, &[], &frames_from_ticks(0, 3)).is_err());
    assert!(evaluate(EvalMode::IdleNoise, &valid, &valid[..2]).is_err());
}
