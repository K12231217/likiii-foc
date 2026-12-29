#!/usr/bin/env python3
"""Condition 3: delay-reduction and bus-utilization itemized comparison.

All calculations reuse the documented WK4310H 20 kHz constraints. Exact discrete
loop margins use the same zero-order-hold plant + backward-Euler PI model as
recompute.py. No hardware timing limit (D_MAX / sample window) is relaxed.
"""

import argparse
import cmath
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import recompute as rc  # noqa: E402

T_S = 50.0e-6
FS = 20_000.0
V_BUS = 24.0
D_MAX = 0.8
V_MAX = (2.0 * D_MAX - 1.0) / math.sqrt(3.0) * V_BUS
# Documented timing (config_hw.rs / bus_adc.rs / bus_pwm.rs / config_budget.rs)
PWM_ARR = 4250
PWM_HALF_US = 25.0
LOW_SIDE_WINDOW_US = 5.0
LOW_SIDE_SETTLE_US = 2.0
ADC_CLK_MHZ = 10.625
ADC_SMP_CYCLES = 24.5
ADC_CONV_CYCLES = 12.5
ADC_SMP_US = ADC_SMP_CYCLES / ADC_CLK_MHZ
ADC_CONV_US = ADC_CONV_CYCLES / ADC_CLK_MHZ
ADC_TOTAL_US = ADC_SMP_US + ADC_CONV_US
APERTURE_CENTER_US = ADC_SMP_US / 2.0
ISR_PERIOD_US = 50.0
ISR_BUDGET_US = 25.0
DEADTIME_US = 0.2
POLES = 14
FLUX_WB = 0.010952380952380953
HIGH_SPEED_RPM = 504.0


def delay_ticks_for_total(total_ts):
    """Model total effective delay = load delay + 0.5 Ts ZOH."""
    return total_ts - 0.5


def scenario_metrics(bw_rad_s, total_ts):
    delay = delay_ticks_for_total(total_ts)
    nom = rc.discrete_margins(bw_rad_s, delay, points=3000)
    cl = rc.model_closed_loop_bandwidth(bw_rad_s, delay, points=4000)
    worst_pm = 1e9
    worst_gm = 1e9
    worst_case = None
    for r_scale in rc.R_GRID:
        for l_scale in rc.L_GRID:
            m = rc.discrete_margins(bw_rad_s, delay, r_scale, l_scale, points=500)
            if m["pm_deg"] is not None and m["pm_deg"] < worst_pm:
                worst_pm = m["pm_deg"]
                worst_case = {"r_scale": r_scale, "l_scale": l_scale}
            if m["gm_db"] is not None and m["gm_db"] < worst_gm:
                worst_gm = m["gm_db"]
    return {
        "total_delay_ts": total_ts,
        "closed_loop_bw3_hz": cl["bw3_hz"],
        "peaking_db": cl["peaking_db"],
        "pm_deg": nom["pm_deg"],
        "gm_db": nom["gm_db"],
        "worst_pm_deg": worst_pm,
        "worst_gm_db": worst_gm,
        "worst_case": worst_case,
    }


def max_design_hz(total_ts, pm_limit=60.0, gm_limit=6.0):
    lo, hi = 100.0, 5000.0
    for _ in range(18):
        mid = 0.5 * (lo + hi)
        bw = mid * 2.0 * math.pi
        delay = delay_ticks_for_total(total_ts)
        m = rc.discrete_margins(bw, delay, points=1500)
        ok = (
            m["pm_deg"] is not None
            and m["pm_deg"] >= pm_limit
            and (m["gm_db"] is None or m["gm_db"] >= gm_limit)
        )
        if ok:
            lo = mid
        else:
            hi = mid
    return lo


def high_speed_step(bw_rad_s, total_ts, target_a, ticks=3000, step_tick=100):
    """Discrete current loop with voltage circle saturation at fixed 504 rpm."""
    # Exact discrete plant for di/dt=(vq - R i - BEMF)/L held over Ts.
    r = rc.R_NOM
    l = rc.L_NOM
    kp = l * bw_rad_s
    ki = r * bw_rad_s
    omega_e = HIGH_SPEED_RPM / 60.0 * 2.0 * math.pi * POLES
    bemf = omega_e * FLUX_WB
    headroom = V_MAX - bemf
    a = math.exp(-r * T_S / l)
    b = (1.0 - a) / r
    delay_ticks = int(round(total_ts - 0.5))
    integral = 0.0
    current = 0.0
    queue = [bemf] * max(0, delay_ticks)
    errors = []
    rises = []
    for k in range(ticks):
        iref = target_a if k >= step_tick else 0.0
        error = iref - current
        errors.append(abs(error))
        # backward-Euler PI with clamp_back_calc anti-windup
        p_v = kp * error
        candidate = integral + ki * T_S * error
        u_pi = p_v + candidate
        v_unclamped = u_pi + bemf
        if v_unclamped > V_MAX:
            v_clamped = V_MAX
        elif v_unclamped < -V_MAX:
            v_clamped = -V_MAX
        else:
            v_clamped = v_unclamped
        prev_i = integral
        back = (v_clamped - bemf) - p_v
        if v_clamped < v_unclamped:
            floor = prev_i if prev_i < 0.0 else 0.0
            integral = back if back > floor else floor
        elif v_clamped > v_unclamped:
            ceil = prev_i if prev_i > 0.0 else 0.0
            integral = back if back < ceil else ceil
        else:
            integral = back
        command = v_clamped
        if delay_ticks <= 0:
            applied = command
        else:
            applied = queue.pop(0)
            queue.append(command)
        # plant exact update with total applied q voltage
        current = a * current + b * (applied - bemf)
    tail = errors[-400:]
    return {
        "target_a": target_a,
        "bemf_v": bemf,
        "headroom_v": headroom,
        "steady_current_limit_a": headroom / r,
        "peak_error_a": max(errors),
        "tail_mean_error_a": sum(tail) / len(tail),
        "rms_error_a": math.sqrt(sum(e * e for e in errors) / len(errors)),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--eval-dir", required=True, help="candidate latency=1 eval directory")
    parser.add_argument("--latency0-eval", default=None, help="candidate latency=0 eval directory")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    out_dir = os.path.abspath(args.out)
    os.makedirs(out_dir, exist_ok=True)
    summary = json.load(open(os.path.join(args.eval_dir, "summary.json"), encoding="utf-8"))
    bw = float(summary["bw_rad_s"])
    design_hz = bw / (2.0 * math.pi)

    scenarios = {
        "current_1.5Ts": 1.5,
        "adc_trigger_later_1us": 1.5 - 1.0 / 50.0,
        "adc_aperture_center_actual": 1.5 - APERTURE_CENTER_US / 50.0,
        "adc_trigger_earlier_1us": 1.5 + 1.0 / 50.0,
        "half_cycle_update_1.0Ts": 1.0,
        "early_load_0.5Ts_ideal": 0.5,
        "prediction_ideal_0.5Ts": 0.5,
        "missed_uev_2.5Ts": 2.5,
    }
    table = {}
    for name, total_ts in scenarios.items():
        metrics = scenario_metrics(bw, total_ts)
        metrics["max_design_hz_at_pm60_gm6"] = max_design_hz(total_ts)
        table[name] = metrics

    measured_latency0 = None
    if args.latency0_eval:
        l0_summary = json.load(
            open(os.path.join(args.latency0_eval, "summary.json"), encoding="utf-8")
        )
        l0_sweep = rc.analyze_sweep(os.path.abspath(args.latency0_eval), l0_summary)
        key = "%0.3f" % l0_summary["sweep_amp_high_a"]
        measured_latency0 = {
            "crossing_hz": l0_sweep["amplitudes"][key]["crossing_hz"],
            "model_latency_ticks": l0_summary.get("pwm_latency_ticks"),
        }

    t_sample_delay_us = ADC_TOTAL_US
    window_check = {
        "low_side_window_us": LOW_SIDE_WINDOW_US,
        "low_side_settle_us": LOW_SIDE_SETTLE_US,
        "adc_sample_us": ADC_SMP_US,
        "adc_conv_us": ADC_CONV_US,
        "adc_total_us": ADC_TOTAL_US,
        "settle_plus_adc_us": LOW_SIDE_SETTLE_US + ADC_TOTAL_US,
        "window_exceeded_us": LOW_SIDE_SETTLE_US + ADC_TOTAL_US - LOW_SIDE_WINDOW_US,
        "open_blocker": LOW_SIDE_SETTLE_US + ADC_TOTAL_US > LOW_SIDE_WINDOW_US,
        "aperture_center_after_trigger_us": APERTURE_CENTER_US,
        "conversion_done_after_trigger_us": ADC_TOTAL_US,
        "isr_budget_us": ISR_BUDGET_US,
        "isr_deadline_before_next_uev_us": ISR_PERIOD_US - ADC_TOTAL_US,
        "jitter_margin_to_next_uev_us": ISR_PERIOD_US - ISR_BUDGET_US,
        "pwm_count_lsb_ns": 1.0e9 / 170.0e6,
    }
    hs0 = high_speed_step(bw, 1.5, 0.0)
    high_speed = {
        "rpm": HIGH_SPEED_RPM,
        "v_max_v": V_MAX,
        "bemf_v": hs0["bemf_v"],
        "headroom_v": hs0["headroom_v"],
        "steady_iq_limit_a": hs0["steady_current_limit_a"],
        "step_0.04a_latency1": high_speed_step(bw, 1.5, 0.04),
        "step_0.04a_latency0": high_speed_step(bw, 0.5, 0.04),
        "step_0.06a_latency1": high_speed_step(bw, 1.5, 0.06),
        "step_0.06a_latency0": high_speed_step(bw, 0.5, 0.06),
        "unclipped_dq_voltage_range_v": V_MAX,
    }
    output = {
        "design_hz": design_hz,
        "bw_rad_s": bw,
        "window_check": window_check,
        "scenarios": table,
        "measured_latency0": measured_latency0,
        "high_speed": high_speed,
        "conclusions": [
            "Current 1.5 Ts = 1.0 Ts shadow-register load + 0.5 Ts ZOH; D_MAX=0.8/low-side 5 us window is unchanged in every scenario.",
            "ADC aperture/trigger shift moves only ~0.02-0.05 Ts; shifting later by 1 us changes PM by well under 1 deg and cannot substitute for load-delay reduction.",
            "Half-cycle pulse application reduces total delay to ~1.0 Ts (0.5 Ts gain); zero-load early update is a 0.5 Ts ideal upper bound requiring computation inside the ADC window.",
            "Half-cycle duty update does not add a new current sample; increasing effective sample rate would need a second ADC trigger/conversion/ISR per period (25 us period), doubling ISR/ADC load.",
            "Current prediction can cancel modeled delay ideally (0.5 Ts residual ZOH) but relies on R/L model and amplifies quantization/ADC noise; perturbation sensitivity must be verified.",
            "Missed UEV load adds 1.0 Ts (2.5 Ts total): margins and usable bandwidth degrade, so ISR worst-case+jitter must stay inside the 50 us - 3.482 us deadline.",
            "Sustained unclipped dq voltage range remains Vmax=8.314 V at 24 V/D_MAX=0.8 for every delay scheme; at 504 rpm BEMF=8.093 V leaves 0.221 V (iq_limit=0.0428 A).",
        ],
    }
    with open(os.path.join(out_dir, "delay_bus_study.json"), "w", encoding="utf-8") as handle:
        json.dump(output, handle, indent=2, sort_keys=True)
    lines = ["# Condition 3 delay and bus-utilization study", ""]
    lines.append("## Timing facts")
    lines.append(
        "- ADC clk 10.625 MHz, SMP=24.5 cyc ({:.3f} us), conversion 12.5 cyc ({:.3f} us), total {:.3f} us; aperture center +{:.3f} us".format(
            ADC_SMP_US, ADC_CONV_US, ADC_TOTAL_US, APERTURE_CENTER_US
        )
    )
    lines.append(
        "- Low-side window 5.0 us at D_MAX=0.8; settle 2.0 us + ADC 3.482 us = {:.3f} us -> OPEN_BLOCKER (exceeds by {:.3f} us)".format(
            LOW_SIDE_SETTLE_US + ADC_TOTAL_US, LOW_SIDE_SETTLE_US + ADC_TOTAL_US - LOW_SIDE_WINDOW_US
        )
    )
    lines.append(
        "- ISR budget {:.1f} us of 50 us period; ADC result at +3.482 us leaves {:.2f} us to next UEV; jitter margin {:.1f} us".format(
            ISR_BUDGET_US, ISR_PERIOD_US - ADC_TOTAL_US, ISR_PERIOD_US - ISR_BUDGET_US
        )
    )
    lines.append("")
    lines.append("| scenario | total delay Ts | model bw3 Hz | PM deg | GM dB | worst PM | worst GM | max design Hz (PM60/GM6) |")
    lines.append("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
    for name, m in table.items():
        lines.append(
            "| {name} | {d:.3f} | {bw3:.1f} | {pm:.2f} | {gm:.2f} | {wpm:.2f} | {wgm:.2f} | {mx:.1f} |".format(
                name=name,
                d=m["total_delay_ts"],
                bw3=m["closed_loop_bw3_hz"] or float("nan"),
                pm=m["pm_deg"] if m["pm_deg"] is not None else float("nan"),
                gm=m["gm_db"] if m["gm_db"] is not None else float("inf"),
                wpm=m["worst_pm_deg"] if m["worst_pm_deg"] is not None else float("inf"),
                wgm=m["worst_gm_db"] if m["worst_gm_db"] is not None and m["worst_gm_db"] < 1e8 else float("inf"),
                mx=m["max_design_hz_at_pm60_gm6"],
            )
        )
    lines.append("")
    lines.append("## High-speed tracking at 504 rpm (fixed Vmax = {:.4f} V, BEMF = {:.4f} V, limit {:.4f} A)".format(
        V_MAX, high_speed["bemf_v"], high_speed["steady_iq_limit_a"]
    ))
    for key in ("step_0.04a_latency1", "step_0.04a_latency0", "step_0.06a_latency1", "step_0.06a_latency0"):
        s = high_speed[key]
        lines.append(
            "- {k}: target {t:.2f} A, peak error {pe:.5f} A, tail mean error {te:.5f} A, rms error {re:.5f} A".format(
                k=key, t=s["target_a"], pe=s["peak_error_a"], te=s["tail_mean_error_a"], re=s["rms_error_a"]
            )
        )
    lines.append("")
    for c in output["conclusions"]:
        lines.append("- " + c)
    with open(os.path.join(out_dir, "delay_bus_study.md"), "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
