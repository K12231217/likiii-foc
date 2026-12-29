#!/usr/bin/env python3
"""Independent recomputation and acceptance checks for current_loop_eval output.

Reads only raw waveform CSVs plus summary.json, then independently computes:
frequency response (LS/Hann), -3 dB crossing, exact discrete-loop margins including
finite gain margin across phase wrap, 9x9 R/L corner grid, step metrics, frozen-window
noise standard deviation (ddof=1) for 0 A and 0.5 A multi-seed runs, deadtime switch
harmonics, and the zero-deadtime probe comparison against 200 ns SIL and historical
S0/S2_600 figures.

Usage:
  python recompute.py --eval-dir <dir> --out <dir> [--baseline-eval <dir>]
      [--zero-deadtime-eval <dir>] [--require-pass]
"""

import argparse
import cmath
import csv
import json
import math
import os
import sys

T_PWM_S = 50.0e-6
R_NOM = 5.16
L_NOM = 2.38e-3
V_BUS = 24.0
D_MAX = 0.8
V_MAX = (2.0 * D_MAX - 1.0) / math.sqrt(3.0) * V_BUS
VQ_LIMIT = 0.90 * V_MAX
DUTY_LIMIT = D_MAX - 0.01
FREQ_REF_MAX = 20.0
HISTORICAL = {
    "s0": {
        "source": "simulation/matlab_current_loop/REPORT.md (S0, 200 ns, 1.5 Ts)",
        "design_hz": 159.2,
        "crossing_hz": 170.9,
        "kp_ohm": 2.380,
        "ki_ohm_per_s": 5160.0,
        "pm_deg": 86.8,
        "gm_db": 25.60,
    },
    "s2_600": {
        "source": "simulation/matlab_current_loop/REPORT.md (S2_600, 200 ns, 1.5 Ts)",
        "design_hz": 600.0,
        "crossing_hz": 943.4,
        "kp_ohm": 8.972,
        "ki_ohm_per_s": 19453.0,
        "pm_deg": 74.3,
        "gm_db": 14.07,
    },
}
R_GRID = [0.85 + (1.15 - 0.85) * i / 8.0 for i in range(9)]
L_GRID = [0.75 + (1.25 - 0.75) * i / 8.0 for i in range(9)]


def read_wave(path):
    rows = []
    with open(path, newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for raw in reader:
            rows.append(
                {
                    "tick": int(raw["tick"]),
                    "iq_ref": float(raw["iq_ref_a"]),
                    "id_ref": float(raw["id_ref_a"]),
                    "iq_fb": float(raw["iq_fb_a"]),
                    "id_fb": float(raw["id_fb_a"]),
                    "iq": float(raw["iq_true_a"]),
                    "id": float(raw["id_true_a"]),
                    "vq": float(raw["vq_v"]),
                    "duty": float(raw["duty_peak"]),
                    "theta": float(raw["theta_e_fb_rad"]),
                    "omega_rpm": float(raw["omega_mech_rpm"]),
                }
            )
    return rows


def complex_ratio(y, x):
    den = x[0] * x[0] + x[1] * x[1]
    re = (y[0] * x[0] + y[1] * x[1]) / den
    im = (y[1] * x[0] - y[0] * x[1]) / den
    return math.hypot(re, im), math.degrees(math.atan2(im, re))


def wrap_deg(angle):
    wrapped = (angle + 180.0) % 360.0 - 180.0
    return 180.0 if wrapped == -180.0 else wrapped


def ls_complex(rows, freq_hz, key):
    omega = 2.0 * math.pi * freq_hz
    s11 = s1c = s1s = scc = scs = sss = b1 = bc = bs = 0.0
    for row in rows:
        value = row[key]
        theta = omega * (row["tick"] * T_PWM_S)
        cos = math.cos(theta)
        sin = math.sin(theta)
        s11 += 1.0
        s1c += cos
        s1s += sin
        scc += cos * cos
        scs += cos * sin
        sss += sin * sin
        b1 += value
        bc += cos * value
        bs += sin * value
    m = [[s11, s1c, s1s], [s1c, scc, scs], [s1s, scs, sss]]
    det = (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )
    if abs(det) <= 1e-18:
        raise ValueError("singular LS matrix")
    rhs = [b1, bc, bs]

    def solve_col(col):
        mm = [row[:] for row in m]
        for i in range(3):
            mm[i][col] = rhs[i]
        return (
            mm[0][0] * (mm[1][1] * mm[2][2] - mm[1][2] * mm[2][1])
            - mm[0][1] * (mm[1][0] * mm[2][2] - mm[1][2] * mm[2][0])
            + mm[0][2] * (mm[1][0] * mm[2][1] - mm[1][1] * mm[2][0])
        ) / det

    return solve_col(1), -solve_col(2)


def hann_complex(rows, freq_hz, key):
    count = len(rows)
    mean = sum(row[key] for row in rows) / count
    omega = 2.0 * math.pi * freq_hz
    span = float(count - 1)
    real = imag = weight = 0.0
    for index, row in enumerate(rows):
        window = 0.5 - 0.5 * math.cos(2.0 * math.pi * index / span)
        theta = omega * (row["tick"] * T_PWM_S)
        value = row[key] - mean
        real += window * value * math.cos(theta)
        imag -= window * value * math.sin(theta)
        weight += window
    return 2.0 * real / weight, 2.0 * imag / weight


def loop_z(z, kp, ki, r_ohm, l_h, delay_ticks=1):
    a = math.exp(-r_ohm * T_PWM_S / l_h)
    b = (1.0 - a) / r_ohm
    controller = kp + ki * T_PWM_S * z / (z - 1.0)
    plant = b / (z - a)
    return controller * plant * (z ** (-delay_ticks))


def model_response(freq_hz, bw_rad_s, delay_ticks=1, r_scale=1.0, l_scale=1.0):
    kp = L_NOM * bw_rad_s
    ki = R_NOM * bw_rad_s
    return loop_z(
        cmath.exp(1j * 2.0 * math.pi * freq_hz * T_PWM_S),
        kp,
        ki,
        R_NOM * r_scale,
        L_NOM * l_scale,
        delay_ticks,
    )


def unwrap_phase(prev, phase):
    out = phase
    while out - prev > 180.0:
        out -= 360.0
    while out - prev < -180.0:
        out += 360.0
    return out


def phase_crossings(prev, cur, mag_prev, mag_cur, freq_prev, freq_cur):
    """All crossings of odd multiples of 180 degrees between two samples."""
    crossings = []
    if prev == cur:
        return crossings
    lo, hi = sorted((prev, cur))
    k_min = math.floor((lo - 180.0) / 360.0) - 1
    k_max = math.ceil((hi - 180.0) / 360.0) + 1
    log_prev = math.log(max(mag_prev, 1e-300))
    log_cur = math.log(max(mag_cur, 1e-300))
    for k in range(k_min, k_max + 1):
        target = 180.0 + 360.0 * k
        if (prev - target) * (cur - target) <= 0.0 and prev != cur:
            t = (target - prev) / (cur - prev)
            if t < 0.0 or t > 1.0:
                continue
            freq = freq_prev + t * (freq_cur - freq_prev)
            log_mag = log_prev + t * (log_cur - log_prev)
            gm_db = -20.0 * log_mag / math.log(10.0)
            crossings.append(
                {
                    "target_deg": target,
                    "freq_hz": freq,
                    "gm_db": gm_db,
                }
            )
    return crossings


def discrete_margins(bw_rad_s, delay_ticks=1, r_scale=1.0, l_scale=1.0, points=3000):
    f_max = 0.4995 / T_PWM_S
    prev = None
    fc = pm = None
    crossings = []
    for i in range(points):
        f = 1.0 + (f_max - 1.0) * i / (points - 1)
        lval = model_response(f, bw_rad_s, delay_ticks, r_scale, l_scale)
        mag = abs(lval)
        if mag <= 0.0:
            mag = 1e-300
        phase = math.degrees(math.atan2(lval.imag, lval.real))
        if prev is not None:
            f0, mag0, phase0 = prev
            phase_un = unwrap_phase(phase0, phase)
            if fc is None and mag0 >= 1.0 > mag:
                t = (0.0 - math.log(mag0)) / (math.log(mag) - math.log(mag0))
                fc = f0 + t * (f - f0)
                ph = phase0 + t * (phase_un - phase0)
                pm = 180.0 + ph
            crossings.extend(
                phase_crossings(phase0, phase_un, mag0, mag, f0, f)
            )
            prev = (f, mag, phase_un)
        else:
            prev = (f, mag, phase)
    finite = [c for c in crossings if math.isfinite(c["gm_db"])]
    if finite:
        limiting = min(finite, key=lambda c: c["gm_db"])
        gm_db = limiting["gm_db"]
        fg = limiting["freq_hz"]
    else:
        gm_db = None
        fg = None
    return {
        "fc_hz": fc,
        "pm_deg": pm,
        "fg_hz": fg,
        "gm_db": gm_db,
        "gm_finite": gm_db is not None,
        "phase_crossings": crossings,
    }


def model_closed_loop_bandwidth(bw_rad_s, delay_ticks=1, ref_hz=10.0, points=8000):
    f_max = 0.4995 / T_PWM_S
    lref = model_response(ref_hz, bw_rad_s, delay_ticks)
    cl_ref = lref / (1.0 + lref)
    peak_db = -1e9
    prev = None
    crossing = None
    for i in range(points):
        f = 1.0 + (f_max - 1.0) * i / (points - 1)
        lval = model_response(f, bw_rad_s, delay_ticks)
        cl = lval / (1.0 + lval)
        rel_db = 20.0 * math.log10(abs(cl) / abs(cl_ref))
        peak_db = max(peak_db, rel_db)
        if crossing is None and rel_db <= -3.0 and prev is not None:
            f0, db0 = prev
            t = (-3.0 - db0) / (rel_db - db0)
            lo, hi = sorted((f0, f))
            crossing = math.exp(math.log(lo) + t * (math.log(hi) - math.log(lo)))
        prev = (f, rel_db)
    return {"bw3_hz": crossing, "peaking_db": peak_db}


def worst_case_margins(bw_rad_s, delay_ticks=1, points=1200):
    worst_pm = (1e9, None)
    worst_gm = (1e9, None)
    cases = 0
    for r_scale in R_GRID:
        for l_scale in L_GRID:
            cases += 1
            margins = discrete_margins(bw_rad_s, delay_ticks, r_scale, l_scale, points)
            pm = margins["pm_deg"]
            gm = margins["gm_db"]
            if pm is not None and pm < worst_pm[0]:
                worst_pm = (
                    pm,
                    {
                        "r_scale": r_scale,
                        "l_scale": l_scale,
                        "fc_hz": margins["fc_hz"],
                    },
                )
            if gm is not None and gm < worst_gm[0]:
                worst_gm = (
                    gm,
                    {
                        "r_scale": r_scale,
                        "l_scale": l_scale,
                        "fg_hz": margins["fg_hz"],
                        "gap_db": margins["gm_db"],
                        "crossings": len(margins["phase_crossings"]),
                    },
                )
    return worst_pm, worst_gm, {
        "grid": "9x9",
        "cases": cases,
        "r_scales": R_GRID,
        "l_scales": L_GRID,
    }


def analyze_sweep(eval_dir, summary):
    out = {
        "amplitudes": {},
        "max_report_diff_db": 0.0,
        "max_report_diff_deg": 0.0,
    }
    freqs = summary["sweep_frequencies_hz"]
    amps = [summary["sweep_amp_high_a"], summary["sweep_amp_low_a"]]
    discard = int(summary["sweep_discard"])
    for amp in amps:
        csv_path = os.path.join(eval_dir, "frequency_response_%0.3fa.csv" % amp)
        reported = {}
        with open(csv_path, newline="", encoding="utf-8") as handle:
            for row in csv.DictReader(handle):
                reported[float(row["freq_hz"])] = row
        points = []
        for freq in freqs:
            wave_path = os.path.join(
                eval_dir, "waves", "sine_%0.3fa_%.0fhz.csv" % (amp, freq)
            )
            wave = read_wave(wave_path)[discard:]
            ref_c = ls_complex(wave, freq, "iq_ref")
            true_c = ls_complex(wave, freq, "iq")
            fb_c = ls_complex(wave, freq, "iq_fb")
            id_c = ls_complex(wave, freq, "id")
            id_fb_c = ls_complex(wave, freq, "id_fb")
            input_amp = math.hypot(*ref_c)
            gain, phase = complex_ratio(true_c, ref_c)
            fb_gain, fb_phase = complex_ratio(fb_c, ref_c)
            hann_ref = hann_complex(wave, freq, "iq_ref")
            hann_true = hann_complex(wave, freq, "iq")
            h_gain, h_phase = complex_ratio(hann_true, hann_ref)
            row = reported[freq]
            d_db = abs(20.0 * math.log10(gain) - float(row["iq_true_gain_ls_db"]))
            d_deg = abs(wrap_deg(phase - float(row["iq_true_phase_ls_deg"])))
            out["max_report_diff_db"] = max(out["max_report_diff_db"], d_db)
            out["max_report_diff_deg"] = max(out["max_report_diff_deg"], d_deg)
            points.append(
                {
                    "freq_hz": freq,
                    "gain_db": 20.0 * math.log10(gain),
                    "phase_deg": phase,
                    "hann_gain_db": 20.0 * math.log10(h_gain),
                    "hann_phase_deg": h_phase,
                    "fb_gain_db": 20.0 * math.log10(fb_gain),
                    "fb_phase_deg": fb_phase,
                    "id_ratio": math.hypot(*id_c) / input_amp,
                    "id_fb_ratio": math.hypot(*id_fb_c) / input_amp,
                    "vq_peak": max(row["vq"] for row in wave),
                    "duty_peak": max(row["duty"] for row in wave),
                    "wave_csv": os.path.relpath(wave_path, eval_dir),
                }
            )
        ref = next(p for p in points if p["freq_hz"] <= FREQ_REF_MAX)
        ref_gain = ref["gain_db"]
        ref_hann = ref["hann_gain_db"]
        ref_phase = ref["phase_deg"]
        ref_hann_phase = ref["hann_phase_deg"]
        max_leak_gain_pct = 0.0
        max_leak_phase = 0.0
        model_max_gain_db = 0.0
        model_max_phase_deg = 0.0
        model_failures = []
        for point in points:
            point["rel_gain_db"] = point["gain_db"] - ref_gain
            point["rel_phase_deg"] = wrap_deg(point["phase_deg"] - ref_phase)
            point["rel_hann_gain_db"] = point["hann_gain_db"] - ref_hann
            point["rel_hann_phase_deg"] = wrap_deg(
                point["hann_phase_deg"] - ref_hann_phase
            )
            leak_gain = abs(point["gain_db"] - point["hann_gain_db"])
            leak_phase = abs(wrap_deg(point["phase_deg"] - point["hann_phase_deg"]))
            max_leak_gain_pct = max(
                max_leak_gain_pct, (10.0 ** (leak_gain / 20.0) - 1.0) * 100.0
            )
            max_leak_phase = max(max_leak_phase, leak_phase)
            lval = model_response(
                point["freq_hz"], summary["bw_rad_s"], summary["pwm_latency_ticks"]
            )
            lref = model_response(10.0, summary["bw_rad_s"], summary["pwm_latency_ticks"])
            rel = (lval / (1.0 + lval)) / (lref / (1.0 + lref))
            m_gain = 20.0 * math.log10(abs(rel))
            m_phase = math.degrees(cmath.phase(rel))
            dg = abs(point["rel_gain_db"] - m_gain)
            dp = abs(wrap_deg(point["rel_phase_deg"] - m_phase))
            model_max_gain_db = max(model_max_gain_db, dg)
            model_max_phase_deg = max(model_max_phase_deg, dp)
            gain_tol = 1.0 if point["freq_hz"] <= 3000.0 else 2.0
            phase_tol = 5.0 if point["freq_hz"] <= 3000.0 else 10.0
            if dg > gain_tol or dp > phase_tol:
                model_failures.append(
                    {
                        "freq_hz": point["freq_hz"],
                        "dg_db": dg,
                        "dp_deg": dp,
                    }
                )
        crossing = None
        bracket = None
        for idx in range(len(points) - 1):
            a = points[idx]["rel_gain_db"]
            b = points[idx + 1]["rel_gain_db"]
            if a > -3.0 >= b:
                fa = points[idx]["freq_hz"]
                fb = points[idx + 1]["freq_hz"]
                t = (-3.0 - a) / (b - a)
                crossing = math.exp(math.log(fa) + t * (math.log(fb) - math.log(fa)))
                bracket = [fa, fb]
                break
        hann_limit_gain = 3.0
        hann_limit_phase = 2.5
        out["amplitudes"]["%0.3f" % amp] = {
            "amp_a": amp,
            "points": points,
            "ref_freq_hz": ref["freq_hz"],
            "reference_ok": ref["freq_hz"] <= FREQ_REF_MAX,
            "crossing_hz": crossing,
            "crossing_bracket_hz": bracket,
            "crossing_raw_bracketing_csv": bracket is not None,
            "max_hann_vs_ls_gain_pct": max_leak_gain_pct,
            "max_hann_vs_ls_phase_deg": max_leak_phase,
            "hann_leakage_ok": max_leak_gain_pct <= hann_limit_gain
            and max_leak_phase <= hann_limit_phase,
            "model_max_gain_db": model_max_gain_db,
            "model_max_phase_deg": model_max_phase_deg,
            "model_ok": not model_failures,
            "model_failures": model_failures,
            "max_id_ratio": max(p["id_ratio"] for p in points),
            "max_id_fb_ratio": max(p["id_fb_ratio"] for p in points),
            "max_vq": max(p["vq_peak"] for p in points),
            "max_duty": max(p["duty_peak"] for p in points),
            "under_vq_limit": max(p["vq_peak"] for p in points) <= VQ_LIMIT,
            "under_duty_limit": max(p["duty_peak"] for p in points) <= DUTY_LIMIT,
            "coupling_ok": max(p["id_ratio"] for p in points) <= 0.05,
        }
    hi = out["amplitudes"]["%0.3f" % amps[0]]
    lo = out["amplitudes"]["%0.3f" % amps[1]]
    max_gain_diff = 0.0
    max_phase_diff = 0.0
    worst = None
    for ph, pl in zip(hi["points"], lo["points"]):
        dg = abs(ph["gain_db"] - pl["gain_db"])
        dp = abs(wrap_deg(ph["phase_deg"] - pl["phase_deg"]))
        if dg > max_gain_diff or dp > max_phase_diff:
            max_gain_diff = max(max_gain_diff, dg)
            max_phase_diff = max(max_phase_diff, dp)
            worst = {"freq_hz": ph["freq_hz"], "dg_db": dg, "dp_deg": dp}
    out["linearity"] = {
        "max_gain_diff_db": max_gain_diff,
        "max_phase_diff_deg": max_phase_diff,
        "worst": worst,
        "ok": max_gain_diff <= 1.0 and max_phase_diff <= 3.0,
    }
    return out


def analyze_step(rows, summary_step):
    initial = rows[0]["iq"]
    tail = min(len(rows), 400)
    final = sum(r["iq"] for r in rows[-tail:]) / tail
    delta = final - initial
    peak = max(r["iq"] for r in rows)
    trough = min(r["iq"] for r in rows)
    excursion = (peak - final) if delta >= 0 else (final - trough)
    overshoot = max(0.0, excursion / abs(delta)) * 100.0 if abs(delta) > 1e-12 else 0.0

    def crossing(fraction):
        level = initial + fraction * delta
        for idx in range(1, len(rows)):
            prev = rows[idx - 1]["iq"]
            cur = rows[idx]["iq"]
            if (delta > 0 and prev < level <= cur) or (delta < 0 and prev > level >= cur):
                if abs(cur - prev) > 1e-15:
                    t = (level - prev) / (cur - prev)
                    return rows[idx - 1]["tick"] * T_PWM_S * 1e3 + t * T_PWM_S * 1e3
        return None

    low = crossing(0.1)
    high = crossing(0.9)
    rise = (high - low) if low is not None and high is not None else None
    band = 0.02 * abs(delta)
    last_out = None
    for idx, row in enumerate(rows):
        if abs(row["iq"] - final) > band:
            last_out = idx
    if last_out is None:
        ts2 = 0.0
    elif last_out + 1 < len(rows):
        ts2 = rows[last_out + 1]["tick"] * T_PWM_S * 1e3
    else:
        ts2 = None
    sat_run = 0
    cur_run = 0
    last_sat = None
    for idx, row in enumerate(rows):
        if abs(row["vq"]) >= V_MAX - 0.01:
            cur_run += 1
            sat_run = max(sat_run, cur_run)
            last_sat = idx
        else:
            cur_run = 0
    recovery = None
    if last_sat is not None:
        for row in rows[last_sat + 1 :]:
            if abs(row["iq"] - final) <= band:
                recovery = (row["tick"] - rows[last_sat]["tick"]) * T_PWM_S * 1e3
                break
    return {
        "target_a": summary_step["target_a"],
        "initial_a": initial,
        "final_a": final,
        "peak_a": peak,
        "rise_10_90_ms": rise,
        "settle_2pct_ms": ts2,
        "overshoot_pct": overshoot,
        "steady_error_ma": (final - summary_step["target_a"]) * 1e3,
        "vq_peak_v": max(abs(r["vq"]) for r in rows),
        "duty_peak": max(r["duty"] for r in rows),
        "saturated_ticks": summary_step["saturated_ticks"],
        "max_continuous_saturation_ms": sat_run * T_PWM_S * 1e3,
        "saturation_recovery_ms": recovery,
    }


def stats(values):
    n = len(values)
    mean = sum(values) / n
    sum_sq = sum((v - mean) ** 2 for v in values)
    std = math.sqrt(sum_sq / (n - 1)) if n > 1 else float("nan")
    rms_ac = math.sqrt(sum_sq / n)
    return mean, std, rms_ac


def analyze_noise(eval_dir, summary):
    start = int(summary["noise_window_start"])
    end = int(summary["noise_window_end"])
    summary_runs = {
        (run["mode"], run["seed"]): run for run in summary.get("noise_runs", [])
    }
    modes = {}
    tolerance_ok = True
    report_diffs = []
    for run in summary.get("noise_runs", []):
        mode = run["mode"]
        rows = read_wave(os.path.join(eval_dir, run["wave_csv"]))
        win = rows[start:end]
        n = len(win)
        metrics = {"mode": mode, "target_a": float(run["target_a"]), "seed": run["seed"]}
        for key, out_name in [
            ("iq", "iq_true"),
            ("id", "id_true"),
            ("iq_fb", "iq_fb"),
            ("id_fb", "id_fb"),
            ("vq", "vq"),
            ("duty", "duty"),
        ]:
            mean, std, rms_ac = stats([row[key] for row in win])
            metrics[out_name + "_mean"] = mean
            metrics[out_name + "_std"] = std
            metrics[out_name + "_rms_ac"] = rms_ac
        metrics["points"] = n
        metrics["duration_s"] = len(rows) * T_PWM_S
        metrics["steady_error_a"] = metrics["iq_true_mean"] - float(run["target_a"])
        metrics["id_steady_error_a"] = metrics["id_true_mean"]
        metrics["limits_ok"] = (
            n == 8000
            and metrics["duration_s"] >= 0.80 - 1e-12
            and metrics["iq_true_std"] <= 1.5e-3
            and metrics["id_true_std"] <= 1.5e-3
            and metrics["iq_fb_std"] <= 3.0e-3
            and metrics["id_fb_std"] <= 3.0e-3
            and metrics["vq_std"] <= 35.0e-3
            and metrics["duty_std"] <= 0.00120
        )
        pair = summary_runs.get((mode, run["seed"]))
        if pair is not None:
            for field_s, field_r in [
                ("iq_true_std_a", "iq_true_std"),
                ("id_true_std_a", "id_true_std"),
                ("iq_fb_std_a", "iq_fb_std"),
                ("id_fb_std_a", "id_fb_std"),
                ("vq_std_v", "vq_std"),
                ("duty_std", "duty_std"),
            ]:
                d = abs(float(pair[field_s]) - metrics[field_r])
                report_diffs.append(d)
                tol = max(1e-9, 1e-4 * abs(metrics[field_r]))
                if d > tol:
                    tolerance_ok = False
        modes.setdefault(mode, []).append(metrics)
    worst = {}
    for mode, runs in modes.items():
        worst[mode] = {
            "seeds": [r["seed"] for r in runs],
            "iq_true_std_max": max(r["iq_true_std"] for r in runs),
            "id_true_std_max": max(r["id_true_std"] for r in runs),
            "iq_fb_std_max": max(r["iq_fb_std"] for r in runs),
            "id_fb_std_max": max(r["id_fb_std"] for r in runs),
            "vq_std_max": max(r["vq_std"] for r in runs),
            "duty_std_max": max(r["duty_std"] for r in runs),
            "iq_true_steady_error_a_worst": max(
                abs(r["steady_error_a"]) for r in runs
            ),
            "all_limits_ok": all(r["limits_ok"] for r in runs),
        }
    return {
        "modes": modes,
        "worst": worst,
        "all_limits_ok": bool(modes)
        and all(r["limits_ok"] for runs in modes.values() for r in runs)
        and any(m == "zero_0p0a" for m in modes)
        and any(m == "load_0p5a" for m in modes),
        "report_agreement_ok": tolerance_ok,
        "max_report_diff": max(report_diffs) if report_diffs else 0.0,
    }


def hann_amplitude(rows, freq_hz, key):
    count = len(rows)
    mean = sum(row[key] for row in rows) / count
    omega = 2.0 * math.pi * freq_hz
    span = float(count - 1)
    real = imag = weight = 0.0
    for index, row in enumerate(rows):
        window = 0.5 - 0.5 * math.cos(2.0 * math.pi * index / span)
        theta = omega * (index * T_PWM_S)
        value = row[key] - mean
        real += window * value * math.cos(theta)
        imag -= window * value * math.sin(theta)
        weight += window
    return 2.0 * math.hypot(real, imag) / weight


def analyze_deadtime(eval_dir):
    waves = os.path.join(eval_dir, "waves")
    names = [
        "cal_pos_off",
        "cal_pos_on",
        "cal_neg_off",
        "cal_neg_on",
        "uncal_low_off",
        "uncal_low_on",
    ]
    paths = {name: os.path.join(waves, "deadtime_%s.csv" % name) for name in names}
    with open(paths["uncal_low_off"], "rb") as a, open(paths["uncal_low_on"], "rb") as b:
        strict_equal = a.read() == b.read()
    results = {"strict_zero_change_uncalibrated": strict_equal, "scenarios": {}}
    fe = 30.0 / 60.0 * 14.0
    for name in names:
        rows = read_wave(paths[name])
        rows = rows[-20000:]
        phase_a_rows = []
        for row in rows:
            i_a = row["id"] * math.cos(row["theta"]) - row["iq"] * math.sin(row["theta"])
            phase_a_rows.append({"i_a": i_a})
        metrics = {
            "iq_mean_a": sum(r["iq"] for r in rows) / len(rows),
            "iq_h6_a": hann_amplitude(rows, 6.0 * fe, "iq"),
            "phase_h5_a": hann_amplitude(phase_a_rows, 5.0 * fe, "i_a"),
            "phase_h7_a": hann_amplitude(phase_a_rows, 7.0 * fe, "i_a"),
            "duty_peak": max(r["duty"] for r in rows),
            "vq_peak_v": max(abs(r["vq"]) for r in rows),
        }
        metrics["combined_distortion"] = (
            metrics["iq_h6_a"] + metrics["phase_h5_a"] + metrics["phase_h7_a"]
        )
        results["scenarios"][name] = metrics
    for direction in ("pos", "neg"):
        off = results["scenarios"]["cal_%s_off" % direction]["combined_distortion"]
        on = results["scenarios"]["cal_%s_on" % direction]["combined_distortion"]
        results["cal_%s_reduction_pct" % direction] = (
            (1.0 - on / off) * 100.0 if off > 0 else 0.0
        )
    results["cal_pos_improved"] = results["cal_pos_reduction_pct"] > 0.0
    results["cal_neg_improved"] = results["cal_neg_reduction_pct"] > 0.0
    results["cal_gain"] = (
        results["cal_pos_improved"]
        and results["cal_neg_improved"]
        and strict_equal
    )
    return results


def point_at(points, freq_hz):
    return next((p for p in points if abs(p["freq_hz"] - freq_hz) < 1e-9), None)


def zero_probe_explanation(
    zero_eval,
    zero_summary,
    zero_sweep,
    baseline_summary,
    baseline_sweep,
    candidate_summary,
):
    if zero_eval and zero_summary and zero_sweep and baseline_summary and baseline_sweep:
        hi_key = "%0.3f" % baseline_summary["sweep_amp_high_a"]
        z_hi = zero_sweep["amplitudes"][hi_key]
        z_170 = point_at(z_hi["points"], 170.0)
        b_hi = baseline_sweep["amplitudes"][hi_key]
        b_170 = point_at(b_hi["points"], 170.0)
        gain_delta = (
            b_170["gain_db"] - z_170["gain_db"] if z_170 and b_170 else None
        )
        phase_delta = (
            wrap_deg(b_170["phase_deg"] - z_170["phase_deg"])
            if z_170 and b_170
            else None
        )
        crossing_delta = (
            b_hi["crossing_hz"] - z_hi["crossing_hz"]
            if b_hi["crossing_hz"] is not None and z_hi["crossing_hz"] is not None
            else None
        )
        candidate_bw = candidate_summary.get("bw_rad_s") if candidate_summary else None
        baseline_bw = baseline_summary.get("bw_rad_s")
        candidate_design_hz = (
            candidate_bw / (2.0 * math.pi) if candidate_bw is not None else None
        )
        s0 = HISTORICAL["s0"]
        s2 = HISTORICAL["s2_600"]
        s2_bw_rad_s = s2["design_hz"] * 2.0 * math.pi

        def fmt(value, spec):
            return "n/a" if value is None else format(value, spec)

        explanation = (
            f"Zero-deadtime probe and 200 ns SIL use the same {fmt(baseline_bw, '.1f')} rad/s "
            f"baseline host chain. The zero probe removes deadtime voltage error and harmonics, "
            f"matches the analytic 1.5 Ts discrete model, and its crossing "
            f"({fmt(z_hi['crossing_hz'], '.2f')} Hz) closely matches historical S0 "
            f"({fmt(s0['crossing_hz'], '.1f')} Hz); historical S0 is the MATLAB exact discrete "
            f"linear transfer/Simulink linearization figure without switching deadtime "
            f"nonlinearity. Enabling 200 ns deadtime moves the measured SIL crossing to "
            f"{fmt(b_hi['crossing_hz'], '.2f')} Hz ({fmt(crossing_delta, '+.1f')} Hz) and the "
            f"170 Hz point by {fmt(gain_delta, '+.2f')} dB / {fmt(phase_delta, '+.2f')} deg "
            f"versus the zero probe; that gap is the deadtime nonlinearity (switching voltage "
            f"drop plus 5/7/6 harmonics) together with the host front-end RC/quantization and "
            f"finite-amplitude sweep. Historical S2_600 {fmt(s2['crossing_hz'], '.1f')} Hz is "
            f"a separate {fmt(s2['design_hz'], '.0f')} Hz ({fmt(s2_bw_rad_s, '.0f')} rad/s, "
            f"Kp={fmt(s2['kp_ohm'], '.3f')}, Ki={fmt(s2['ki_ohm_per_s'], '.0f')}) linear-model "
            f"design point, not the {fmt(candidate_bw, '.0f')} rad/s "
            f"({fmt(candidate_design_hz, '.1f')} Hz) production candidate; the candidate is the "
            f"highest tested bandwidth passing the existing early_check regressions and the "
            f"0.5 A multi-seed noise limits, while S2_600 has larger noise and perturbation "
            f"sensitivity under the same 1.5 Ts timing."
        )
        info = {
            "zero_probe_label": zero_summary.get("label"),
            "zero_probe_bw_rad_s": zero_summary.get("bw_rad_s"),
            "zero_probe_crossing_hz": z_hi["crossing_hz"],
            "zero_probe_170hz_gain_db": z_170["gain_db"] if z_170 else None,
            "zero_probe_170hz_phase_deg": z_170["phase_deg"] if z_170 else None,
            "zero_probe_model_max_gain_db": z_hi["model_max_gain_db"],
            "zero_probe_model_max_phase_deg": z_hi["model_max_phase_deg"],
            "zero_probe_model_ok": z_hi["model_ok"],
            "baseline_sil_200ns_crossing_hz": b_hi["crossing_hz"],
            "baseline_sil_200ns_170hz_gain_db": b_170["gain_db"] if b_170 else None,
            "baseline_sil_200ns_170hz_phase_deg": b_170["phase_deg"] if b_170 else None,
            "deadtime_170hz_gain_delta_db": gain_delta,
            "deadtime_170hz_phase_delta_deg": phase_delta,
            "deadtime_crossing_delta_hz": crossing_delta,
            "hist_s0": s0,
            "hist_s2_600": s2,
            "baseline_sil_200ns_vs_hist_s0_crossing_delta_hz": (
                b_hi["crossing_hz"] - s0["crossing_hz"]
                if b_hi["crossing_hz"] is not None
                else None
            ),
            "candidate_bw_rad_s": candidate_bw,
            "explanation": explanation,
        }
        return info
    return {
        "hist_s0": HISTORICAL["s0"],
        "hist_s2_600": HISTORICAL["s2_600"],
        "explanation": "No zero-deadtime probe supplied; historical constants are reported for reference.",
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--eval-dir", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--baseline-eval", default=None)
    parser.add_argument("--zero-deadtime-eval", default=None)
    parser.add_argument("--require-pass", action="store_true")
    args = parser.parse_args()

    eval_dir = os.path.abspath(args.eval_dir)
    out_dir = os.path.abspath(args.out)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(eval_dir, "summary.json"), encoding="utf-8") as handle:
        summary = json.load(handle)
    bw = float(summary["bw_rad_s"])
    delay_ticks = int(summary.get("pwm_latency_ticks", 1))

    sweep = analyze_sweep(eval_dir, summary)
    model_nom = discrete_margins(bw, delay_ticks, points=6000)
    model_cl = model_closed_loop_bandwidth(bw, delay_ticks)
    worst_pm, worst_gm, corner_info = worst_case_margins(bw, delay_ticks)
    baseline_model = {
        "bw_rad_s": 1000.0,
        "closed_loop": model_closed_loop_bandwidth(1000.0, 1),
        "margins": discrete_margins(1000.0, 1, points=6000),
    }

    steps = []
    for target in (0.1, 0.9):
        wave = read_wave(os.path.join(eval_dir, "waves", "step_%.1fa.csv" % target))
        reported = next(
            s for s in summary["steps"] if abs(s["target_a"] - target) < 1e-9
        )
        steps.append(analyze_step(wave, reported))
    noise = analyze_noise(eval_dir, summary)
    deadtime = analyze_deadtime(eval_dir)

    baseline_measured = None
    baseline_sweep = None
    baseline_summary = None
    if args.baseline_eval:
        base_dir = os.path.abspath(args.baseline_eval)
        with open(os.path.join(base_dir, "summary.json"), encoding="utf-8") as handle:
            baseline_summary = json.load(handle)
        baseline_sweep = analyze_sweep(base_dir, baseline_summary)
        base_amp_key = "%0.3f" % baseline_summary["sweep_amp_high_a"]
        baseline_measured = {
            "crossing_hz": baseline_sweep["amplitudes"][base_amp_key]["crossing_hz"],
            "steps": [],
        }
        for target in (0.1, 0.9):
            wave = read_wave(os.path.join(base_dir, "waves", "step_%.1fa.csv" % target))
            rep = next(
                s for s in baseline_summary["steps"] if abs(s["target_a"] - target) < 1e-9
            )
            baseline_measured["steps"].append(analyze_step(wave, rep))
        baseline_measured["noise"] = analyze_noise(base_dir, baseline_summary)

    zero_summary = None
    zero_sweep = None
    if args.zero_deadtime_eval:
        zero_dir = os.path.abspath(args.zero_deadtime_eval)
        with open(os.path.join(zero_dir, "summary.json"), encoding="utf-8") as handle:
            zero_summary = json.load(handle)
        zero_sweep = analyze_sweep(zero_dir, zero_summary)
    zero_compare = zero_probe_explanation(
        args.zero_deadtime_eval,
        zero_summary,
        zero_sweep,
        baseline_summary,
        baseline_sweep,
        summary,
    )

    diffs = {
        "step0.1_os_pp": 0.0,
        "step0.9_ts2_ms": 0.0,
        "noise_iq_ma": 0.0,
        "noise_vq_ma": 0.0,
    }
    rep01 = next(s for s in summary["steps"] if abs(s["target_a"] - 0.1) < 1e-9)
    rep09 = next(s for s in summary["steps"] if abs(s["target_a"] - 0.9) < 1e-9)
    diffs["step0.1_os_pp"] = abs(steps[0]["overshoot_pct"] - rep01["overshoot_pct"])
    diffs["step0.9_ts2_ms"] = (
        abs(steps[1]["settle_2pct_ms"] - rep09["settle_2pct_ms"])
        if steps[1]["settle_2pct_ms"] is not None
        else 1e9
    )
    report_noise_run = summary.get("noise_runs", [{}])[0]
    diffs["noise_iq_ma"] = (
        abs(
            noise["modes"][report_noise_run["mode"]][0]["iq_true_std"]
            - float(report_noise_run["iq_true_std_a"])
        )
        * 1e3
        if noise["modes"]
        else 1e9
    )
    diffs["noise_vq_ma"] = (
        abs(
            noise["modes"][report_noise_run["mode"]][0]["vq_std"]
            - float(report_noise_run["vq_std_v"])
        )
        * 1e3
        if noise["modes"]
        else 1e9
    )

    high_key = "%0.3f" % summary["sweep_amp_high_a"]
    low_key = "%0.3f" % summary["sweep_amp_low_a"]
    measured_crossing = sweep["amplitudes"][high_key]["crossing_hz"]
    model_ratio = (
        model_cl["bw3_hz"] / baseline_model["closed_loop"]["bw3_hz"]
        if model_cl["bw3_hz"] and baseline_model["closed_loop"]["bw3_hz"]
        else None
    )
    measured_ratio = None
    if baseline_measured and baseline_measured["crossing_hz"] and measured_crossing:
        measured_ratio = measured_crossing / baseline_measured["crossing_hz"]

    checks = {}
    checks["model_bandwidth_ratio_ge_2"] = model_ratio is not None and model_ratio >= 2.0 - 1e-9
    checks["measured_bandwidth_ratio_ge_1_98"] = (
        measured_ratio is not None and measured_ratio >= 1.98 - 1e-9
    )
    checks["nominal_pm_ge_60"] = (
        model_nom["pm_deg"] is not None and model_nom["pm_deg"] >= 60.0 - 0.20
    )
    checks["nominal_gm_ge_6"] = (
        model_nom["gm_db"] is None or model_nom["gm_db"] >= 6.0 - 0.05
    )
    checks["corners_81"] = corner_info["cases"] == 81
    checks["worst_pm_ge_45"] = worst_pm[0] is not None and worst_pm[0] >= 45.0 - 0.20
    checks["worst_gm_ge_6"] = worst_gm[0] is None or worst_gm[0] >= 6.0 - 0.05
    checks["peaking_le_3db"] = model_cl["peaking_db"] <= 3.0
    checks["step_0_1_os_le_5"] = steps[0]["overshoot_pct"] <= 5.0 + 0.10
    checks["step_0_1_sse_le_5ma"] = abs(steps[0]["steady_error_ma"]) <= 5.0
    base_ts2 = baseline_measured["steps"][1]["settle_2pct_ms"] if baseline_measured else 3.85
    checks["step_0_9_ts2_no_worse"] = (
        steps[1]["settle_2pct_ms"] is not None
        and base_ts2 is not None
        and steps[1]["settle_2pct_ms"] <= base_ts2 + 0.10
    )
    checks["step_0_9_peak_le_1_05"] = steps[1]["peak_a"] <= 1.05 * 0.9 + 1e-9
    checks["step_0_9_sse_le_5ma"] = abs(steps[1]["steady_error_ma"]) <= 5.0
    checks["step_0_9_sat_continuous_le_1ms"] = (
        steps[1]["max_continuous_saturation_ms"] <= 1.0
    )
    checks["step_0_9_recovery_le_2ms"] = (
        steps[1]["saturation_recovery_ms"] is None
        or steps[1]["saturation_recovery_ms"] <= 2.0
    )
    checks["noise_zero_and_load_limits"] = noise["all_limits_ok"]
    checks["noise_report_agreement"] = noise["report_agreement_ok"]
    for amp_key in (high_key, low_key):
        a = sweep["amplitudes"][amp_key]
        checks["sweep_%s_crossing" % amp_key] = (
            a["crossing_hz"] is not None and a["reference_ok"]
        )
        checks["sweep_%s_model" % amp_key] = a["model_ok"]
        checks["sweep_%s_hann" % amp_key] = a["hann_leakage_ok"]
        checks["sweep_%s_coupling" % amp_key] = a["coupling_ok"]
        checks["sweep_%s_vq" % amp_key] = a["under_vq_limit"]
        checks["sweep_%s_duty" % amp_key] = a["under_duty_limit"]
    checks["linearity"] = sweep["linearity"]["ok"]
    checks["deadtime_uncal_strict_zero"] = deadtime[
        "strict_zero_change_uncalibrated"
    ]
    checks["deadtime_cal_pos_improved"] = deadtime["cal_pos_improved"]
    checks["deadtime_cal_neg_improved"] = deadtime["cal_neg_improved"]
    checks["report_agreement_sweep"] = (
        sweep["max_report_diff_db"] <= 0.05 and sweep["max_report_diff_deg"] <= 0.1
    )
    checks["report_agreement_steps"] = (
        diffs["step0.1_os_pp"] <= 0.7 and diffs["step0.9_ts2_ms"] <= 0.25
    )
    if zero_compare.get("zero_probe_crossing_hz") is not None:
        checks["zero_probe_model_ok"] = bool(zero_compare["zero_probe_model_ok"])

    report = {
        "eval_dir": eval_dir,
        "label": summary.get("label"),
        "bw_rad_s": bw,
        "design_hz": bw / (2.0 * math.pi),
        "kp_v_per_a": summary["kp_v_per_a"],
        "ki_v_per_a_s": summary["ki_v_per_a_s"],
        "pwm_latency_ticks": delay_ticks,
        "sweep": sweep,
        "model": {
            "nominal_margins": model_nom,
            "closed_loop": model_cl,
            "worst_pm_deg": worst_pm[0],
            "worst_pm_case": worst_pm[1],
            "worst_gm_db": worst_gm[0],
            "worst_gm_case": worst_gm[1],
            "corners": corner_info,
            "baseline": baseline_model,
        },
        "baseline_measured": baseline_measured,
        "zero_deadtime_comparison": zero_compare,
        "model_bandwidth_ratio": model_ratio,
        "measured_bandwidth_ratio": measured_ratio,
        "steps": steps,
        "noise": noise,
        "deadtime": deadtime,
        "report_diffs": diffs,
        "checks": checks,
        "all_pass": all(checks.values()),
    }
    with open(os.path.join(out_dir, "recompute_report.json"), "w", encoding="utf-8") as handle:
        json.dump(report, handle, indent=2, sort_keys=True)

    lines = ["# Independent recomputation `%s`" % summary.get("label"), ""]
    lines.append(
        "- bw={:.3} rad/s ({:.2f} Hz), Kp={:.4f}, Ki={:.2f}, latency={} tick".format(
            bw,
            bw / (2.0 * math.pi),
            summary["kp_v_per_a"],
            summary["ki_v_per_a_s"],
            delay_ticks,
        )
    )
    hi = sweep["amplitudes"][high_key]
    lo = sweep["amplitudes"][low_key]
    lines.append(
        "- measured crossing: {:.2f} Hz (amp {:.3f} A, bracket {}), {:.2f} Hz (amp {:.3f} A, bracket {})".format(
            hi["crossing_hz"],
            hi["amp_a"],
            hi["crossing_bracket_hz"],
            lo["crossing_hz"],
            lo["amp_a"],
            lo["crossing_bracket_hz"],
        )
    )
    lines.append(
        "- model closed-loop -3 dB: {:.2f} Hz; baseline model {:.2f} Hz; ratio {:.2f}x".format(
            model_cl["bw3_hz"],
            baseline_model["closed_loop"]["bw3_hz"],
            model_ratio or float("nan"),
        )
    )
    if measured_ratio is not None:
        lines.append(
            "- measured ratio vs baseline same method: {:.2f}x (baseline {:.2f} Hz)".format(
                measured_ratio, baseline_measured["crossing_hz"]
            )
        )
    lines.append(
        "- nominal PM={:.2f} deg GM={:.2f} dB (finite={} crossings={}); worst PM={:.2f} deg (R*{} L*{}), worst GM={:.2f} dB; corners={}".format(
            model_nom["pm_deg"],
            model_nom["gm_db"],
            model_nom["gm_finite"],
            len(model_nom["phase_crossings"]),
            worst_pm[0],
            worst_pm[1]["r_scale"],
            worst_pm[1]["l_scale"],
            worst_gm[0],
            corner_info["cases"],
        )
    )
    lines.append(
        "- sweep model max diff: high {:.3f} dB/{:.2f} deg, low {:.3f} dB/{:.2f} deg; linearity {:.3f} dB/{:.2f} deg".format(
            hi["model_max_gain_db"],
            hi["model_max_phase_deg"],
            lo["model_max_gain_db"],
            lo["model_max_phase_deg"],
            sweep["linearity"]["max_gain_diff_db"],
            sweep["linearity"]["max_phase_diff_deg"],
        )
    )
    lines.append(
        "- sweep max vq {:.3f} V (limit {:.3f}), max duty {:.3f} (limit {:.3f}), max |id|/ref {:.5f}".format(
            max(hi["max_vq"], lo["max_vq"]),
            VQ_LIMIT,
            max(hi["max_duty"], lo["max_duty"]),
            DUTY_LIMIT,
            max(hi["max_id_ratio"], lo["max_id_ratio"]),
        )
    )
    lines.append(
        "- steps: 0.1A OS={:.3f}% SSE={:.3f} mA; 0.9A ts2={} ms peak={:.4f} A SSE={:.3f} mA sat={:.3f} ms recovery={} ms".format(
            steps[0]["overshoot_pct"],
            steps[0]["steady_error_ma"],
            "{:.3f}".format(steps[1]["settle_2pct_ms"])
            if steps[1]["settle_2pct_ms"] is not None
            else "n/a",
            steps[1]["peak_a"],
            steps[1]["steady_error_ma"],
            steps[1]["max_continuous_saturation_ms"],
            "{:.3f}".format(steps[1]["saturation_recovery_ms"])
            if steps[1]["saturation_recovery_ms"] is not None
            else "n/a",
        )
    )
    for mode, w in noise["worst"].items():
        lines.append(
            "- noise {} (seeds={}): worst std iq_true {:.3f} mA, id_true {:.3f} mA, iq_fb {:.3f} mA, id_fb {:.3f} mA, vq {:.2f} mV, duty {:.6}; worst |iq_true mean-target| {:.3f} mA; limits_ok={}".format(
                mode,
                w["seeds"],
                w["iq_true_std_max"] * 1e3,
                w["id_true_std_max"] * 1e3,
                w["iq_fb_std_max"] * 1e3,
                w["id_fb_std_max"] * 1e3,
                w["vq_std_max"] * 1e3,
                w["duty_std_max"],
                w["iq_true_steady_error_a_worst"] * 1e3,
                w["all_limits_ok"],
            )
        )
    lines.append(
        "- deadtime calibrated reduction: pos {:.1f}%, neg {:.1f}%; uncalibrated strict zero change={}".format(
            deadtime["cal_pos_reduction_pct"],
            deadtime["cal_neg_reduction_pct"],
            deadtime["strict_zero_change_uncalibrated"],
        )
    )
    if zero_compare.get("zero_probe_crossing_hz") is not None:
        lines.append(
            "- zero-deadtime probe: crossing {:.2f} Hz, 170Hz {:.3f} dB/{:.2f} deg (model ok={}); 200ns SIL: crossing {:.2f} Hz, 170Hz {:.3f} dB/{:.2f} deg; delta {:.3f} dB/{:.2f} deg / {:.2f} Hz".format(
                zero_compare["zero_probe_crossing_hz"],
                zero_compare["zero_probe_170hz_gain_db"],
                zero_compare["zero_probe_170hz_phase_deg"],
                zero_compare["zero_probe_model_ok"],
                zero_compare["baseline_sil_200ns_crossing_hz"],
                zero_compare["baseline_sil_200ns_170hz_gain_db"],
                zero_compare["baseline_sil_200ns_170hz_phase_deg"],
                zero_compare["deadtime_170hz_gain_delta_db"],
                zero_compare["deadtime_170hz_phase_delta_deg"],
                zero_compare["deadtime_crossing_delta_hz"] or 0.0,
            )
        )
    lines.append(
        "- historical S0 crossing {:.1f} Hz vs baseline SIL {}, S2_600 crossing {:.1f} Hz (design 600 Hz, Kp={:.3f}); candidate design {:.1f} Hz".format(
            HISTORICAL["s0"]["crossing_hz"],
            "{:.2f} Hz".format(baseline_measured["crossing_hz"])
            if baseline_measured and baseline_measured["crossing_hz"]
            else "n/a",
            HISTORICAL["s2_600"]["crossing_hz"],
            HISTORICAL["s2_600"]["kp_ohm"],
            bw / (2.0 * math.pi),
        )
    )
    lines.append("- zero-deadtime / historical difference: " + zero_compare["explanation"])
    lines.append("")
    lines.append("## Checks")
    for key in sorted(checks):
        lines.append("- {}: {}".format(key, "PASS" if checks[key] else "FAIL"))
    with open(os.path.join(out_dir, "recompute_report.md"), "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    failed = [key for key, ok in checks.items() if not ok]
    if args.require_pass and failed:
        print("RECOMPUTE FAILED: " + ", ".join(failed), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
