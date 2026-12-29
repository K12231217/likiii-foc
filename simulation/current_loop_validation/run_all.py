#!/usr/bin/env python3
"""Replay the complete offline current-loop evaluation in a clean checkout.

Runs:
  1. current_loop_eval at candidate bandwidth (latency=1, 200 ns deadtime)
  2. current_loop_eval at baseline 1000 rad/s
  3. current_loop_eval at candidate bandwidth with latency=0
  4. current_loop_eval zero-deadtime probe (independent sweep probe)
  5. independent recompute + acceptance checks (candidate, baseline, zero probe)
  6. delay/bus-utilization study

All temporary files stay inside --out. Strictly offline and no dependency on
external experiment directories or hardcoded build output paths.
"""

import argparse
import json
import os
import subprocess
import sys


def run(cmd, env, log_path):
    with open(log_path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write("$ " + " ".join(cmd) + "\n")
        handle.flush()
        proc = subprocess.run(
            cmd, cwd=ROOT, env=env, stdout=handle, stderr=subprocess.STDOUT
        )
        handle.write("\n[exit_code={}]\n".format(proc.returncode))
    print("{:<100} exit={}".format(" ".join(cmd[:7]) + " ...", proc.returncode))
    return proc.returncode


def main():
    global ROOT
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default="target/current_loop_validation")
    parser.add_argument(
        "--params",
        default="simulation/current_loop_validation/candidate_params.json",
    )
    parser.add_argument("--bw", type=float, default=None)
    parser.add_argument("--label", default="candidate")
    parser.add_argument(
        "--target-dir",
        default=None,
        help="optional isolated CARGO_TARGET_DIR; defaults to env or <out>/_cargo_target",
    )
    args = parser.parse_args()
    ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    out = os.path.abspath(args.out)
    os.makedirs(out, exist_ok=True)
    tmp = os.path.join(out, "_tmp")
    os.makedirs(tmp, exist_ok=True)
    logs = os.path.join(out, "logs")
    os.makedirs(logs, exist_ok=True)
    params_path = os.path.abspath(os.path.join(ROOT, args.params))
    with open(params_path, encoding="utf-8") as handle:
        params = json.load(handle)
    bw = args.bw if args.bw is not None else float(params["candidate_bw_rad_s"])
    target_dir = (
        args.target_dir
        or os.environ.get("CARGO_TARGET_DIR")
        or os.path.join(out, "_cargo_target")
    )
    os.makedirs(target_dir, exist_ok=True)
    env = os.environ.copy()
    env["CARGO_NET_OFFLINE"] = "true"
    env["CARGO_TERM_COLOR"] = "never"
    env["TEMP"] = tmp
    env["TMP"] = tmp
    env["TMPDIR"] = tmp
    env["CARGO_TARGET_DIR"] = os.path.abspath(target_dir)
    env.pop("RUSTUP_TOOLCHAIN", None)

    amp_high = str(params["sweep"]["amp_high_a"])
    amp_low = str(params["sweep"]["amp_low_a"])
    deadtime_ns = str(params["motor"]["deadtime_ns"])
    cargo = [
        "cargo",
        "run",
        "--release",
        "--locked",
        "--offline",
        "-q",
        "-p",
        "sim-replay",
        "--example",
        "current_loop_eval",
        "--",
        "--amp-high",
        amp_high,
        "--amp-low",
        amp_low,
    ]
    cand_eval = os.path.join(out, args.label, "eval")
    base_eval = os.path.join(out, "baseline", "eval")
    lat0_eval = os.path.join(out, args.label, "_latency0", "eval")
    zero_eval = os.path.join(out, "baseline_zero_deadtime", "eval")
    statuses = []
    statuses.append(
        (
            "candidate_eval",
            run(
                cargo
                + [
                    "--out",
                    cand_eval,
                    "--bw",
                    "{:.6f}".format(bw),
                    "--deadtime-ns",
                    deadtime_ns,
                    "--label",
                    args.label,
                ],
                env,
                os.path.join(logs, "candidate_eval.log"),
            ),
        )
    )
    baseline_bw = float(params.get("baseline_bw_rad_s", 1000.0))
    statuses.append(
        (
            "baseline_eval",
            run(
                cargo
                + [
                    "--out",
                    base_eval,
                    "--bw",
                    "{:.6f}".format(baseline_bw),
                    "--deadtime-ns",
                    deadtime_ns,
                    "--label",
                    "baseline",
                ],
                env,
                os.path.join(logs, "baseline_eval.log"),
            ),
        )
    )
    statuses.append(
        (
            "candidate_latency0_eval",
            run(
                cargo
                + [
                    "--out",
                    lat0_eval,
                    "--bw",
                    "{:.6f}".format(bw),
                    "--deadtime-ns",
                    deadtime_ns,
                    "--label",
                    args.label + "_latency0",
                    "--latency",
                    "0",
                ],
                env,
                os.path.join(logs, "candidate_latency0_eval.log"),
            ),
        )
    )
    statuses.append(
        (
            "baseline_zero_deadtime_eval",
            run(
                cargo
                + [
                    "--out",
                    zero_eval,
                    "--bw",
                    "{:.6f}".format(baseline_bw),
                    "--deadtime-ns",
                    "0",
                    "--label",
                    "baseline_zero_deadtime",
                ],
                env,
                os.path.join(logs, "baseline_zero_deadtime_eval.log"),
            ),
        )
    )
    py = sys.executable
    recompute = os.path.join(ROOT, "simulation", "current_loop_validation", "recompute.py")
    delay_study = os.path.join(
        ROOT, "simulation", "current_loop_validation", "delay_bus_study.py"
    )
    statuses.append(
        (
            "candidate_recompute",
            run(
                [
                    py,
                    recompute,
                    "--eval-dir",
                    cand_eval,
                    "--out",
                    os.path.join(out, args.label, "recompute"),
                    "--baseline-eval",
                    base_eval,
                    "--zero-deadtime-eval",
                    zero_eval,
                    "--require-pass",
                ],
                env,
                os.path.join(logs, "candidate_recompute.log"),
            ),
        )
    )
    statuses.append(
        (
            "baseline_recompute",
            run(
                [
                    py,
                    recompute,
                    "--eval-dir",
                    base_eval,
                    "--out",
                    os.path.join(out, "baseline", "recompute"),
                ],
                env,
                os.path.join(logs, "baseline_recompute.log"),
            ),
        )
    )
    statuses.append(
        (
            "delay_bus_study",
            run(
                [
                    py,
                    delay_study,
                    "--eval-dir",
                    cand_eval,
                    "--latency0-eval",
                    lat0_eval,
                    "--out",
                    os.path.join(out, args.label, "delay_bus"),
                ],
                env,
                os.path.join(logs, "delay_bus_study.log"),
            ),
        )
    )
    manifest = {
        "root": ROOT,
        "out": out,
        "target_dir": os.path.abspath(target_dir),
        "bw_rad_s": bw,
        "design_hz": bw / (2.0 * 3.141592653589793),
        "baseline_bw_rad_s": baseline_bw,
        "statuses": {name: code for name, code in statuses},
        "all_ok": all(code == 0 for _, code in statuses),
    }
    with open(os.path.join(out, "run_manifest.json"), "w", encoding="utf-8") as handle:
        json.dump(manifest, handle, indent=2)
    print(json.dumps(manifest, indent=2))
    return 0 if manifest["all_ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
