#!/usr/bin/env python3
"""常驻 K1 日常快检：真实带宽四端绑定 + 离线回归 + 0/0.5 A 多种子噪声。

在隔离副本上运行（默认不修改当前工作树）：
- 核对策略常量、参数 JSON、固件 FastLoop::new 实参、运行时夹具实际生效带宽；
- 运行 closed_loop_sil / issue01_deadtime / tests::params_disk_and_profiles /
  current_loop_noise（0 A 与 0.5 A、3 个固定种子、ddof=1 样本标准差，仅供离线验收）；
- 用可信基线测试（默认 origin/main 的原版 closed_loop_sil.rs / issue01_deadtime.rs）
  覆盖到隔离副本后，以当前候选生产 crate 重新编译实跑，防止夹具钉回旧带宽绕过；
- 严格失败：0 passed、意外 ignored、绑定不明、基线重放失败、CLI 覆盖冒充配置均非零退出。

用法：
  python tools/current_loop_check.py
  python tools/current_loop_check.py --out <dir> [--target-dir <dir>]
  python tools/current_loop_check.py --apply-bw 2700 --out <dir>
  python tools/current_loop_check.py --cli-bw 4500 --out <dir>
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

POLICY_REL = "software/algorithms/src/motor/config_policy.rs"
FIRMWARE_REL = "software/firmware/src/bin/main.rs"
PARAMS_REL = "simulation/params/wk4310h.json"
BASELINE_TESTS = (
    "software/sim-replay/tests/closed_loop_sil.rs",
    "software/sim-replay/tests/issue01_deadtime.rs",
)
IGNORED_NAMES = {".git", "target", "__pycache__", ".scratch"}

POLICY_RE = re.compile(
    r"^([ \t]*pub[ \t]+const[ \t]+CURRENT_BW_RAD_S[ \t]*:[ \t]*f32[ \t]*=[ \t]*)"
    r"([^;]+)(;)",
    re.MULTILINE,
)
JSON_FIELD_RE = re.compile(
    r'^([ \t]*"current_bw_rad_s"[ \t]*:[ \t]*)([^,\n]+)(.*)$',
    re.MULTILINE,
)
FW_CALL_RE = re.compile(r"\bFastLoop::new\s*\(")
TEST_RESULT_RE = re.compile(
    r"^test result: (?:ok|FAILED)\. (\d+) passed; (\d+) failed; "
    r"(\d+) ignored; (\d+) measured; (\d+) filtered out;",
    re.MULTILINE,
)
FAILED_TEST_RE = re.compile(r"^test (.+?) \.\.\. FAILED\s*$", re.MULTILINE)
NOISE_REPORT_RE = re.compile(r"^K1_NOISE_REPORT (\{.*\})\s*$", re.MULTILINE)
EFFECTIVE_REPORT_RE = re.compile(r"^K1_EFFECTIVE_BW (\{.*\})\s*$", re.MULTILINE)

LOCAL_PACKAGES = (
    "sim-replay",
    "algorithms",
    "foc-fast-core",
    "motor-safety",
    "contracts",
)


BASE_COMMANDS = (
    (
        "closed_loop_sil",
        [
            "cargo",
            "test",
            "--locked",
            "--offline",
            "--release",
            "-p",
            "sim-replay",
            "--test",
            "closed_loop_sil",
        ],
    ),
    (
        "issue01_deadtime",
        [
            "cargo",
            "test",
            "--locked",
            "--offline",
            "--release",
            "-p",
            "sim-replay",
            "--test",
            "issue01_deadtime",
        ],
    ),
    (
        "params_disk_and_profiles",
        [
            "cargo",
            "test",
            "--locked",
            "--offline",
            "--release",
            "-p",
            "sim-replay",
            "--test",
            "tests",
            "params_disk_and_profiles",
            "--",
            "--exact",
        ],
    ),
    (
        "current_loop_noise",
        [
            "cargo",
            "test",
            "--locked",
            "--offline",
            "--release",
            "-p",
            "sim-replay",
            "--test",
            "current_loop_noise",
            "--",
            "--nocapture",
        ],
    ),
    (
        "effective_bw_probe",
        [
            "cargo",
            "test",
            "--locked",
            "--offline",
            "--release",
            "-p",
            "sim-replay",
            "--test",
            "k1_effective_bw_probe",
            "--",
            "--nocapture",
        ],
    ),
)


def format_number(value: float) -> str:
    text = repr(float(value))
    if "e" in text or "E" in text:
        mantissa, exponent = re.split(r"[eE]", text)
        if "." not in mantissa:
            mantissa += ".0"
        return f"{mantissa}e{exponent}"
    if "." not in text:
        text += ".0"
    return text


def parse_float_literal(raw: str) -> float | None:
    text = raw.strip().replace("_", "")
    text = re.sub(r"(?:f32|f64)$", "", text).strip()
    try:
        value = float(text)
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def line_of(text: str, offset: int) -> int:
    return text.count("\n", 0, offset) + 1


def squeeze_ws(text: str) -> str:
    return re.sub(r"\s+", "", text)


def is_policy_path(path_expr: str) -> bool:
    parts = squeeze_ws(path_expr).split("::")
    if len(parts) < 2:
        return False
    return parts[-1] == "CURRENT_BW_RAD_S" and parts[-2] in {"policy", "config_policy"}


def is_direct_firmware_binding(expr: str) -> bool:
    compact = squeeze_ws(expr)
    if not re.fullmatch(r"(?:[A-Za-z_][A-Za-z0-9_]*::)+CURRENT_BW_RAD_S", compact):
        return False
    return is_policy_path(compact)


def find_balanced_args(text: str, open_index: int) -> list[tuple[str, int]] | None:
    depth = 0
    start = open_index + 1
    args: list[tuple[str, int]] = []
    index = open_index
    quote: str | None = None
    while index < len(text):
        char = text[index]
        if quote is not None:
            if char == "\\":
                index += 2
                continue
            if char == quote:
                quote = None
        elif char in "\"'":
            quote = char
        elif char in "([{":
            depth += 1
        elif char in ")]}":
            depth -= 1
            if depth == 0:
                args.append((text[start:index], start))
                return args
        elif char == "," and depth == 1:
            args.append((text[start:index], start))
            start = index + 1
        index += 1
    return None


def check_policy(isolated: Path) -> tuple[dict, list[dict]]:
    path = isolated / POLICY_REL
    evidence = {"file": POLICY_REL, "line": None, "expression": None, "value": None, "ok": False}
    errors: list[dict] = []
    if not path.is_file():
        errors.append({"code": "POLICY_CONSTANT_MISSING", "detail": f"missing {POLICY_REL}"})
        return evidence, errors
    text = path.read_text(encoding="utf-8")
    matches = list(POLICY_RE.finditer(text))
    if len(matches) != 1:
        errors.append(
            {
                "code": "POLICY_CONSTANT_MISSING",
                "detail": f"expected one CURRENT_BW_RAD_S definition, found {len(matches)}",
            }
        )
        return evidence, errors
    match = matches[0]
    raw = match.group(2).strip()
    value = parse_float_literal(raw)
    evidence.update(
        {"line": line_of(text, match.start()), "expression": raw, "value": value}
    )
    if value is None or value <= 0.0:
        errors.append(
            {
                "code": "POLICY_CONSTANT_INVALID",
                "detail": f"CURRENT_BW_RAD_S is not a finite positive literal: {raw!r}",
            }
        )
    else:
        evidence["ok"] = True
    return evidence, errors


def check_firmware(isolated: Path, policy_value: float | None) -> tuple[dict, list[dict]]:
    path = isolated / FIRMWARE_REL
    evidence = {
        "file": FIRMWARE_REL,
        "call_line": None,
        "argument_line": None,
        "expression": None,
        "expected": "policy::CURRENT_BW_RAD_S",
        "bound": False,
        "value": None,
        "ok": False,
        "call_count": 0,
    }
    errors: list[dict] = []
    if not path.is_file():
        errors.append({"code": "FIRMWARE_BINDING_MISMATCH", "detail": f"missing {FIRMWARE_REL}"})
        return evidence, errors
    text = path.read_text(encoding="utf-8")
    calls: list[dict] = []
    for match in FW_CALL_RE.finditer(text):
        prefix = text[text.rfind("\n", 0, match.start()) + 1 : match.start()]
        if "//" in prefix:
            continue
        open_paren = text.find("(", match.start())
        args = find_balanced_args(text, open_paren)
        if args is None:
            calls.append(
                {
                    "call_line": line_of(text, match.start()),
                    "argument_line": None,
                    "expression": None,
                    "bound": False,
                }
            )
            continue
        expr = args[2][0].strip() if len(args) >= 3 else ""
        arg_line = line_of(text, args[2][1]) if len(args) >= 3 else line_of(text, match.start())
        calls.append(
            {
                "call_line": line_of(text, match.start()),
                "argument_line": arg_line,
                "expression": expr,
                "bound": is_direct_firmware_binding(expr),
            }
        )
    evidence["call_count"] = len(calls)
    if not calls:
        errors.append(
            {"code": "FIRMWARE_BINDING_MISMATCH", "detail": "no FastLoop::new(...) call found"}
        )
        return evidence, errors
    first = calls[0]
    all_bound = all(call["bound"] for call in calls)
    expr = first["expression"]
    evidence.update(
        {
            "call_line": first["call_line"],
            "argument_line": first["argument_line"],
            "expression": expr,
            "bound": all_bound,
        }
    )
    if all_bound:
        evidence["value"] = policy_value
        evidence["ok"] = True
    else:
        bad = next(call for call in calls if not call["bound"])
        numeric = parse_float_literal(bad["expression"] or "")
        evidence["value"] = numeric
        errors.append(
            {
                "code": "FIRMWARE_BINDING_MISMATCH",
                "detail": (
                    "FastLoop::new bandwidth argument is not a direct binding to "
                    f"policy::CURRENT_BW_RAD_S (line {bad['call_line']}: "
                    f"{bad['expression']!r})"
                ),
            }
        )
    return evidence, errors


def check_params_json(isolated: Path, policy_value: float | None) -> tuple[dict, list[dict]]:
    path = isolated / PARAMS_REL
    evidence = {
        "file": PARAMS_REL,
        "line": None,
        "value": None,
        "policy_value": policy_value,
        "relative_diff": None,
        "ok": False,
    }
    errors: list[dict] = []
    if not path.is_file():
        errors.append(
            {"code": "PARAMS_JSON_BINDING_MISMATCH", "detail": f"missing {PARAMS_REL}"}
        )
        return evidence, errors
    text = path.read_text(encoding="utf-8")
    line = None
    field_match = JSON_FIELD_RE.search(text)
    if field_match is not None:
        line = line_of(text, field_match.start())
    try:
        data = json.loads(text)
    except json.JSONDecodeError as error:
        errors.append(
            {"code": "PARAMS_JSON_BINDING_MISMATCH", "detail": f"invalid JSON: {error}"}
        )
        return evidence, errors
    raw_value = data.get("current_bw_rad_s")
    evidence["line"] = line
    if isinstance(raw_value, bool) or not isinstance(raw_value, (int, float)):
        errors.append(
            {
                "code": "PARAMS_JSON_BINDING_MISMATCH",
                "detail": "current_bw_rad_s missing or not numeric",
            }
        )
        return evidence, errors
    json_value = float(raw_value)
    evidence["value"] = json_value
    if not math.isfinite(json_value):
        errors.append(
            {"code": "PARAMS_JSON_BINDING_MISMATCH", "detail": "current_bw_rad_s is not finite"}
        )
        return evidence, errors
    if policy_value is None or policy_value <= 0.0:
        errors.append(
            {
                "code": "PARAMS_JSON_BINDING_MISMATCH",
                "detail": "policy CURRENT_BW_RAD_S unavailable for comparison",
            }
        )
        return evidence, errors
    relative_diff = abs(json_value - policy_value) / abs(policy_value)
    evidence["relative_diff"] = relative_diff
    evidence["ok"] = relative_diff <= 1e-5
    if not evidence["ok"]:
        errors.append(
            {
                "code": "PARAMS_JSON_BINDING_MISMATCH",
                "detail": (
                    f"current_bw_rad_s={json_value} vs CURRENT_BW_RAD_S={policy_value} "
                    f"(relative diff {relative_diff:.3e} > 1e-5)"
                ),
            }
        )
    return evidence, errors


def read_toolchain_channel(isolated: Path) -> str | None:
    path = isolated / "rust-toolchain.toml"
    if not path.is_file():
        return None
    match = re.search(
        r'^[ \t]*channel[ \t]*=[ \t]*"([^"]+)"',
        path.read_text(encoding="utf-8"),
        re.MULTILINE,
    )
    return match.group(1) if match else None


def apply_bandwidth(isolated: Path, value: float) -> None:
    literal = format_number(value)
    policy_path = isolated / POLICY_REL
    policy_text = policy_path.read_text(encoding="utf-8")
    matches = list(POLICY_RE.finditer(policy_text))
    if len(matches) != 1:
        raise RuntimeError(f"cannot locate unique CURRENT_BW_RAD_S in {POLICY_REL}")
    match = matches[0]
    updated_policy = policy_text[: match.start(2)] + literal + policy_text[match.end(2) :]
    policy_path.write_text(updated_policy, encoding="utf-8", newline="\n")
    json_path = isolated / PARAMS_REL
    json_text = json_path.read_text(encoding="utf-8")
    field_matches = list(JSON_FIELD_RE.finditer(json_text))
    if len(field_matches) != 1:
        raise RuntimeError(f"cannot locate unique current_bw_rad_s in {PARAMS_REL}")
    field_match = field_matches[0]
    updated_json = json_text[: field_match.start(2)] + literal + json_text[field_match.end(2) :]
    json.loads(updated_json)
    json_path.write_text(updated_json, encoding="utf-8", newline="\n")


EFFECTIVE_PROBE_SRC = r'''//! K1 注入的运行时有效带宽探针（仅存在于隔离副本）。
use algorithms::motor::config_motor::{L_H, R_OHM};
use algorithms::motor::config_policy as policy;
use contracts::motor::config_hw as hw;
use sim_replay::{run_closed_loop, ClosedLoopConfig, SpeedMode};

#[test]
fn k1_effective_bw_probe() {
    let mut config = ClosedLoopConfig::nominal();
    let fixture_bw = config.current_bw_rad_s;
    config.ticks = 1;
    config.metrics_window_ticks = 1;
    config.speed = SpeedMode::FixedMechRpm(0.0);
    config.iq_ref_a = 0.1;
    config.id_ref_a = 0.0;
    config.iq_sine = None;
    config.gains = [1.0; 3];
    config.boot_offset_code = [hw::ADC_MIDSCALE_CODE as u16; 3];
    config.offset_amps = [0.0; 3];
    config.sigma_amps = 0.0;
    config.enable_tls = false;
    config.preloaded_calibration = false;
    config.deadtime_comp = false;
    config.deadtime_s = 200.0e-9;
    config.pwm_latency_ticks = 1;
    config.record_frames = false;
    config.record_waveform = true;
    let report = run_closed_loop(&config).expect("probe run failed");
    assert_eq!(report.trip_count, 0);
    let vq = report.waveform[0].vq_v;
    let dt = 50.0e-6;
    let expected_unit_vq = (f64::from(L_H) + f64::from(R_OHM) * dt) * 0.1;
    let effective_bw = vq / expected_unit_vq;
    let policy_bw = f64::from(policy::CURRENT_BW_RAD_S);
    println!(
        "K1_EFFECTIVE_BW {{\"policy_bw_rad_s\":{policy_bw:.6},\"fixture_bw_rad_s\":{fixture_bw:.6},\"effective_bw_rad_s\":{effective_bw:.6},\"first_vq_v\":{vq:.9}}}"
    );
    assert!(
        (fixture_bw - policy_bw).abs() <= 1.0e-4 * policy_bw,
        "fixture bandwidth {fixture_bw} != policy {policy_bw}"
    );
    assert!(
        (effective_bw - policy_bw).abs() <= 1.0e-3 * policy_bw,
        "effective controller bandwidth {effective_bw} != policy {policy_bw}"
    );
}
'''


def copy_worktree(
    repo: Path, destination: Path, out_dir: Path, target_dir: Path
) -> None:
    excluded = [path.resolve() for path in (out_dir, target_dir, destination)]

    def ignore(directory: str, names: list[str]) -> set[str]:
        ignored = {name for name in names if name in IGNORED_NAMES}
        base = Path(directory).resolve()
        for name in names:
            child = (base / name).resolve()
            if any(child == path or child in path.parents for path in excluded):
                ignored.add(name)
        return ignored

    shutil.copytree(repo, destination, ignore=ignore)


def source_fingerprint(root: Path) -> str:
    digest = hashlib.sha256()
    for path in sorted(root.rglob("*")):
        if not path.is_file():
            continue
        digest.update(path.relative_to(root).as_posix().encode("utf-8"))
        digest.update(b"\0")
        digest.update(path.read_bytes())
        digest.update(b"\0")
    return digest.hexdigest()


def read_source_stamp(path: Path) -> dict | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(data, dict) or not isinstance(data.get("sha256"), str):
        return None
    return data


def run_command(name: str, argv: list[str], cwd: Path, env: dict, log_path: Path) -> dict:
    started = time.perf_counter()
    try:
        completed = subprocess.run(
            argv,
            cwd=str(cwd),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            check=False,
        )
        rc = completed.returncode
        raw_output = completed.stdout or b""
    except OSError as error:
        rc = 127
        raw_output = f"failed to launch command: {error}\n".encode("utf-8")
    elapsed = time.perf_counter() - started
    text = raw_output.decode("utf-8", errors="replace")
    log_path.write_text(text, encoding="utf-8", newline="\n")
    summaries = TEST_RESULT_RE.findall(text)
    if summaries:
        passed = sum(int(row[0]) for row in summaries)
        failed = sum(int(row[1]) for row in summaries)
        ignored = sum(int(row[2]) for row in summaries)
        measured = sum(int(row[3]) for row in summaries)
        filtered_out = sum(int(row[4]) for row in summaries)
    else:
        passed = failed = ignored = measured = filtered_out = None
    failed_tests = FAILED_TEST_RE.findall(text)
    errors: list[str] = []
    if rc != 0:
        errors.append(f"rc={rc}")
    if not summaries or passed is None or passed == 0:
        errors.append("ZERO_EXECUTED")
    if failed not in (None, 0):
        errors.append(f"FAILED={failed}")
    if ignored not in (None, 0):
        errors.append(f"IGNORED={ignored}")
    if failed_tests:
        errors.append(f"first_failed_test={failed_tests[0]}")
    return {
        "name": name,
        "argv": argv,
        "command": subprocess.list2cmdline(argv),
        "rc": rc,
        "elapsed_s": round(elapsed, 3),
        "passed": passed,
        "failed": failed,
        "ignored": ignored,
        "measured": measured,
        "filtered_out": filtered_out,
        "failed_tests": failed_tests,
        "first_failure": failed_tests[0] if failed_tests else ("；".join(errors) or None),
        "ok": not errors,
        "errors": errors,
        "log": log_path.name,
        "log_path": str(log_path),
        "text": text,
    }


def clean_local_packages(
    name: str, target: Path, cwd: Path, env: dict, log_path: Path
) -> dict:
    """Remove only workspace release artifacts, preserving external dependency cache."""
    argv = ["cargo", "clean", "--offline", "--release", "--target-dir", str(target)]
    for package in LOCAL_PACKAGES:
        argv.extend(["-p", package])
    started = time.perf_counter()
    try:
        completed = subprocess.run(
            argv,
            cwd=str(cwd),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            check=False,
        )
        rc = completed.returncode
        raw_output = completed.stdout or b""
    except OSError as error:
        rc = 127
        raw_output = f"failed to launch cargo clean: {error}\n".encode("utf-8")
    elapsed = time.perf_counter() - started
    text = raw_output.decode("utf-8", errors="replace")
    log_path.write_text(text, encoding="utf-8", newline="\n")
    return {
        "name": name,
        "command": subprocess.list2cmdline(argv),
        "rc": rc,
        "elapsed_s": round(elapsed, 3),
        "ok": rc == 0,
        "log": log_path.name,
        "log_path": str(log_path),
    }


def extract_json(regex: re.Pattern, text: str) -> dict | None:
    matches = regex.findall(text)
    if not matches:
        return None
    try:
        return json.loads(matches[-1])
    except json.JSONDecodeError:
        return None


def baseline_ref(repo: Path, requested: str) -> tuple[str | None, str | None]:
    for ref in (requested, "origin/main", "main"):
        proc = subprocess.run(
            ["git", "-C", str(repo), "rev-parse", "--verify", f"{ref}^{{commit}}"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=False,
        )
        if proc.returncode == 0:
            return proc.stdout.decode().strip(), ref
    return None, None


def baseline_show(repo: Path, rev: str, rel_path: str) -> bytes | None:
    proc = subprocess.run(
        ["git", "-C", str(repo), "show", f"{rev}:{rel_path}"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    return proc.stdout if proc.returncode == 0 else None


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    default_repo = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", default=str(default_repo), help="worktree directory to check")
    parser.add_argument("--out", default=None, help="evidence/output directory")
    parser.add_argument(
        "--apply-bw",
        metavar="RAD_S",
        help="update isolated policy and params JSON only (never touches the repo)",
    )
    parser.add_argument(
        "--cli-bw",
        metavar="RAD_S",
        help="simulation CLI override probe; rejected if it differs from configured/effective bandwidth",
    )
    parser.add_argument("--target-dir", default=None, help="optional isolated CARGO_TARGET_DIR")
    parser.add_argument(
        "--baseline-ref",
        default="origin/main",
        help="git ref supplying trusted baseline closed_loop_sil.rs / issue01_deadtime.rs",
    )
    args = parser.parse_args(argv)
    for name in ("apply_bw", "cli_bw"):
        raw = getattr(args, name)
        if raw is not None:
            try:
                value = float(raw)
            except ValueError:
                parser.error(f"--{name.replace('_', '-')} must be a finite positive number")
            if not math.isfinite(value) or value <= 0.0:
                parser.error(f"--{name.replace('_', '-')} must be a finite positive number")
            setattr(args, name + "_value", value)
        else:
            setattr(args, name + "_value", None)
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    repo = Path(args.repo).resolve()
    out = Path(args.out).resolve() if args.out else Path(tempfile.mkdtemp(prefix="mit-motor-k1-"))
    if not repo.is_dir():
        print(f"current_loop_check: --repo is not a directory: {repo}", file=sys.stderr)
        return 2
    out.mkdir(parents=True, exist_ok=True)
    target = Path(args.target_dir).resolve() if args.target_dir else out / "_cargo_target"
    isolated = target / "_k1_isolated_copy"
    tmp = out / "_tmp"
    for stale in (isolated, tmp):
        if stale.exists():
            shutil.rmtree(stale, ignore_errors=True)
    target.mkdir(parents=True, exist_ok=True)
    try:
        try:
            copy_worktree(repo, isolated, out, target)
        except OSError as error:
            print(f"current_loop_check: copy failed: {error}", file=sys.stderr)
            return 2
        tmp.mkdir(parents=True, exist_ok=True)
        channel = read_toolchain_channel(isolated)

        binding_errors: list[dict] = []
        if args.apply_bw_value is not None:
            try:
                apply_bandwidth(isolated, args.apply_bw_value)
            except (OSError, RuntimeError, json.JSONDecodeError) as error:
                binding_errors.append({"code": "APPLY_BW_FAILED", "detail": str(error)})

        candidate_hashes = {}
        for rel_path in BASELINE_TESTS:
            path = isolated / rel_path
            candidate_hashes[rel_path] = (
                hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
            )
        (isolated / "software/sim-replay/tests/k1_effective_bw_probe.rs").write_text(
            EFFECTIVE_PROBE_SRC, encoding="utf-8", newline="\n"
        )

        policy, policy_errors = check_policy(isolated)
        policy_value = policy["value"] if policy["ok"] else None
        firmware, firmware_errors = check_firmware(isolated, policy_value)
        params, params_errors = check_params_json(isolated, policy_value)
        binding_errors.extend(policy_errors + firmware_errors + params_errors)

        env = os.environ.copy()
        env["CARGO_NET_OFFLINE"] = "true"
        env["CARGO_TERM_COLOR"] = "never"
        env["TEMP"] = str(tmp)
        env["TMP"] = str(tmp)
        env["TMPDIR"] = str(tmp)
        env["CARGO_TARGET_DIR"] = str(target)
        env.pop("RUSTUP_TOOLCHAIN", None)
        if channel:
            env["RUSTUP_TOOLCHAIN"] = channel

        source_hash = source_fingerprint(isolated)
        stamp_path = target / ".k1_source_stamp.json"
        previous_stamp = read_source_stamp(stamp_path)
        cache_hit = previous_stamp is not None and previous_stamp.get("sha256") == source_hash
        cleanup_events: list[dict] = []
        cleanup_errors: list[dict] = []
        stamp_pending = False
        if not cache_hit:
            clean_event = clean_local_packages(
                "clean_stale_local_artifacts",
                target,
                isolated,
                env,
                out / "clean_stale_local_artifacts.log",
            )
            cleanup_events.append(clean_event)
            if not clean_event["ok"]:
                cleanup_errors.append(
                    {
                        "code": "LOCAL_CLEAN_FAILED",
                        "detail": f"clean_stale_local_artifacts: rc={clean_event['rc']}",
                    }
                )
            else:
                stamp_pending = True
        source_cache = {
            "sha256": source_hash,
            "cache_hit": cache_hit,
            "previous_sha256": previous_stamp.get("sha256") if previous_stamp else None,
            "stamp_path": str(stamp_path),
            "stamp_written": False,
        }

        baseline_info = {"ref": None, "commit": None, "files": {}, "ok": False}
        rev, resolved_ref = baseline_ref(repo, args.baseline_ref)
        baseline_errors: list[dict] = []
        restore_candidates: dict[str, bytes] = {}
        if rev is None:
            baseline_errors.append(
                {
                    "code": "BASELINE_REF_MISSING",
                    "detail": f"cannot resolve baseline ref `{args.baseline_ref}` / origin/main / main",
                }
            )
        else:
            baseline_info["ref"] = resolved_ref
            baseline_info["commit"] = rev
            for rel_path in BASELINE_TESTS:
                content = baseline_show(repo, rev, rel_path)
                if content is None:
                    baseline_errors.append(
                        {
                            "code": "BASELINE_FILE_MISSING",
                            "detail": f"{rev}:{rel_path} not found",
                        }
                    )
                    baseline_info["files"][rel_path] = None
                    continue
                target_path = isolated / rel_path
                candidate_bytes = target_path.read_bytes() if target_path.is_file() else None
                overwritten = candidate_bytes != content
                if overwritten:
                    if candidate_bytes is not None:
                        restore_candidates[rel_path] = candidate_bytes
                    target_path.write_bytes(content)
                baseline_info["files"][rel_path] = {
                    "sha256": hashlib.sha256(content).hexdigest(),
                    "bytes": len(content),
                    "candidate_sha256": candidate_hashes[rel_path],
                    "overwritten": overwritten,
                    "restored": rel_path in restore_candidates,
                }
            baseline_commands: list[dict] = []
            for name, argv in BASE_COMMANDS[:2]:
                result = run_command(
                    f"{name}__trusted_baseline",
                    argv,
                    isolated,
                    env,
                    out / f"{name}__trusted_baseline.log",
                )
                result.pop("text", None)
                baseline_commands.append(result)
            baseline_info["commands"] = baseline_commands
            baseline_info["ok"] = all(item["ok"] for item in baseline_commands) and not baseline_errors
            if not baseline_info["ok"]:
                first_fail = next(
                    (
                        f"{item['name']}: {item['first_failure']}"
                        for item in baseline_commands
                        if not item["ok"]
                    ),
                    "baseline fatal",
                )
                baseline_errors.append(
                    {
                        "code": "TRUSTED_BASELINE_REPLAY_FAILED",
                        "detail": first_fail,
                    }
                )
            for rel_path, candidate_bytes in restore_candidates.items():
                target_path = isolated / rel_path
                target_path.write_bytes(candidate_bytes)
                restored_ns = time.time_ns()
                os.utime(target_path, ns=(restored_ns, restored_ns))
        baseline_info["errors"] = baseline_errors

        commands: list[dict] = []
        for name, argv in BASE_COMMANDS:
            result = run_command(name, argv, isolated, env, out / f"{name}.log")
            if name == "current_loop_noise":
                report = extract_json(NOISE_REPORT_RE, result["text"])
                result["noise_report"] = report
                if report is None:
                    result["errors"].append("NOISE_REPORT_MISSING")
                else:
                    if report.get("mode") != "offline_acceptance_only":
                        result["errors"].append("NOISE_MODE_NOT_OFFLINE_ONLY")
                    if report.get("all_ok") is not True:
                        result["errors"].append("NOISE_LIMITS_FAILED")
                    runs = report.get("runs", [])
                    modes = {run.get("mode") for run in runs}
                    if modes != {"zero_0p0a", "load_0p5a"}:
                        result["errors"].append("NOISE_MODES_INCOMPLETE")
                    for mode in ("zero_0p0a", "load_0p5a"):
                        seeds = {run.get("seed") for run in runs if run.get("mode") == mode}
                        if len(seeds) < 3:
                            result["errors"].append(f"NOISE_SEEDS_INCOMPLETE:{mode}")
                    if any(
                        run.get("points") != 8000
                        or float(run.get("duration_s", 0.0)) < 0.8 - 1e-12
                        for run in runs
                    ):
                        result["errors"].append("NOISE_WINDOW_INVALID")
                if result["errors"]:
                    result["ok"] = False
                    result["first_failure"] = result["errors"][0]
            elif name == "effective_bw_probe":
                report = extract_json(EFFECTIVE_REPORT_RE, result["text"])
                result["effective_bw_report"] = report
                if report is None:
                    result["errors"].append("EFFECTIVE_BW_REPORT_MISSING")
                else:
                    policy_bw = report.get("policy_bw_rad_s")
                    fixture_bw = report.get("fixture_bw_rad_s")
                    effective_bw = report.get("effective_bw_rad_s")
                    if policy_value is not None and policy_bw is not None:
                        if abs(float(policy_bw) - policy_value) > 1e-5 * max(policy_value, 1.0):
                            result["errors"].append("EFFECTIVE_POLICY_MISMATCH")
                    if fixture_bw is not None and policy_value is not None:
                        if abs(float(fixture_bw) - policy_value) > 1e-4 * policy_value:
                            result["errors"].append("FIXTURE_BW_MISMATCH")
                    if effective_bw is not None and policy_value is not None:
                        if abs(float(effective_bw) - policy_value) > 1e-3 * policy_value:
                            result["errors"].append("EFFECTIVE_BW_MISMATCH")
                if result["errors"]:
                    result["ok"] = False
                    result["first_failure"] = result["errors"][0]
            commands.append(result)
            result.pop("text", None)

        effective_report = None
        for result in commands:
            if result["name"] == "effective_bw_probe":
                effective_report = result.get("effective_bw_report")

        if stamp_pending and not cleanup_errors:
            stamp_path.write_text(
                json.dumps(
                    {"tool": "current_loop_check", "sha256": source_hash},
                    ensure_ascii=False,
                )
                + "\n",
                encoding="utf-8",
                newline="\n",
            )
            source_cache["stamp_written"] = True

        cli_info = {
            "provided_rad_s": args.cli_bw_value,
            "matches_configured": None,
            "accepted": True,
        }
        cli_errors: list[dict] = []
        if args.cli_bw_value is not None:
            configured = policy_value if policy_value is not None else -1.0
            matches = (
                policy_value is not None
                and abs(args.cli_bw_value - policy_value) <= 1e-5 * max(policy_value, 1.0)
            )
            if effective_report and effective_report.get("effective_bw_rad_s") is not None:
                effective = float(effective_report["effective_bw_rad_s"])
                matches = matches and abs(args.cli_bw_value - effective) <= 1e-3 * max(
                    configured, 1.0
                )
            cli_info["matches_configured"] = bool(matches)
            cli_info["accepted"] = bool(matches)
            if not matches:
                cli_errors.append(
                    {
                        "code": "CLI_BW_OVERRIDE_MISMATCH",
                        "detail": (
                            f"--cli-bw {args.cli_bw_value} differs from configured {configured}; "
                            "a simulation CLI override cannot substitute for a bound production change"
                        ),
                    }
                )

        all_errors = binding_errors + cleanup_errors + baseline_errors + cli_errors
        for result in commands:
            if not result["ok"]:
                all_errors.append(
                    {
                        "code": f"COMMAND_FAILED:{result['name']}",
                        "detail": result["first_failure"] or f"rc={result['rc']}",
                    }
                )
        binding_valid = (
            policy["ok"]
            and firmware["ok"]
            and params["ok"]
            and any(
                result["name"] == "effective_bw_probe" and result["ok"] for result in commands
            )
            and not binding_errors
        )
        all_commands_passed = all(result["ok"] for result in commands)
        overall_rc = (
            0
            if binding_valid
            and all_commands_passed
            and baseline_info["ok"]
            and not cleanup_errors
            and not cli_errors
            else 1
        )
        summary = {
            "tool": "current_loop_check",
            "schema_version": 2,
            "repo": str(repo),
            "output_dir": str(out),
            "isolated_copy": str(isolated),
            "target_dir": str(target),
            "applied_bw_rad_s": args.apply_bw_value,
            "configured_bw_rad_s": policy_value,
            "toolchain": {"channel": channel, "source": "rust-toolchain.toml"},
            "binding": {
                "valid": binding_valid,
                "policy": policy,
                "firmware": firmware,
                "params_json": params,
                "runtime_effective_bw": effective_report,
            },
            "binding_errors": binding_errors,
            "source_cache": source_cache,
            "cleanup_events": cleanup_events,
            "cleanup_errors": cleanup_errors,
            "cli_bw": cli_info,
            "cli_errors": cli_errors,
            "commands": commands,
            "trusted_baseline_replay": baseline_info,
            "all_commands_passed": all_commands_passed,
            "overall_rc": overall_rc,
            "first_failure": all_errors[0]["detail"] if all_errors else None,
            "errors": all_errors,
        }
        summary_path = out / "current_loop_check_summary.json"
        summary_path.write_text(
            json.dumps(summary, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
            newline="\n",
        )
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return overall_rc
    finally:
        for cleanup in (isolated, tmp):
            if cleanup.exists():
                shutil.rmtree(cleanup, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
