# Issue 01：低速相电流死区畸变验收记录

## 结论

在固定低速稳态离线工况下，启用标定收敛后的死区补偿可显著降低低速电流观察点的死区谐波：硬件死区 200 ns 时含 `iq_h6` 六次项的组合指标 `combined`（区别于仅相电流 5/7 次的 `phase_combined`）从 0.002627 A 降至 0.000322 A（-87.7%），历史仿真死区 500 ns 时从 0.006279 A 降至 0.001107 A（-82.4%）。补偿关闭、未收敛门控、输出限幅与安全约束均保持原行为。

基线 `d7c1d31db6f8b5478b5312d4dba7838c242eadb6` 已包含标定门控死区补偿实现（`software/foc-fast-core/src/motor/chain_svpwm.rs` 的 `apply_deadtime_comp`，经 `software/sim-replay/src/lib.rs` 的 `step_with_deadtime` 接入闭环 SIL）；本次新增固定低速验收测试与证据，未修改生产控制路径、死区硬件配置、保护阈值或 ISR 边界。本文原始结论仅限 `sim-replay` 主机离线闭环 SIL；后续生产候选已在 `software/firmware/src/bin/main.rs` 的 `run_fast_step` 调用 `apply_deadtime_comp`（`FastLoop` 已应用有效标定门控），硬件有效性仍缺实板回执。

## 固定工况与测量窗口

| 项 | 固定值 |
| --- | --- |
| 机械转速 | 30 rpm（14 对极，等效电频率 7 Hz） |
| 电流目标 | `id_ref = 0 A`，`iq_ref = 0.9 A` |
| 逆变器死区 | 主条件 200 ns（`config_hw::PWM_DEADTIME_NS`）；敏感性对照 500 ns |
| 母线 / PWM | 24 V / 20 kHz，`D_MAX = 0.8` |
| 标定状态 | `preloaded_calibration = true`（发布 generation 1 有效标定，补偿门控打开） |
| TLS | 关闭；本测试隔离死区补偿本体，低转速 TLS 欠激励行为由现有 `low_speed_pe_starvation_yields_no_promotion_and_no_trip` 覆盖 |
| 电流环与采样 | 默认 `ClosedLoopConfig::nominal()` 参数（`gains = [1.03, 0.975, 1.0]`、默认噪声与种子） |
| 运行长度 | 40,000 拍 = 2.0 s |
| 测量窗口 | 最后 20,000 拍 = 1.0 s = 7 Hz 下 7 个完整电周期（30 rpm × 14 极对 / 60 = 7 Hz；1.0 s × 7 Hz = 7） |

## 相电流观察点前后数值

单位：A（峰值谐波幅值）。`phase_h5` / `phase_h7` 为 A 相相电流的 5/7 次谐波，`iq_h6` 为 q 轴 6 次谐波；`combined` 是含 `iq_h6` 六次项的组合指标（`combined = iq_h6 + phase_h5 + phase_h7`），`phase_combined` 是仅相电流 5/7 次的合计指标（`phase_combined = phase_h5 + phase_h7`）。

| 死区 | 状态 | `iq_h6` | `phase_h5` | `phase_h7` | `combined` | `phase_combined` | `iq_rms_error` | `duty_peak` | 相对未补偿降低 |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 200 ns | 未补偿 | 0.000429 | 0.001324 | 0.000874 | 0.002627 | 0.002198 | 0.010745 | 0.693649 | — |
| 200 ns | 补偿 | 0.000091 | 0.000174 | 0.000058 | 0.000322 | 0.000231 | 0.010740 | 0.693649 | 87.7% |
| 500 ns | 未补偿 | 0.001020 | 0.003077 | 0.002182 | 0.006279 | 0.005259 | 0.011999 | 0.702820 | — |
| 500 ns | 补偿 | 0.000127 | 0.000522 | 0.000458 | 0.001107 | 0.000980 | 0.011977 | 0.702469 | 82.4% |

每一相谐波与组合指标均满足验收断言：含 `iq_h6` 六次项的组合指标 `combined` 与仅相电流 5/7 次的 `phase_combined` 均降至未补偿的 35% 以下，单项 `iq_h6`、`phase_h5`、`phase_h7` 降至未补偿的 50% 以下。

## 限幅、安全与关闭补偿行为

- 上述固定工况下 `trip_count = 0`、`rail_clip_ticks = 0`、`hw_window_violation_ticks = 0`、`duty_peak <= D_MAX`。
- 饱和边界工况（30 rpm、`iq_ref = 1.9 A`、200 ns、4,000 拍）：补偿开/关均触发电压圆限幅（`saturated_ticks > 0`），输出占空比仍满足 `duty_peak <= D_MAX + 2/32768`，`trip_count = 0`、`hw_window_violation_ticks = 0`、`rail_clip_ticks = 0`。
- 关闭补偿时 `deadtime_comp = false` 的波形与是否预载标定无关（整段波形逐点相等）。
- 未收敛门控：无预载标定且 `deadtime_comp = true` 时，补偿不激活，整段波形与 `deadtime_comp = false` 逐点相等；现有 `deadtime_gate_holds_until_calibration_converges` 单元测试继续通过。
- 输出限幅由 `ClampedModulation::new_clamped` 在补偿后重新夹紧到 `D_MAX` 边界；补偿不绕过电流环电压圆与安全监督器。

## 适用范围与未验证项

- 结论限于主机离线闭环 SIL（非 HIL、非实板电流波形），不替代实板死区与采样时序验证；本文原始结论仅限 `sim-replay` 主机离线闭环 SIL；后续生产候选已在 `software/firmware/src/bin/main.rs` 的 `run_fast_step` 调用 `apply_deadtime_comp`（`FastLoop` 已应用有效标定门控），硬件有效性仍缺实板回执。
- 适用于低速稳态、线性调制区（未深度饱和）且标定已收敛的工况；深度饱和时补偿只保证限幅与安全约束，不宣称降低畸变。
- 30 rpm 冷启动且仅依赖 TLS 时，低转速欠激励不会发布标定，补偿按现有门控保持关闭；需要启动时有效标定（如已存 A/B 槽标定）后才激活。
- 500 ns 为仿真名义/历史工况，200 ns 为现行硬件对齐值；两者均在相同固定窗口下对照。

## 复验命令

```text
CARGO_NET_OFFLINE=true CARGO_TARGET_DIR=<独立构建目录> cargo test -p sim-replay --test issue01_deadtime --offline -- --nocapture
TIER_BASE=d7c1d31db6f8b5478b5312d4dba7838c242eadb6 CARGO_NET_OFFLINE=true CARGO_TARGET_DIR=<独立构建目录> cargo xtask verify
```

复验测试位于 [issue01_deadtime.rs](../../software/sim-replay/tests/issue01_deadtime.rs)，随 `cargo xtask verify` 的 `cargo xtask test` 阶段自动执行。本次原始命令、失败记录、最终验证日志与临时证据保存在本地未跟踪目录 `.scratch/issue01/`（不入库）。
