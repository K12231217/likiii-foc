# WK4310H 首上电顺序清单

> 适用：STM32G474RBT6 + MP6540HA + MT6701（14 bit、CRC-6）+ WK4310H。
> 前提：仅在限流直流稳压电源（KA3005P，建议 24.0 V / 0.5 A 限流）下操作；电机轴自由、无机械干涉、可随时切断母线。严禁在桥使能或 MOE=1 时写 Flash。

## 全局红线

- 上电前确认功率板 3V3/5V 无短路、`nFAULT` 上拉正常；首次上电全程电源限流 0.5 A，若电源进入 CC 或母线跌出 7.0–27.0 V 窗口立即断电。
- 本板通过 `COMP6 + DAC4_CH2 -> TIM1 Break`（`BKE=true`、`SYSCFG_CFGR2` 锁）提供硬件异步过压关桥，软件 OVP/ISR 为次级保护；出现异味、冒烟、异常温升、持续过流、`nFAULT` 拉低、编码器 CRC 连续错误、`isr_overruns > 0` 时立即物理断电并记录。
- 旧 `hil-open-loop` 固件实测参数是 6.2 V / 78.125 Hz 电频率（按 C2208 台架配置），对 WK4310H 在 24 V 下估算电流约 1.1 A，超过额定 0.9 A 与 0.5 A 限流；**不得直接用于 WK4310H 首上电**。
- 默认固件已在 20 kHz `run_fast_step` 路径接入死区补偿（`apply_deadtime_comp`），仅当 `FastLoop` 已应用有效标定（`calibration_generation != 0`）时生效；未标定或标定无效时原样透传零改动。补偿死区取 `DEADTIME_COMP_EFF_NS = 55.0 ns`（首轮 24 V 裸定子实测残余 `+30.6 mV ≈ 55 ns`），硬件 TIM1 DTG 仍为只读 `PWM_DEADTIME_NS = 200 ns`；零区 `|i| < 0.02 A` 采用线性斜坡归零以消除单边 d 轴偏置；送入死区补偿前先去除三相共模零序，使其与 Clarke 零序口径一致。`CURRENT_BW_RAD_S` 保持 `2700 rad/s`（`3400 rad/s` 未通过 `closed_loop_sil` 基线门禁）；裸定子开桥复测数据见 Round 3 存档，整机带转子旋转/锁轴终验待装机后执行。
- 工具：`cargo xtask flash` / `rtt` / `size` / `verify`；无硬件自检 `python tools/can_host.py --self-test`；CANable2 走 `slcan`，Classic CAN 1 Mbit/s，节点地址 1（`--interface slcan --channel <端口> --bitrate 1000000`）。

## 1. 离线检查相阻/相感与绝缘

1. 完全断电，拆下电机三相线；用 LCR 表（1 kHz 档或等效）测三相两两 U-V、V-W、W-U 的电阻与电感，并测每相对机壳绝缘。
2. 手动转轴确认无扫膛、无异响、转动顺滑。

**通过判据**
- 三对相间电阻均 `10.32 Ω ±5 %`（对应星形每相 `5.16 Ω`），三相最大/最小差 ≤5 %。
- 三对相间电感均 `4.76 mH ±10 %`（对应每相 `2.38 mH`），三相最大/最小差 ≤10 %；记录 LCR 频率与引线补偿。
- 相-机壳绝缘 ≥10 MΩ；无开路、无短路、无扫膛。

**中止红线**：任意一对开路/短路、电阻或电感超差、三相偏差超限、绝缘不合格、转轴卡滞或扫膛 ⇒ 停止，不得上电。

## 2. 限流上电并核对 MT6701 读数/CRC 与转向

1. 接上驱动板与电机三相线，但不接负载；KA3005P 设为 `24.0 V / 0.5 A`，先关闭输出。
2. 烧录默认安全关断固件（`cargo xtask flash`，不启用任何 `hil-*` 特性并接 RTT）。打开电源，确认电源处于 CV、母线电流 <0.1 A。
3. 核对 RTT 启动自检快照：`clock=ok`、`pwm=ok ... moe=false aoe=false bke=true off=true nfault=false n_sleep=true`（`nfault=false` 表示 nFAULT 引脚高/无故障，`n_sleep=true` 表示驱动已唤醒但桥关闭；若出现 `nfault=true` 或 `n_sleep=false` 立即断电检查）、`adc0` 与 `adc0_health` 正常（`p2048=0`、`spread≤6`）、`comp6 ... syscfg_lock=true bif=false`、`vbus` 与电源设定差 ≤1.5 V。
4. 保持桥关断，手动缓慢正转/反转转轴；通过 `python tools/can_host.py --interface slcan --channel <端口> --bitrate 1000000 monitor --rate-hz 100 --csv enc_manual.csv` 持续观察 CAN 反馈 `theta_e` 随转向单调增减、过 0/2π 连续且 `vel_rad_s` 同向，确认 `crc_err=0`、无 `MagWarn`/`MagLock`/`Jump`/零帧锁存（默认固件 `monitor` 任务仅在启动约 1 s 后输出一次 RTT 快照，RTT 仅用于核对启动自检）。需要自动开环核对时，只使用 `hil-enc-align` 的 0.25 A 小电流受控对齐流程（见步骤 3），不得使用旧 `hil-open-loop` 带 WK4310H 旋转。

**通过判据**
- 电源全程 CV；`vbus` 误差 ≤1.5 V；无 UVLO/OVP、无 `comp6 bif`。
- 连续 ≥500 帧 CAN 反馈有效且 `crc_err=0`，无 `MagWarn`/`MagLock`/`Jump`/零帧锁存；`theta_e` 手动正反转方向单调、过零连续。
- `trips=0`、`adc_errors=0`、`isr_overruns=0`；驱动与电机无异常温升。

**中止红线**：电源进入 CC 或母线跌落、母线越 7.0–27.0 V、`nFAULT` 拉低、编码器 CRC/跳变/锁存、`comp6 bif=true`、板卡/驱动异常发热或异味、`isr_overruns>0` ⇒ 立即断电。

## 3. 电零点对齐、方向/极对数（14）校验与写盘复读

1. 在 `software/firmware` 目录编译一次性 bring-up 构型：`cd software/firmware && cargo build --release --locked --features hil-enc-align`，烧录产物 `software/firmware/target/thumbv7em-none-eabihf/release/main` 并接 RTT。电源保持 `24.0 V / 0.5 A`，电机轴自由。
   - 注：`hil-enc-align` 构型会有意忽略旧 A/B 槽的启用零偏冲突，以便首次对齐重标；仍受采样健康、母线限流与安全联锁门控，仅用于一次性对齐写盘，不得用于常规运行。
2. 运行对齐流程：小电流 d 轴吸合（`I_ALIGN = 0.25 A`）→ 稳定 100 ms 窗口（阈值 4 个 MT6701 计数）→ 一个电周期慢扫（2 s，机械约转 25.7°）→ 回零并复测稳定性。
3. 观察 RTT 的 `enc_align ok=1 ...` 及写盘日志；成功后断电重启，烧录默认固件并确认启动日志 `boot_calib loaded=true`。

**通过判据**
- 方向/极对数：`|p_est - 14| <= 0.25`（机械行程 `0.4488 rad` 的约 ±1.8 %），4 个分段增量方向一致；`enc_dir` 为 +1 或 -1。
- 稳定性：吸合稳定窗内原始机械角变化 ≤4 计数；回零后与起始零点差 ≤4 计数。
- 过程电流受控（约 0.25 A d 轴、q 轴为 0，峰值不超过 0.30 A 保护上限），无 trip、无编码器 CRC 错误。
- 写盘前 `MOE=0`/桥关断；写盘后 64 B 回读逐字节一致且 CRC/字段校验通过；另一 A/B 槽保持完整；重启后默认固件加载记录并允许后续 Run。

**中止红线**：转子不转、反转、滑动超容差、分段方向不一致、电流超限、电源 CC、母线越限、`nFAULT` 低、编码器 CRC/锁存、Flash 写超时或回读 Verify 失败、`isr_overruns>0` ⇒ 立即 coast/断电，**不得进入闭环**；检查相线、磁铁与极对数后重试。

## 4. 零电流闭环（`i_d=0, i_q=0`）稳态噪声与手感/温度

1. 使用已通过步骤 3 且重启确认加载默认固件；KA3005P 保持 `24.0 V / 0.5 A`，电机轴自由。
2. 先运行 CAN 监控，再显式确认下发零目标 Run 30 s，结束后发 Standby：
   - `python tools/can_host.py --interface slcan --channel <端口> --bitrate 1000000 monitor --csv zero_run.csv`
   - `python tools/can_host.py --interface slcan --channel <端口> --bitrate 1000000 cmd run --confirm-run --id-ma 0 --iq-ma 0 --duration 30`
3. 同步查看 RTT `current ...`、`enc_io`、`zero_chk`；运行 30 s 后触摸电机壳、驱动与板卡温度，并手动感受轴力矩。

**通过判据**
- 全程无 trip/故障；`isr_overruns=0`、`adc_errors=0`、`crc_err=0`、`isr_max < 4250`（25 µs 周期预算）。
- `iq` 均值与噪声在零目标基线附近（约 ≤0.05 A 量级，无持续单向力矩）；`theta_e` 静止或仅量化抖动，轴无爬行/周期性大幅摆动。
- 手感基本自由、无高频啸叫或明显振动；运行 30 s 后电机、驱动与板卡可安全手触（建议相对室温上升 <15 °C）。

**中止红线**：任一 trip/故障、`nFAULT` 低、稳态母线电流 >0.2 A、轴持续单向转动或明显抖动、快速温升/烫手/异味、编码器 CRC 错、`isr_overruns>0` ⇒ 立即 Standby/断电，不得进入阶跃。

## 5. 小电流阶跃验证极性与动态响应

1. 保持 `24.0 V / 0.5 A` 限流与轴自由，使用 `tools/can_host.py step` 分别执行正、负小电流阶跃并保存 CSV：
   - `python tools/can_host.py --interface slcan --channel <端口> --bitrate 1000000 step --confirm-run --iq-ma 200 --pre-ms 100 --hold-ms 300 --post-ms 200 --rate-hz 100 --csv step_pos.csv`
   - 同命令改 `--iq-ma -200` 执行负向阶跃。
2. 检查 `iq_a` 跟踪、`theta_e`/`vel_rad_s` 方向与回零后电流。

**通过判据**
- 正阶跃：`iq` 稳定在约 `+0.20 A`（±10–15 %，峰值不超过 0.4 A），电角度与速度沿正向平滑增加；负阶跃对称反向；回零后电流回到零附近。
- 无超调振荡、无反向冲击、无 trip、无 CRC 错、`isr_overruns=0`、电源保持 CV、无明显温升。

**中止红线**：正负阶跃方向相反、转矩冲击、电流超 0.4 A 或电源 CC/压降、任何 trip/`nFAULT`、编码器 CRC/锁存、`isr_overruns>0`、异响/过热 ⇒ 立即断电并返回步骤 3 复查对齐与相序。

## 6. 旋转在线 TLS 标定晋升与死区补偿验证

1. 在步骤 4/5 通过后，以安全小电流（≤0.3 A 阶跃或按台架条件缓慢来回旋转）运行，保持 `24.0 V / 0.5 A` 限流，观察 RTT `current ... calib_steps=... promo=...` 与 `calib_dropped`，CAN 记录反馈 CSV。
2. 确认 TLS 在线晋升：`promo` 从 0 增至 >0、`calib_steps` 正常累积、`calib_dropped=0`。
3. 默认固件不会自动把 TLS 新增益写 Flash（`calib_persist` 仅在 `hil-calib-rww` 构型触发）；需要保留增益时，按受控断桥写盘流程单独执行并在重启后核对记录仍包含有效编码器对齐字段。
4. 死区补偿：默认固件在 20 kHz `run_fast_step` 调用 `apply_deadtime_comp`（仅 `FastLoop` 已应用有效标定时使能，输出再夹回 `D_MAX`）；实板效果仍以离线消融与台架回执为准，缺硬件回执前不得宣称硬件有效。

**通过判据**
- 旋转期间至少 1 次 TLS 晋升（`promo > 0`），`calib_steps` 持续增加，`calib_dropped=0`；`trips=0`、`crc_err=0`、`isr_overruns=0`、`isr_max < 4250`；电源 CV、温度正常。
- 若执行了增益持久化：`calib_persist wrote=1 fault=0`，回读一致，重启后 `boot_calib loaded=true` 且编码器对齐字段未被清零。
- 死区补偿已接入默认固件调用链；24 V 裸定子开桥复测见 Round 3 证据，整机带转子旋转/锁轴终验待装机后执行；报告中保留该证据缺口。

**中止红线**：晋升过程出现 trip/过流/过压/欠压/`nFAULT`、编码器丢失或 CRC 错、`isr_overruns>0`、异常温升、电源 CC、写盘时桥未关或回读不一致 ⇒ 立即停止并断电。
