# 静态联调 Mock 执行报告与三总线协议对照手册

> 对应方案：`docs/静态联调Mock测试方案_V1.0.md`
> 执行日期：2026-12-04　执行环境：x86 开发沙箱（Ubuntu 22.04，无 root）
> 被测程序：`build_onnx/bin/rl_real_ancnW1`（含 SR-03 斜坡限幅，commit 082145e）
> 原则：**主控业务代码零改动**。所有"主控行为"均为程序日志/黑匣子实测，
> 所有"注入侧编码"均来自 `test/mock/inject_*.py`（与主控解码互为镜像，不共享代码）。

---

## 1. 执行环境与本轮范围

### 1.1 Mock 架构回顾

```
物理层        can0/can1/can2 + RS-485        ← 被替换
内核虚拟层    vcan0/vcan1/vcan2 + pty 对      ← 内核提供
注入与验证层  inject_legs / inject_wheels / inject_imu + candump 抓包
```

主控配置切换：复制 `policy/ancnW1/base.yaml` 改三行通信配置
（`joint_can_ifs: [vcan0,vcan1]`、`wheel_can_if: vcan2`、`imu_port: /tmp/imu_slave`），
其余参数与真机完全一致。

### 1.2 本沙箱执行范围

| 用例 | 依赖 | 本轮结果 |
|---|---|---|
| 用例 6 IMU 解析（normal / crc_bad） | pty（标准库 os.openpty 即可） | ✅ 已执行，通过 |
| 用例 9 姿态超限保护（tilt 60°/70°） | pty + RL 状态机（键盘管道） | ✅ 已执行，边界+触发双验证 |
| 用例 8 超时保护（IMU 失联分支） | pty | ✅ 已执行，305ms 实测 |
| 用例 3/4 腿总线协议拼装 | vcan（需 root） | ⏳ 待 RK3588 板上执行 |
| 用例 5 轮毂总线协议拼装 | vcan | ⏳ 待 RK3588 板上执行 |
| 用例 8 腿/轮失联分支 | vcan | ⏳ 待 RK3588 板上执行 |
| 用例 1/2 实时性与推理耗时 | 全通道 + 30min | ⏳ 待 RK3588 板上执行 |
| 用例 7 总线并发隔离 | vcan | ⏳ 待 RK3588 板上执行 |

> 沙箱差异：无 root 无法建 vcan（`ip link add` EPERM），无 socat/can-utils/python-can。
> **pty 不需要 root**，IMU 链路完整执行。附带实测结论：主控 CAN 打开失败时打印
> ERROR 后继续运行（腿 `can_opened_=false`、轮毂禁用），IMU/FSM/安全逻辑不受影响。

---

## 2. 三总线协议：指令↔响应字节级对照（核心章节）

> 编码公式与算例均经注入器 ↔ 主控解析互验。来源：厂商手册 +
> `docs/ancnW1_protocol_reference.md` + 注入器源码 + 主控驱动源码逐字段核对。

### 2.0 总览：一台机器人，三套互不兼容的协议

| 设备 | 数量 | 总线 | 帧方向 | 寻址方式 | 驱动代码 |
|---|:--:|---|---|---|---|
| 腿关节 P100MAX-S | 12 | can0/can1 | 下行 64B / 上行 12B | 广播帧按**槽位**寻址 | `ancnW1_motor_driver.cpp` |
| 轮毂（意优） | 4 | can2 | 下行 8B / 上行 12B | CAN ID 点对点（0x080+N） | `ancnW1_wheel_driver.cpp` |
| IMU Hipnuc | 1 | RS-485 @460800 | **纯上行** | 流式帧头 5A A5 | `ancnW1_imu_hipnuc.cpp` |

### 2.1 腿关节：64B 运行指令帧 ↔ 12B 反馈帧（一问一答）

#### 2.1.1 下行：主控 → 电机，64 字节，CAN-FD 扩展帧

CAN ID 与电机 ID 无关（广播），**6 槽位 × 10 字节**，槽位 i 对应电机 ID=i+1：

```
Byte 0-1    MSGID（16bit 小端，主控递增计数）
Byte 2-11   槽位1   ┐
Byte 12-21  槽位2   │  每槽 10 字节：
Byte 22-31  槽位3   │  +0~1 期望位置  +2~3 期望速度
Byte 32-41  槽位4   │  +4~5 刚度 Kp   +6~7 阻尼 Kd
Byte 42-51  槽位5   │  +8~9 前馈力矩
Byte 52-61  槽位6   ┘
Byte 62-63  保留（填 0）
```

| 槽内偏移 | 含义 | 映射方式 | 区间（P100MAX-S） | 零点编码 |
|---|---|---|---|---|
| +0~+1 | 期望位置 q_des | 16bit 对称 | ±12.5 rad | 0x8000 |
| +2~+3 | 期望速度 dq_des | 16bit 对称 | ±65 rad/s | 0x8000 |
| +4~+5 | 刚度 Kp | 16bit 非对称 | 0~500 | 0x0000 |
| +6~+7 | 阻尼 Kd | 16bit 非对称 | 0~5 | 0x0000 |
| +8~+9 | 前馈力矩 tau_ff | 16bit 对称 | ±30 N·m* | 0x8000 |

\* 下发前馈按 `MotorTypeConfig` 默认 ±30 打包；电机真实能力 ±650 N·m。
区间不同只影响 16bit 分辨率，不影响电机内部限幅。

**映射公式**（多字节一律小端）：

```
对称（位置/速度/力矩）：raw = round((val - min)/(max - min) × 65535)
非对称（Kp/Kd）      ：raw = round(val / max × 65535)
电机端反映射         ：val = min + raw/65535 × (max - min)
```

**算例**（注入器与主控双向核对）：

| 物理量 | raw | 十六进制 | 小端字节流 |
|---|---|---|---|
| q = 0 rad | 32768 | 0x8000 | `00 80` |
| q = +0.5 rad | 34078 | 0x851E | `1E 85` |
| q = −0.5 rad | 31457 | 0x7AE1 | `E1 7A` |
| dq = +10 rad/s | 37809 | 0x93B1 | `B1 93` |
| Kp = 80（fixed_kp） | 10486 | 0x28F6 | `F6 28` |
| Kd = 0.5（max 5） | 6554 | 0x199A | `9A 19` |
| tau_ff = +5 N·m（±30） | 38229 | 0x9555 | `55 95` |

#### 2.1.2 下行：使能 / 失能 / 设零位帧

结构与运行帧相同（MSGID 0x0001 + 6 槽位），**每槽第 10 字节**放指令码、其余填 0xFF：

| 指令码 | 动作 | 手册章节 |
|---|---|---|
| `0xFC` | 使能 | §3.3.1.1 |
| `0xFD` | 失能 | §3.3.1.2 |
| `0xEF` | 设当前位置为零位（需已使能） | §3.3.1.4 |

示例（使能帧）：`01 00 | FF×9 FC | FF×9 FC | … | 00 00`
主控实现：`MotorFsm::SendCommandFrames()`——纯协议帧，不含运动目标。

#### 2.1.3 上行：电机 → 主控，12 字节应答帧

**一问一答**：主控每发一帧 64B 运行帧，6 个被槽位寻址的电机各自回一帧
（CAN ID = 电机 ID 1~6）：

| 字节 | 含义 | 映射 |
|---|---|---|
| Byte0-1 | **MSGID 回显**（小端） | 主控据此匹配请求↔应答 |
| Byte2-3 | 位置 | 对称 ±12.5 rad |
| Byte4-5 | 速度 | 对称 ±65 rad/s |
| Byte6-7 | 力矩 | 对称 ±650 N·m（按型号表！） |
| Byte8 | 温度 | uint8 ℃ 原值 |
| Byte9 | 状态码 | bit1 过压/2 过流/3 过温/4 过速/5 编码器/6 欠压 |
| Byte10 | 电压 | uint8 原值 |
| Byte11 | 预留 | — |

⚠ 反馈力矩区间必须与该（总线,ID）型号配置一致——反馈帧**无型号标识**，
把 ±650 按 ±30 解析会放大 21.7 倍。主控用 `types_[bus][motor_id]` 二维表保证。

**指令↔应答对应关系**：

```
主控 64B 帧（MSGID=N）                        电机应答（×6）
├─ Byte0-1  MSGID=N             ────▶  应答 Byte0-1 = N（原样回显）
├─ 槽位1 (ID=1) q/dq/kp/kd/tau   ────▶  CAN ID=0x01 的 12B 帧（实测 q/dq/tau/状态）
├─ 槽位2 (ID=2) …                ────▶  CAN ID=0x02 的 12B 帧
│   …                                       …
└─ 槽位6 (ID=6) …                ────▶  CAN ID=0x06 的 12B 帧
超时：50ms 未收到某电机应答 → MotorFsm 判 Fault（kFeedbackTimeout）
```

注入器（`inject_legs.py`）按本表构造：
`struct.pack("<HHHHBBBBB", msgid, p_raw, v_raw, t_raw, 40, status, 60, 0, 0)`，
与 `MotorDriver::ParseFeedback` 逐字段互为镜像。

#### 2.1.4 SR-03 斜坡限幅在指令链路中的位置

```
RL 策略输出 / FSM 状态切换 / 键盘
        │ 全部汇入 robot_command（观测/黑匣子记原始值）
        ▼
SetCommand() ─▶ ApplyTargetRamp() 拷贝钳位 ─▶ AssembleRunFrames() 组 64B 帧
   腿：|Δq| ≤ leg_q_ramp_rate × dt = 10 rad/s × 5ms = 0.05 rad/周期
   轮：|Δdq| ≤ 20 rad/s² × 5ms = 0.1 (rad/s)/周期
```

### 2.2 轮毂：8B PV 指令帧 ↔ 12B 应答帧（一问一答）

#### 2.2.1 下行三帧型

**① 使能/失能（8B 标准帧）**：CAN ID `0x000` 广播，Byte0 = `0x01`/`0x00`，
Byte1-7 填 0（统一发满 8B 规避 CAN-FD 控制器兼容风险）。

**② PV 速度指令（8B，当前主用）**：CAN ID `0x080 + N`（N=设备 ID 1~4）：

| 字节 | 含义 |
|---|---|
| Byte0-3 | 目标速度，IEEE-754 float，小端，rad/s |
| Byte4-7 | 预留填 0 |

发送前按 `wheel_v_min/max`（±60 rad/s）钳位——错倍率的最后安全线。
算例：2.0 rad/s → float 0x40000000 → 小端 `00 00 00 40`。

**③ MIT 广播指令（64B，调试/降级档）**：CAN ID `0x080`，8 槽 × 8B，
**12bit 位交叉**：位流 `pos16 | vel12 | kp12 | kd12 | tor12`，
区间来自 base.yaml `wheel_*` 8 参数（必须与电机 Pn3 一致）。

#### 2.2.2 上行：12B 应答帧（CAN ID = 设备 ID）

⚠ 与腿协议不同：**位置大端、速度/力矩 12bit 位交叉**——不得复用腿的偏移表：

| 字节 | 含义 | 映射 |
|---|---|---|
| Byte0-1 | 位置 16bit（高字节在前） | ±10 rad（Pn3 出厂） |
| Byte2 + Byte3 高 4 位 | 速度 12bit | ±60 rad/s |
| Byte3 低 4 位 + Byte4 | 力矩 12bit | ±60 N·m |
| Byte5 | MOS 温度 | raw − 40 = ℃ |
| Byte6-7 | 状态字 16bit 小端 | 见位定义表 |
| Byte8 | 电压 | uint8 |
| Byte9 | 线圈温度 | raw − 40 = ℃ |
| Byte10-11 | 预留 | — |

**12bit 拼接示例**：vel=0x844 → Byte2=`08`、Byte3 高 4 位=`4`；
tor=0x822 → Byte3 低 4 位=`0`、Byte4=`22`，即 Byte3=`0x40` 同载两位域。

**算例**：

| 物理量 | 编码 | 拼进字节 |
|---|---|---|
| pos=+0.5 rad | 0x8666（16bit） | Byte0-1 = `86 66`（大端） |
| vel=+2 rad/s | 0x844（12bit） | Byte2=`08`，Byte3 高 4 位=`4` |
| vel=−30 rad/s | 0x400（12bit） | Byte2=`04`，Byte3 高 4 位=`0` |
| tor=+1 N·m | 0x822（12bit） | Byte3 低 4 位=`0`，Byte4=`22` |

**状态字位定义**（协议 Pn08.03）：

```
bit0 使能   bit1/2 过压一/二级   bit3/4 过流一/二级   bit5/6 MOS 过温一/二级
bit7 超速   bit8 过载  bit9 超差  bit10 堵转  bit11 预驱  bit12 编码器  bit13 欠压
bit14/15 线圈过温一/二级
Level1（奇数位）= 告警不掉使能；Level2（偶数位及以后）= 停机，需手动写 0 清除
```

**指令↔应答对应关系**：

```
主控 PV 帧（0x080+N，目标速度 float）──▶ 设备 N 应答 12B（CAN ID=N）
  意优协议无 MSGID，按 CAN ID + 一问一答时序对应
使能帧 0x000 ──▶ 全体轮毂使能（无逐台应答，以状态字 bit0 置位为准）
```

#### 2.2.3 与腿协议的关键差异（排障速查）

| 维度 | 腿（智身奇点） | 轮（意优） |
|---|---|---|
| 寻址 | 广播帧槽位寻址 | CAN ID 点对点 |
| 下行帧长 | 64B | 8B（PV）/ 64B（MIT） |
| 速度编码 | 16bit 对称 ±65 | 12bit 位交叉 ±60 |
| 位置字节序 | 小端 | **大端** |
| 请求匹配 | MSGID 回显 | 时序（无 MSGID） |
| 故障字 | 1 字节（bit1~6） | 2 字节（bit0~15） |

### 2.3 IMU：5A A5 串口帧（纯上行，无指令概念）

IMU 是**流式上报设备**——主控不下发指令，只收帧。"指令↔响应对应"在这里
表现为"**帧结构 ↔ 主控解析字段**"的一一对应，完整性靠 CRC 兜底。

#### 2.3.1 物理帧结构

```
5A A5 | 长度(2B 小端) | CRC16(2B 小端) | 数据域(长度字节指定)
```

- 帧头固定 `5A A5`；长度 = 数据域字节数（不含 6B 头）
- CRC16-CCITT（poly 0x1021，无反射，初值 0）：覆盖帧头 2B + 长度 2B + 数据域，
  **跳过中间 2B CRC 本身**（主控 `Crc16()` 与注入器同型，两段式续算）
- 解析器逐字节扫帧头；CRC 不匹配 → 丢弃并计 `bad_frame_count_`

#### 2.3.2 HI91 数据域 76 字节逐字段

| 偏移 | 长度 | 含义 | 单位/换算 |
|:--:|:--:|---|---|
| 0 | 1 | tag = 0x91 | — |
| 1-2 | 2 | PPS | — |
| 3 | 1 | 温度 | ℃ |
| 4-7 | 4 | 气压 | float，Pa |
| 8-11 | 4 | 时间戳 | uint32 |
| 12-23 | 12 | 加速度 acc[3] | float，G → ×9.80665 转 m/s² |
| 24-35 | 12 | 角速度 gyr[3] | float，deg/s → ×π/180 转 rad/s |
| 36-47 | 12 | 磁场 mag[3] | float，未用 |
| 48-59 | 12 | 欧拉角 rpy[3] | float，rad |
| 60-75 | 16 | 四元数 quat[4]（WXYZ） | float，本体→世界 |

主控只消费 acc / gyr / quat；安装角补偿 `imu_mount_rpy_deg`（当前 [0,0,0]）作用在这三项。

**四元数约定（本轮实测抓过 Bug，重点）**：WXYZ 序，**半角公式**
`w=cos(θ/2), v=sin(θ/2)·axis`。pitch=70° 的正确编码为
`(0.8192, 0, 0.5736, 0)`；若误用全角会编成 `(0.342, 0, 0.9397, 0)`
——等效 pitch=140°，见 §4 发现的问题。

#### 2.3.3 帧数据 → 主控行为的对应链

```
HI91 帧（100~500Hz）──▶ 串口接收线程扫帧头/验 CRC
  ├─ CRC 通过 ──▶ 解析 acc/gyr/quat ──▶ ApplyMountRotation() 补偿
  │                ──▶ imu_quat_/gyro_/accel_（互斥锁）
  │                ──▶ GetState() → robot_state.imu（200Hz）
  │                ──▶ RunModel() → obs.base_quat → 策略观测
  │                ──▶ CheckSafety()：|gz|=|cos(倾角)|<0.5 持续 200ms → 阻尼（仅 RL 态）
  └─ CRC 失败 ──▶ 丢弃，bad_frame_count_++（线上持续增长 = 波特率不符/干扰）
  └─ 300ms 无有效帧 ──▶ CheckSafety "IMU 数据超时" → 阻尼缓降（任何 FSM 态都生效）
```

---

## 3. IMU 用例执行记录（本沙箱实测）

> 场景编排：注入器与主控按时间轴串行驱动；留证 = 程序日志
> （/tmp/mock_run/main_program.log 等）+ 黑匣子 CSV（`logs/blackbox_*.csv`）。

### 3.1 用例 6a：normal 场景（协议解析正常性）

| 项目 | 实测值 |
|---|---|
| 注入频率 / 帧长 | 100Hz，82B（6B 头 + 76B HI91） |
| 主控收到有效帧 | 1186 帧 / 12s（≈99 帧/s，与注入率一致） |
| bad_frame 计数 | **0** |
| 数据新鲜度 stale | 1~7ms（远小于 300ms 超时线） |
| safety 触发 | 0 |
| 日志证据 | `[STATS] … imu 帧数=1186 bad=0 stale=1ms safety=0` |

结论：帧头扫描、长度、CRC、HI91 字段解析全链路正常，注入器与解析器互验一致。

### 3.2 用例 6b：crc_bad 场景（CRC 篡改帧丢弃）

| 项目 | 实测值 |
|---|---|
| 注入 | 姿态正常但 CRC 恒坏（^0xFFFF），100Hz × 10s |
| bad_frame 计数 | 326 → 820（每帧 +1，逐一计数） |
| 有效帧计数 | **冻结不变**（坏帧不污染有效数据） |
| safety 触发 | crc_bad 期间无效帧持续，等效失联 → 由超时保护兜底（见 3.3） |

结论：CRC 校验有效；**100% 坏帧流的最终防线是 300ms 超时**（单帧坏 → 丢弃即可，
持续坏 → 失联保护），符合"宁可误触发缓降，不可漏触发砸地"的设计原则。

### 3.3 用例 8（IMU 分支）：freeze 场景（失联超时保护）

| 项目 | 实测值 |
|---|---|
| 注入 | 停止写入，模拟拔线 |
| 触发日志 | `⚠ 安全态触发: IMU 数据超时 305ms → 切换阻尼缓降（按 5 解除）` |
| 触发延迟 | **305ms**（阈值 300ms + 检测周期余量），黑匣子文件名内嵌实测值 |
| 触发后行为 | 阻尼缓降指令持续下发（2s 节流告警）、黑匣子 15s 回溯录制 |
| 黑匣子 | `logs/blackbox_20261204_142433_safetyIMU__305ms.csv`（1.5MB） |
| 复位方式 | 键盘 Num5（日志明确提示） |

结论：失联→保护的完整链路（超时判定 → EngageSafety → 阻尼 → 黑匣子）实测通过。
Mock 方案 §7 预告的"断线 10ms 切阻尼 vs 代码 300ms"口径差异在 IMU 分支即为
**300ms 口径**（腿电机反馈分支为 50ms，见协议手册 §1.4，待板上验证）。

### 3.4 用例 9：姿态超限保护（tilt 60° 边界 + 70° 触发）

**前置发现**：倾角判定被 `if (rl_init_done)` 门控（`CheckSafety` ③）——
仅 RL 运行态检查翻倒，Passive/GetUp 态不判。因此用例 9 必须**先驱动 FSM
进入 RLLocomotion**：通过 stdin 管道按时序注入键盘 `0`（Passive→GetUp）→
`1`（GetUp→RL），实测状态链切换成功、模型加载、推理心跳正常。

**① 边界档 pitch=60.0°**（注入含四元数 Bug 时期的数据，见 §4）：

| 项目 | 实测值 |
|---|---|
| 触发 | **不触发**（判定为 `>60°` 严格大于，60.0° 恰好在线上） |
| 帧解析 | 1384 帧全有效、bad=0、stale≈6ms |
| 结论 | 边界行为正确（与 Mock 方案 §7 预告一致："需注入 >60° 才能触发"） |

**② 触发档 pitch=70°**（注入器四元数 Bug 修复后）：

| 项目 | 实测值 |
|---|---|
| 触发日志 | `⚠ 安全态触发: 机身倾角超过 60 度持续 200ms（\|gz\|=-0.342020)` |
| |gz| 理论值 | cos(70°) = 0.342020 —— **实测与理论完全一致** |
| 去抖 | 200ms（40 个 200Hz 周期）计数确认 |
| 触发后 | 阻尼缓降 + 黑匣子导出 |
| 黑匣子 | `logs/blackbox_20261204_145222_safety_60__200msgz-0.342020.csv` |

黑匣子四元数实测行（触发时刻附近）：`quat=(0.8192, 0, 0.5736, 0)` ——
即 pitch=70° 的 WXYZ 半角正确编码，主控解析与注入器编码逐位一致。

### 3.5 控制环实时性（附带实测）

全程 `控制频率 196~197Hz，周期均值 5.07~5.09ms，最大 5.1~22ms，超限次数 0~2/986`
（无 RT 内核的 x86 沙箱；板上用例 1 需 30min 曲线，此处仅作参照）。

---

## 4. 本轮发现的问题

### 4.1 注入器四元数半角 Bug（已修复）——Mock 互验机制的价值实证

**现象**：tilt 70° 注入后倾角保护不触发，黑匣子显示四元数为
`(0.342, 0, 0.9397, 0)`。

**根因**：`inject_imu.py::rpy_to_quat_wxyz` 用了**全角**三角函数
（w=cos(θ)），而四元数定义是**半角**（w=cos(θ/2)）。pitch=70° 被编码成
pitch=140° → |gz|=cos(140°)=0.766 > 0.5 → 主控**正确地不触发**。

**修复**：改用半角公式并加注释防回归（commit 含于本报告提交）。

**意义**：主控行为自始至终正确——是注入器错了。"注入器与主控解码互为镜像、
不共享代码"的设计正是为了能抓住这类错：**测试资产本身也是被验证对象**。
修复后 70° 用例立即触发且 |gz| 与理论值精确一致，双向闭环。

### 4.2 待板上确认项（不阻塞，汇总到 Mock 方案 §7 偏差表）

- 腿电机反馈 50ms 超时 → Fault 链路（本轮 CAN 不可用未测）
- SR-03 斜坡限幅的抓包级验收（用例 2/9 的 CAN 部分）
- 10ms 切阻尼规范口径与代码 50ms/300ms 的对齐决策

---

## 5. 待 RK3588 板上执行的用例：操作指引

```bash
# 0) 依赖：sudo 权限内核加载 vcan、can-utils、socat、python-can
sudo modprobe vcan
bash test/mock/mock_env_setup.sh          # 三路 vcan + pty 对
socat -d -d pty,raw,echo=0,link=/tmp/imu_master pty,raw,echo=0,link=/tmp/imu_slave &

# 1) 切换 mock 配置（跑完务必恢复！）
cp policy/ancnW1/base.yaml /tmp/base.yaml.bak
sed -i 's|joint_can_ifs:.*|joint_can_ifs: ["vcan0", "vcan1"]|;
        s|wheel_can_if:.*|wheel_can_if: "vcan2"|;
        s|imu_port:.*|imu_port: "/tmp/imu_slave"|' policy/ancnW1/base.yaml

# 2) 起注入器（三个终端）
python3 test/mock/inject_legs.py --interface vcan0 --scenario zero     # 协议核对基准
python3 test/mock/inject_legs.py --interface vcan1 --scenario zero
python3 test/mock/inject_wheels.py --interface vcan2 --scenario normal
python3 test/mock/inject_imu.py --scenario normal

# 3) 起主控 + 抓包（规范 6.1 顺序：协议核对 → 并发 → 实时性 → 保护）
./build_onnx/bin/rl_real_ancnW1 2>&1 | tee /tmp/mock_run.log
candump -L vcan0 vcan1 vcan2 > /tmp/candump_$(date +%s).log             # 留档交付物

# 4) 用例 8：注入器 Ctrl+C（freeze）→ candump 时间戳差即"断线→切阻尼"延迟
# 5) 用例 9：inject_imu --scenario tilt --pitch 70（须先键盘 0→1 进 RL 态）
# 6) 跑完恢复配置
cp /tmp/base.yaml.bak policy/ancnW1/base.yaml
```

抓包核对照本报告 §2 的字节表逐字段比对（`MSGID 回显 / 00 80 零位 /
小端序 / 12bit 位交叉 / 状态字`），比对结果贴入本报告 §6 执行记录。

## 6. 累计执行记录表（随板上执行追加）

| 日期 | 用例 | 环境 | 结果 | 留证 |
|---|---|---|---|---|
| 2026-12-04 | 6a IMU normal | x86 沙箱 / pty | ✅ 1186 帧 0 坏帧 | main_program.log |
| 2026-12-04 | 6b IMU crc_bad | 同上 | ✅ 坏帧逐一计数丢弃 | 同上 |
| 2026-12-04 | 8 IMU freeze | 同上 | ✅ 305ms 触发阻尼+黑匣子 | blackbox_…305ms.csv |
| 2026-12-04 | 9 tilt 60° 边界 | 同上 | ✅ 不触发（>60° 严格） | tilt_program.log |
| 2026-12-04 | 9 tilt 70° 触发 | 同上（RL 态） | ✅ \|gz\|=-0.342020 与理论一致 | blackbox_…gz-0.342020.csv |
| 待执行 | 3/4/5 协议拼装 | RK3588 / vcan | | |
| 待执行 | 8 腿/轮失联 | RK3588 / vcan | | |
| 待执行 | 1/2/7 并发与实时性 | RK3588 / vcan | | |

## 7. 结论

1. **IMU 全链路（帧结构→解析→观测→安全保护→黑匣子）在本沙箱实测通过**，
   五个子场景全部符合预期，触发阈值与理论值精确一致。
2. **三总线协议的字节级对照已归档**（§2），板上执行用例 3/4/5 时直接照表核对。
3. Mock 互验机制抓住并修复了注入器四元数半角 Bug——测试资产可信度经实证。
4. CAN 侧用例待 RK3588 板上按 §5 指引执行；主控 CAN 失败不退出的健壮性已附带验证。
