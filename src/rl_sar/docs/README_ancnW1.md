# ancnW1 真机 CAN-FD 电机驱动

基于**智身新创关节模组使用手册（CANFD 版）V1.2** 实现的 ancnW1 真机驱动。

> 🔴 **版本适配说明（2026-12-22）— 读下面正文前先看这里**
>
> 本文档大部分内容写于**旧狗骨架版本**（frame，244 维观测）。当前激活版本已切换为
> **ACR8W 带完整上装**（`acr8w_full_noscan57_20261221_v1`），以下旧描述**已过时、勿按此操作**：
>
> | 本文旧描述 | 当前实际（以版本库为准） |
> |---|---|
> | 244 维观测 / height_scan 恒 0 | **57 维 blind，无 height_scan** |
> | `default_dof_pos` 全 0 | **带装站姿** `[0,0.524,1.502, ...]` |
> | `torque_limits=113 N·m` | **110 N·m** |
> | `rl_kp=40/40/40`、`rl_kd=1/1/1` | **160/180/60、20/20/6**（直填训练侧 stiffness/damping，等效 1×） |
> | `fixed_kd=2.0`（阻尼缓降 10N·m） | **20/20/6**（同样 dq → 100N·m，需实测） |
> | 机构质量 150kg / 骨架 | **124.332 kg 带装上装**（URDF 实测） |
> | 配置路径 `policy/ancnW1/base.yaml` | **`policy/ancnW1/versions/<版本名>/`，版本名由 `policy/ancnW1/ACTIVE` 指定** |
>
> **配置权威来源**：`policy/ancnW1/versions/acr8w_full_noscan57_20261221_v1/`
> 下的 `base.yaml`、`robot_lab/config.yaml`、`version.yaml`（含完整注释与三个上板前必须确认的风险项）。
>
> **协议层内容**（CAN 帧格式、字节序、电机映射、IMU）与新版本无关，正文仍然有效；
> **轮毂协议已切换为新 CANopen 协议**，见下方与 `eyou_rp_canopen_protocol.md`。

> 📘 **协议速查手册**：关节电机 / 轮毂电机 / IMU 三套协议的 BOM 型号、帧长、
> 每个字节的含义已统一收档于 **`ancnW1_protocol_reference.md`**（与代码逐字节核对），
> 排障先看它；**轮毂当前主用协议（CANopen DS402 PV）完整文档见 `eyou_rp_canopen_protocol.md`**，
> 旧私有协议（回退用）及厂商原文见 `yiyou_wheel_protocol.md`。

> ⚠️ **当前状态：代码已编译通过，但从未在真实硬件上运行过。**
> 协议框架、字节序、映射关系均已按手册实现；**电机型号阈值、CANID 分配、反馈寻址等必须先跟厂商确认**（见 [§6](#6-待厂商确认的阻塞项)），否则通电有风险。

---

## 1. 文件清单

**① 充当厂商 SDK 的三层**（零 rl_sar 依赖，可整包抽走 —— 详见 [§9](#9-sdk-归属哪几个文件在充当厂商-sdk)）

| 文件 | 行数 | 职责 |
|---|:--:|---|
| `include/ancnw1/transport/ancnW1_can_interface.hpp` | 175 | CAN-FD socketcan 接口定义 |
| `src/ancnw1/transport/ancnW1_can_interface.cpp` | 427 | socketcan 收发、异步接收线程、反馈缓存 |
| `include/ancnw1/joints/ancnW1_motor_driver.hpp` | 182 | 电机协议封装（映射/组帧/解析） |
| `src/ancnw1/joints/ancnW1_motor_driver.cpp` | 304 | `float↔uint16` 映射、64 字节帧组装、12 字节反馈解析 |
| `include/ancnw1/joints/ancnW1_motor_fsm.hpp` | 175 | 电机初始化状态机接口 |
| `src/ancnw1/joints/ancnW1_motor_fsm.cpp` | 485 | 使能/失能/设零位序列、故障检测 |
| **小计** | **1748** | |

**①-b IMU 驱动**（Hipnuc 串口协议，同样零 rl_sar 依赖 —— 详见 [§13.4](#134-imu-驱动hipnuc-超核电子rs-485-物理层)）

| 文件 | 行数 | 职责 |
|---|:--:|---|
| `include/ancnw1/imu/ancnW1_imu_hipnuc.hpp` | 130 | Hipnuc 帧协议常量、接口定义 |
| `src/ancnw1/imu/ancnW1_imu_hipnuc.cpp` | 470 | 串口接收线程、帧同步 + CRC16-CCITT、HI91 解析、安装角补偿 |

**①-c 可观测性**（同样零 rl_sar 依赖，见 [§14](#14-日志与黑匣子可观测性)）

| 文件 | 行数 | 职责 |
|---|:--:|---|
| `include/ancnw1/diag/ancnW1_log.hpp` | 211 | 统一日志接口：时间戳/级别/落盘/限流/信号安全 |
| `src/ancnw1/diag/ancnW1_log.cpp` | 340 | 上述实现（每行 flush、32MB 轮转、重入保护） |
| `include/ancnw1/diag/ancnW1_blackbox.hpp` | 129 | 黑匣子接口（环形缓冲 + 故障导出） |
| `src/ancnw1/diag/ancnW1_blackbox.cpp` | 342 | 100Hz 降采样、故障后延迟导出、160 列 CSV |

**② rl_sar 适配层**（对标 `rl_real_go2.cpp`）

| 文件 | 行数 | 职责 |
|---|:--:|---|
| `include/rl_real_ancnW1.hpp` | 190 | 真机节点接口 |
| `src/rl_real_ancnW1.cpp` | 1287 | 装配层：`GetState` / `SetCommand` / `RobotControl` / 可观测性 |
| `fsm_robot/fsm_ancnW1.hpp` | 482 | RLFSM 4 个状态（Passive/GetUp/GetDown/RL） |
| **小计** | **1196** | |

**③ 已搁置**（未参与编译，见 [§10](#10-tcp-桥接-ancnw1_tcp_bridge上位机对接)）

| 文件 | 行数 | 职责 |
|---|:--:|---|
| `include/ancnw1/transport/ancnW1_tcp_bridge_protocol.hpp` | 498 | 上位机 TCP 通信协议（孤儿文件） |

**④ 构建改动**

| 文件 | 改动 | 说明 |
|---|:--:|---|
| `CMakeLists.txt` | +27 | 新增 `rl_real_ancnW1` 构建目标 |
| `fsm_robot/fsm_all.hpp` | +1 | 注册 ancnW1 状态机 |

**合计新增约 3442 行**（含详细中文注释，各文件注释密度 38%~52%）。

---

## 2. 分层架构

```
┌──────────────────────────────────────────────────────────┐
│  RL 框架（已有，不改）                                      │
│  RLFSM → StateController → ComputeOutput → robot_command  │
│    base.yaml / robot_lab/config.yaml                      │
└────────────────────────┬─────────────────────────────────┘
                         │ GetState() ↑        SetCommand() ↓
┌────────────────────────┴─────────────────────────────────┐
│  RL_Real_AncnW1  （装配层）                                │
│   · 建立三个模块的依赖                                     │
│   · joint_mapping 重排：policy 序 ⇄ physical 序            │
│   · IMU 数据注入 RobotState                                │
└──────┬─────────────────┬──────────────────┬──────────────┘
       │                 │                  │
┌──────┴──────┐  ┌───────┴────────┐  ┌──────┴──────────────┐
│MotorFsm     │  │MotorDriver     │  │CanInterface         │
│状态机        │  │协议封装         │  │socketcan 收发       │
│             │→ │                │→ │                     │
│Disabled     │  │· 映射函数       │  │· 打开/配置 5Mbps FD│
│Enabling     │  │· 组 64B 帧     │  │· Send(64B)         │
│Enabled      │  │· 解 12B 反馈   │  │· 后台接收线程       │
│Disabling    │  │· 型号阈值表     │  │· per-motor 缓存    │
│Zeroing      │  │                │  │                     │
│Fault        │  │                │  │                     │
└─────────────┘  └────────────────┘  └─────────────────────┘
```

**线程模型**

| 线程 | 频率 | 做什么 |
|:--:|---|
| 主线程 `loop_keyboard` | 20 Hz | 键盘输入 |
| 主线程 `loop_control` | 200 Hz (`dt=0.005`) | `Tick` → `GetState` → `StateController` → `SetCommand` |
| 主线程 `loop_rl` | 50 Hz (`dt×decimation=4`) | 观测 → 推理 → `ComputeOutput` |
| CanInterface 后台线程 | 持续 | 收 12B 反馈 → 写入 per-motor 缓存 |

---

## 3. 协议要点（手册 → 代码实现）

| 手册项 | 数值 | 代码位置 |
|---|---|---|
| 仲裁段波特率 | 1 Mbps | `CanInterface::Open` 注释（需用户态 `ip link` 配置） |
| 数据段波特率 | 5 Mbps | 同上，`CANFD_BRS` 置位 |
| 帧格式 | 标准帧 | `can_id & CAN_SFF_MASK` |
| 下发帧长 | 64 字节（6 电机槽） | `CanInterface::kMaxFrameLen` |
| 反馈帧长 | 12 字节（**单电机**） | `CanInterface::kFeedbackLen` |
| 主站 CANID | `0x00` | `can_->Send(0x00, ...)` |
| 从站 CANID | `0x01`~`0x06`（**每帧槽位**） | ⚠️ 见 §6 Q2 |
| 字段字节序 | 字段内**小端** | 所有 `*(元素 & 0xFF)` → `(元素 >> 8) & 0xFF` |

**运行指令槽位布局**（手册 §3.2.2，`BuildRunFrame`）

```
Byte0-1    MSGID（低字节在前）
Byte2-11   第1槽： 位置 | 速度 | Kp | Kd | τ    ← 每个字段 uint16 小端
Byte12-21  第2槽
Byte22-31  第3槽
Byte32-41  第4槽
Byte42-51  第5槽
Byte52-61  第6槽
Byte62-63  保留
```

**特殊指令**（`BuildEnableFrame` / `Disable` / `Zero`）

| 指令 | Byte2-10 | Byte11 |
|---|---|---|
| 使能 | `0xFF × 9` | `0xFC` |
| 失能 | `0xFF × 9` | `0xFD` |
| 设机械零位 | `0xFF × 9` | `0xEF` |

---

## 4. 关键设计决策

### 4.1 ⚠️ 绝对不要把电机 Kp 清零

RL 态 `motor_command.tau[i] = 0`（`RLControl()`，`rl_sdk.cpp:723`），`ComputeOutput` 算出的 `output_dof_tau` 进的是无人消费的队列；下发到电机的只有位置/速度/阻抗字段。按手册 §3.1 阻抗模型：

```
电机力矩 = Kp*(q_cmd - q_fb) + Kd*(dq_cmd - dq_fb) + τ_ff(=0)
         = rl_kp*(target - q) - rl_kd*dq
```

所以**等效刚度/阻尼 = 1 × `rl_kp`/`rl_kd`，直接等于训练侧 Isaac 的 stiffness/damping**，配置值直接照抄训练值即可（无需折半）：

| 方案 | 代入 | 等效刚度 | 结果 |
|---|---|---|---|
| **透传** `Kp=rl_kp, Kd=rl_kd, τ_ff=0` | `rl_kp*(target-q) - rl_kd*dq` | `1×rl_kp` | ✅ 与训练一致 |
| 清零 `Kp=0,Kd=0` | `0` | 0 | ❌ 关节失去刚度，站不起来 |

所以 `AssembleRunFrames()` 里 **`motor_command.kp/kd` 原样透传**，代码中有醒目注释标注勿改。

> 注：旧骨架 `rl_kp=40` 而训练侧 `stiffness=80`（已核对），是历史沿袭"2 倍等效"旧假设误除 2 的结果——RL 态实际刚度只有训练侧一半，因 40kg 骨架轻、刚度需求低未暴露。新版本已按 1× 直填训练值。

### 4.2 轮子自动满足"禁止位置控制"

手册 §2.6.1.1 注：**轮毂电机不支持位置控制**。

好消息是无需额外处理——`config.yaml` 里 `rl_kp` 的最后 4 项本来就是 `0`：

```yaml
rl_kp: [40×12, 0.0, 0.0, 0.0, 0.0]   # 轮 = 0 ✓
rl_kd: [1.0×12, 0.6, 0.6, 0.6, 0.6]  # 轮 = 0.6，速度伺服
```

透传后轮子自动进入纯速度模式（`Kp=0, dq=target, Kd=0.6`），符合手册 §1.1.2.2。

> ⚠️ **唯一例外**：`base.yaml` 的 `step_wheel_kp: 15.0` 会在原地踏步模式（按键 `3`）给轮子加位置刚度，**违反协议**。
> 真机部署前必须改成 `0.0`，改用纯阻尼 `step_wheel_kd: 2.0`。

### 4.3 policy ⇄ physical ⇄ motor_id 三者关系

```yaml
joint_mapping: [0,1,2,4,5,6,8,9,10,12,13,14,3,7,11,15]
wheel_indices: [12,13,14,15]     # 注意是 policy index
```

含义与推算规则：

```
motor_id = joint_mapping[policy_idx] + 1
```

| 语义 | policy idx | physical idx | motor_id |
|---|---:|---:|---:|
| `fl_hip` | 0 | 0 | 1 |
| `fl_wheel` | 12 | 3 | **4** |
| `fr_hip` | 3 | 4 | 5 |
| `hr_wheel` | 15 | 15 | 16 |

注意 **轮子不是最后的 motor 13-16**，而是 **4 / 8 / 12 / 16**（交错分布）。`GetState` 和 `SetCommand` 都按这个表做双向重排。

### 4.4 反馈解析的阈值（✅ 已按型号解析 —— 2026-11-10）

`MotorDriver::ParseFeedback()` 现在**按 `motor_id` 取 `MotorTypeConfig`** 再反映射，
签名已改为 `ParseFeedback(motor_id, data, len, fb)`，三个调用点（`MotorFsm` 两处 + `GetState` 一处）都传入 ID。

原因：12 字节反馈帧里**不含电机 ID**，而速度/力矩阈值因型号而异。
此前用固定 ±30 解析力矩 —— 对 P100MAX-S（±650 N·m）会把读数放大 **21.7 倍**，
观测到的 `tau_est` 完全失真，且任何力矩保护判断都建立在错数值上。

### 4.5 MSGID 字节序有歧义

手册示例写 `MSGID 00 01`，但同时在别处声明"低字节在前"。

- 若 `00 01` 是字面字节序 → MSGID = `0x0100`
- 若 MSGID = `0x0001` 按小端传输 → 字节应为 `01 00`

当前代码按 **MSGID=0x0001 → 字节 `[0x01, 0x00]`** 实现。
**MSGID 只用于帧回显匹配，不影响控制功能**，厂商确认后一行改动即可。

---

## 5. 编译与运行

```bash
# 编译（CMake 模式，仅新增 ancnW1 目标）
./build.sh -m rl_real_ancnW1
# 产物：cmake_build/bin/rl_real_ancnW1
```

运行前配置 socketcan（需要 root / `CAP_NET_RAW`）：

```bash
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can0 txqueuelen 1000
```

确认链路（腿关节 2 条总线 + 轮毂 1 条，共 3 路 CAN-FD，2026-11-24 定案）：

```bash
# 12 关节：2 条 CAN-FD
sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can1 up type can bitrate 1000000 dbitrate 5000000 fd on
# 4 轮毂（意优）：第三路 CAN-FD can2（已定）
sudo ip link set can2 up type can bitrate 1000000 dbitrate 5000000 fd on

ip -details link show can0      # 应看到 fd、dbitrate 5000000
candump -fd can0                # 应能看到 12 字节反馈帧刷屏
candump -fd can1
candump -fd can2
```

启动：

```bash
sudo ./cmake_build/bin/rl_real_ancnW1
# 腿总线名在 base.yaml 的 joint_can_ifs 里改；轮毂 = can2（第三路 CAN-FD，
# 已定），wheel_can_if 仅为占位（代码不读取）
```

终端按键沿用 rl_sar 统一约定：`0` 起立 / `1` RL 行走 / `9` 趴下 / `P` 急停。

---

## 6. 待厂商确认的阻塞项

> **2026-11-10 架构定型（Q2 已解决）**：
> 4 个轮毂电机走 **第 3 路 CAN-FD can2**（新 CANopen DS402 PV 协议，见 `eyou_rp_canopen_protocol.md`）；
> 12 个关节电机走 **2 条 CAN-FD**（每条 6 个）；IMU 走 **RS-485**。
> - ✅ **Q2 关闭**：每条 CAN-FD 恰好 6 个电机 = 单帧 6 槽位，一帧装满，
>   不存在"第 2 帧被同一批电机重复接收"。代码已重构为双总线（`kJointBusCount=2`，
>   每条总线一套 `CanInterface` + `MotorFsm`），`base.yaml` 增加
>   `joint_can_ifs` / `leg_motor_map`。
> - ✅ **Q5 关闭**：单总线带宽需求从 4.8 Mbps 降到约 2.4 Mbps（6 电机/总线），裕量充足。
> - Q3/Q4 只剩关节电机需要确认；轮毂反馈为 4 路 TPDO（速度/状态字/故障码/温度），
>   见 `eyou_rp_canopen_protocol.md` §3 步骤 7。
> - ✅ **Q1 关节型号关闭**：12 个关节电机全部为 **P100MAX-S**（T ±650 N·m / KD_MAX 50 /
>   V ±65 rad/s），已写入 `ConfigureMotorTypes()` 并按型号解析反馈（§4.4）。
>   轮毂电机 = **意优**（品牌 2026-11-24 确认）；链路 = **第三路 CAN-FD can2**
>   （RK3588 共 3 路，can0/can1 关节 6+6、can2 轮毂 4 个）。
> - **✅ 轮毂驱动已实现（新协议主用，老协议回退）**：`base.yaml` 的 `wheel_protocol`
>   二选一，默认 `"canopen"` → `CanOpenWheelDriver`（`ancnW1_canopen_wheel_driver.hpp/cpp`）：
>   上电 7 步握手（NMT/心跳/TPDO 映射/PV/使能，逐步等 SDO 应答）+ 200Hz 下发
>   `0x60FF` 速度广播与 `0x080` 触发帧 + 4 路 TPDO 解析；`"yiyou_legacy"` →
>   `YiyouWheelDriver`（旧私有协议，见 `yiyou_wheel_protocol.md`）。
>   两套都继承 `WheelDriverBase`，集成于 `rl_real_ancnW1.cpp`：can2 打开失败只告警不阻塞腿关节；
>   policy 12~15 的 dq 映射为轮毂目标速度。**未在真机验证**——上电核对
>   `eyou_rp_canopen_protocol.md` §7 的节点 ID↔轮位映射、握手应答、状态字位定义。

### Q1. ✅ 关节型号 BOM（腿 2026-11-10 / 轮毂 2026-11-16，全部确认）

**答复**：12 个腿关节全部为 **P100MAX-S**；4 个轮毂电机品牌 = **意优**（2026-11-24 确认）。
轮毂**链路已定案**（2026-11-24）：第三路 **CAN-FD can2**（RK3588 板卡共 3 路 CAN-FD），
无需 USB 转 CANopen 适配器，直接 SocketCAN。
**应用层协议（当前主用）**：意优新 **EYou-RP CANopen（CiA301 + DS402 PV）** 协议，
完整说明见 `eyou_rp_canopen_protocol.md`——7 步握手（NMT/心跳/TPDO 映射/PV 模式/使能），
运行期 `0x0636F000` 广播帧下发 `0x60FF` 速度 + `0x080` 触发 4 路 TPDO 反馈，
与腿的 P 系列协议**不同构**，单独实现 `CanOpenWheelDriver`。
早期私有协议（PV float `0x80+N` / MIT 广播 `0x80` / Pn3 寄存器）已降为回退，
收档于 `yiyou_wheel_protocol.md`，由 `YiyouWheelDriver` 实现。

手册 §3.3.4 阈值表：

| 型号 | T_MAX | KD_MAX | V_MAX |
|---|---:|---:|---:|
| P55 / P65 / P65MAX-S | 30 / 50 / 100 | 5 | ±65 |
| P85MAX-S | 300 | **50** | ±65 |
| **P100MAX-S（本项目腿关节）** | **650** | **50** | **±65** |
| W110-S / W150-S | 30 | 5 | ±300 |
| W190-S | 50 | 5 | ±200 |
| P65（旧 BOM 轮毂，仅回退协议参考） | 50 | 5 | ±65 |

**已落地**：
- `ConfigureMotorTypes()`：can0 / can1 的 id 1-6 设为 P100MAX-S（`t = ±650`、`kd_max = 50`）；can2 的 id 1-4 设为 P65（`t = ±50`、`kd_max = 5`）；
- 阈值表改为**按 总线×电机 ID 索引**（`types_[3][17]`）：腿和轮都从 id 1 开始编号但型号不同，按 ID 一维索引会互相覆盖；
- `ParseFeedback()` 改为**按 (总线, 电机 ID) 取阈值**，此前用固定 ±30 解析力矩，对 P100MAX-S 会把读数放大 21.7 倍；全部调用点（FSM 两处 + `GetState` 一处）均已传入总线与 ID；
- 轮毂驱动独立于 `MotorDriver`，现走新 CANopen 协议（`CanOpenWheelDriver`，见 `eyou_rp_canopen_protocol.md`），旧私有协议（`YiyouWheelDriver`）保留回退；P65 阈值表仅作历史 BOM 记录。

**⚠ 关键区分 —— 两个"力矩上限"不要混**：

| 层次 | 数值 | 位置 | 作用 |
|---|---:|---|---|
| 电机能力（协议映射区间） | 650 N·m | `ConfigureMotorTypes()` | 16 位原始值 ↔ 物理量的换算区间；下发前 clamp 上限 |
| 机构 / 训练 effort 限幅 | 113 N·m | `base.yaml`、`config.yaml` 的 `torque_limits` | 策略输出 clamp，与 Isaac 训练时的 URDF effort 一致 |

**113 不要改成 650**：那等于把训练时的 effort 限制放开 5.7 倍，策略会输出远超训练分布的力矩，直接失去平衡。真实下发力矩永远由 113 先截断，650 只是协议层不会被误判超范围。

> ✅ 轮毂电机品牌 = **意优**（2026-11-24 确认），当前主用 CANopen DS402 PV 协议
> （`eyou_rp_canopen_protocol.md`），机构限幅 19.3 N·m；旧私有协议的 Pn3/打包区间资料见 `yiyou_wheel_protocol.md`。

### Q2. ✅ 16 个电机如何寻址（已解决 —— 2026-11-10 架构定型）

**原问题**：手册 §3.2.2 规定单帧最多 6 个槽位，且帧内无"第几组"标识；
若 16 个电机挂同一条 CAN 总线，第 2、3 帧会被同一批电机重复接收，电机 7-16 收不到指令。

**解决方案（厂商规划）**：12 个关节电机拆 **2 条 CAN-FD**（每条 6 个），
4 个轮毂走独立总线（2026-11-24 定案：第三路 CAN-FD can2）。
每条 CAN-FD 恰好 6 电机 = 单帧 6 槽位装满，
一帧即全部，寻址问题从架构上消除。

**代码已落地**：
- `RL_Real_AncnW1` 改为 `can_fd_[2]` + `motor_fsm_[2]`，`kJointBusCount = 2`；
- `AssembleRunFrames()` 每条总线组一帧（6 槽位），不再有 3 帧 16 电机的旧逻辑；
- `MotorFsm` 每条总线实例化一次，`SetMotorIds({1..6})`；
- `base.yaml` 新增 `joint_can_ifs` / `leg_motor_map`（policy → [总线, ID]）。
- 轮毂驱动已实现（`CanOpenWheelDriver`，新 CANopen 协议见 `eyou_rp_canopen_protocol.md`），与腿驱动解耦。

**已明确**：电机 ID 出厂全 `0x03`，需用厂商工具**逐个**改成 1-6（流程与风险见 Q3）；
反馈帧 CAN ID 即电机 ID（手册 §3.2.1 已明确，见 Q4）。

### Q3. ✅ CANID 分配与重设（已解决 —— 2026-11-10）

**答复**：出厂 CANID 全部是 `0x03`，可用厂商工具自行设置。

**目标分配**：can0 上 id 1-6、can1 上 id 1-6、can2 上意优轮毂 id 1-4（协议设备 ID 范围 0x01–0x08，正好容纳），
逐关节排列见 `base.yaml` 的「与厂商配置的对照」表，与 `leg_motor_map` / `wheel_node_ids` 一致。

**烧录流程 —— 必须逐个来，不能整排一起上**：

1. 总线上**只接一个电机**（其它全部断开），上电，`candump can0` 应看到 `can_id = 003`；
2. 用厂商工具把它改成目标 ID，并确认回读成功；
3. 断电，贴上标签（写清 总线 + ID + 关节名，例如 `can0 / 1 / fl_hip`），接下一个；
4. 全部改完再整排接回；上电后 `candump can0` 应看到 `001`~`006` 各一帧。

> ⚠ **为什么必须逐个**：出厂全是 `0x03`。若 6 个电机一起挂上去改 ID，工具发出的
> "设置 ID" 指令会被 6 个电机同时执行，它们会一起变成同一个新 ID，等于全乱重来。
> 更糟的是错号后无法区分谁是谁，只能全部拆下来重新逐个烧。

**一致性检查**：改完 ID 后，反馈帧的 CAN ID 是否也随之为 1-6 —— 这就是 Q4
（代码目前假设"反馈帧 CAN ID = 电机 ID"）。`candump can0` 一看即知：若反馈仍是 `003`，
说明固件不随 ID 变，`CanInterface::ReceiveLoop()` 的解析逻辑必须改。

### Q4. ✅ 反馈帧的 CAN ID（手册 §3.2.1 已明确）

手册 §3.2.1：主站 CANID = `0x00`，**从站 CANID = `0x01`~`0x06`** —— 即反馈帧 ID 就是电机 ID。
`CanInterface::ReceiveLoop()` 正是按此实现（取 `can_id & 0xFF` 当电机编号）。

两个直接后果：

1. **改 ID 之前全是 `0x03` 时**，6 个电机的反馈会互相覆盖同一个 slot 3 ——
   症状是"3 号位有数据但数值乱跳，其余 5 个 never received"。这本身就是
   "ID 还没烧录"的判据；
2. 若某批固件行为不一致（仍固定发 `0x03` 之外的东西），会被两处日志兜住：
   `motor N feedback never received`（落在 1-16 内但错位）或
   `rx frame can_id=0x... does not map to a motor id`（超出 1-16）。

台架上 `candump can0` 抽验一次即可，**不作为阻塞项**。

### Q5. 反馈频率与总线带宽

```
下发：3 帧/周期 × 64B × 500Hz      ≈ 1.0 Mbps
反馈：16 电机 × 1kHz × ~30B/帧     ≈ 3.8 Mbps
合计                               ≈ 4.8 Mbps  ← 5 Mbps 几乎打满
```

建议把反馈频率降到 **500 Hz**（降到 ~2.4 Mbps，留一半裕量给重传/突发）。

> **频率口径（2026-12-04 定稿，勿混淆）**：上面算出的 500Hz 是**电机反馈上报率**
> （总线层数字，为防 5Mbps 打满），**不是主控控制环频率**。控制环 = 200Hz
> （dt=0.005）、策略推理 = 50Hz（decimation=4），由训练仓
> `robot_lab/.../velocity_env_cfg.py`（decimation=4、sim.dt=0.005）决定，**禁改**——
> 改频率必须先改训练并重导模型。RK3588 单圈 CPU 耗时约 0.2ms，跑 200Hz 裕量
> 25 倍以上；"板子上限 500Hz"是误传（详见评审意见 R11）。

### Q6. 通信超时保护

拆成两件事：一件主机侧必须自己做（已实现），一件只能问厂商（仍未答复）。

**① 主机侧：反馈掉线检测 —— 已实现**

原先 `GetLatestFeedback()` 只保证"曾经收到过"：反馈槽位是覆盖式缓存，
一旦写入就永久保留，掉线后依然返回 true。结果是**运行中拔线永远发现不了**，
控制器拿着几百毫秒前的 `q/dq` 继续闭环——腿已经越过目标位置，力还在往旧误差
方向加，是典型的摔机成因。

现已引入时间戳判据：

| 接口 / 常量 | 值 | 说明 |
|---|---|---|
| `CanInterface::FeedbackAge()` | — | 距最后一帧的时长；从未收到返回 `milliseconds::max()` |
| `CanInterface::GetLatestFeedbackFresh()` | — | 超过 `max_age` 一律返回 false，控制环唯一应使用的读接口 |
| `MotorFsm::kFeedbackTimeout` | **20 ms** | Enabled 状态阈值 = 4 个控制周期（200Hz） |
| `MotorFsm::kStartupFeedbackTimeout` | **200 ms** | Enabling / Disabling / Zeroing 过渡态宽限，避免上电瞬态误报 |

超时 → `MotorFault::CommTimeout` + 进 `Fault`，`SetCommand()` 随即停发运行帧。
Fault 锁定后 Tick 不再重复检测：既避免 200Hz 刷日志，也避免首因（如过流）
被后续必然出现的 CommTimeout 覆盖。恢复需人工 `ClearFault()`。

**② 电机侧：指令中断后是否自动停机 —— 仍需厂商确认**

手册未提及：指令中断多久后电机自动停止？
**这决定要不要额外加 MCU 看门狗。** 若电机无内置超时保护，主机卡死时电机会保持最后的力矩指令——有失控风险。
注意主机侧只能覆盖"反馈断了"这一种；"主机自己卡死/进程被抢占"必须靠电机固件超时或外部看门狗兜底。

---

### Q6. 轮毂驱动（新 CANopen 协议，上电前核对）

**已确认**：轮毂 = 意优（EYOU RP 系列一体化关节模组），can2（第三路 CAN-FD，SocketCAN）。
**当前主用新协议**：EYou-RP CANopen（CiA301 + DS402 PV），完整握手 7 步、逐条指令、广播帧格式、
CRC、TPDO 解析、术语表与排障见 **`eyou_rp_canopen_protocol.md`**；代码 `CanOpenWheelDriver`
（`ancnW1_canopen_wheel_driver.hpp/cpp`），`base.yaml` 的 `wheel_protocol: "canopen"` 选用。
旧私有协议资料见 `yiyou_wheel_protocol.md`（`wheel_protocol: "yiyou_legacy"` 回退用）。

**上电前仍需核对**（任一项不确定都不能让轮子上电转动）：

| # | 需要确认 | 风险 |
|---|---|---|
| 1 | **节点 ID 1~4 ↔ FL/FR/HL/HR 映射**，用 `candump can2` 看 Boot-up `0x700+N` 核对 | 映射错 = 4 个轮子交叉收到错误速度 |
| 2 | **握手 SDO 应答**：每步 `0x581~0x584` 是否逐条回 `0x60`（TPDO 映射每帧 6 条、其余每步 4 条）；代码等齐应答且 3s 超时中止 | 应答条数与固件不符会超时报错，需据 candump 对齐 |
| 3 | **采样点 0.75**：`ip link` 用 `sample-point 0.75 dsample-point 0.75`（协议 §0），仲裁 1Mbps / 数据 5Mbps | 5Mbps 下默认 0.5 易误码 |
| 4 | **状态字 0x6041 / 故障码 0x603F 位定义**：文档样例 `0x0231`=就绪/未使能/无故障，代码按 `0x006F` 掩码判使能/故障（含 bit5 Quick stop） | 状态判错 = 误报故障或漏报 |

> ⚠ 新协议只上报速度/状态字/故障码/温度，**不报位置 q 与力矩 tau**（PV 模式不需要，代码中恒 0）；
> 若后续策略需要轮角反馈，需另加 TPDO 映射 `0x6064` 位置对象。

### 上电核对清单（按操作顺序，2026-11-24 整理）

> 各项详情见 §6（Q1~Q6）与 §7 已知限制表；本清单只是把"留给上电环节"的
> 事项按实际操作顺序汇总成 checklist，做完一项勾一项。

**阶段 0 — 台架安全准备（首次上电硬性要求，见 §7 末行）**

- [ ] 卸掉 4 个轮子 / 架空机身；限幅临时降到 10%
- [ ] 三条 CAN-FD 终端电阻（120Ω×2/条）与共地检查

**阶段 1 — 静态烧录与核对（电机不上高压、不转动）**

- [ ] 12 个腿关节 CANID 用厂商工具**逐个**烧录为 1~6（Q3；出厂全 0x03，
  整排上电 = 6 路反馈挤进同一 slot）
- [ ] 4 个轮毂设备 ID 确认为 1~4（意优 Device ID，出厂可能同为默认值）

**阶段 2 — 总线初始化（见 `eyou_rp_canopen_protocol.md` §2）**

- [ ] `sudo ip link set can2 up type can fd on bitrate 1000000 dbitrate 5000000 \
      sample-point 0.75 dsample-point 0.75`
- [ ] `candump can2` 观察 4 个节点 Boot-up `0x700+N`

**阶段 3 — 握手 7 步核对（见 `eyou_rp_canopen_protocol.md` §3，逐条上电验证）**

- [ ] Q6-1：4 个节点 ID ↔ FL/FR/HL/HR 映射
- [ ] Q6-2：每步 `0x581~0x584` SDO 应答是否逐条回 `0x60`（TPDO 映射每帧 6 条、其余每步 4 条）
- [ ] Q6-4：使能后状态字 `0x6041` 是否 `0x0027`、故障码 `0x603F` 是否 `0x0000`

**阶段 4 — PV 速度试转**

- [ ] 空载小速度阶跃（如 `0x60FF = 417333 plus/s ≈ 5 rad/s`），观察 `0x180+N` 速度反馈跟得上、
  无过流/超温；`0x080##000` 触发后 4 路 TPDO 均有上报

**阶段 5 — IMU 上机（§7：驱动从未真机验证；协议收档见 `ancnW1_imu_protocol.md`）**

- [ ] PC + USB-RS485 先配模块：SERIALCONFIG 460800 → LOG HI91 ONTIME 0.002
  → SAVECONFIG（`base.yaml` IMU 注释有完整命令）
- [ ] 上机后核对安装角 `imu_mount_rpy_deg`；观察日志 `bad_frame` 不持续增长
  （增长 = 共地/接线问题）
- [ ] 确认启动日志 `imu: 就绪` 而非 `imu: 占位（观测错误）`

**阶段 6 — 首次运行**

- [ ] `log_dir` 指向大容量分区（黑匣子 + 事件日志）
- [ ] 确认电机侧"指令中断自动停机"行为已向厂商确认（§6 Q6 ①②）；
  若无内置超时 → 必须补外部看门狗方案再上电
- [ ] 空载跑 Passive → GetUp → RL 顺序，全程盯黑匣子与 STATS 日志

---

## 7. 已知限制 / TODO

| 项 | 位置 | 说明 |
|---|---|---|
| **IMU 仅台架未上机** | `InitImu()` / `UpdateImuData()` | Hipnuc RS-485 驱动已实现（HI91 + CRC16 + 安装角补偿），但**从未在真机上验证过波特率/安装角/共地**。串口打不开时仍会退化为桩（单位四元数 + 零角速度），日志会提示 `imu: STUB (observations wrong)` |
| ✅ 反馈阈值已按型号 | `ParseFeedback()` | 已改为按 `motor_id` 取阈值，见 §4.4 |
| 黑匣子未在真机验证 | `ancnW1_blackbox.cpp` | 逻辑已用离线桩验证（160 列、环形覆盖顺序、故障前后分段），真机上尚未跑过
| `torque_limits` 保持 113 | `base.yaml` / `config.yaml` | **不要**按电机 T_MAX 改成 650：113 是 URDF 机构/训练 effort 限幅，650 是电机能力，两者分层，见 §6 Q1 |
| `step_wheel_kp` 待改 | `policy/ancnW1/base.yaml` | 15.0 → 0.0 |
| FSM 缺 3 个状态 | `fsm_ancnW1.hpp` | base.yaml 有 `jitter` / `step_in_place` / `step_turn` 配置，但 FSM 只实现了 4 个核心状态 |
| 轮子位置/力矩不报 | `CanOpenWheelDriver::GetFeedback` | 新 CANopen 协议只上报速度/状态字/故障码/温度，不报位置 q 与力矩 tau，代码中恒 0；当前策略不观测轮子位置/力矩，暂不影响。若需位置反馈须另加 TPDO 映射 `0x6064`（见 `eyou_rp_canopen_protocol.md` §5） |
| ✅ default_dof_pos 已归零 | `base.yaml` | 2026-11-11 解决：确认 base.yaml 的 0.6/-1.0 是 m20 残留（FSM GetUp 注释 + config.yaml 训练记录都指向全 0，且该符号体系对 ancnW1 **反向**）。已改回全 0 并重写注释。若训练侧 init_state.joint_pos 将来有变，base.yaml / config.yaml / fsm 注释三处需同步 |
| CANID 出厂 0x03 未烧录 | 硬件 | 12 个腿关节需用厂商工具**逐个**改成 1-6，流程与风险见 §6 Q3。未烧录时整排上电 = 6 路反馈挤进同一个 slot 3 |
| 电机侧指令超时未确认 | 厂商固件 | 指令中断后电机是否自动停机仍未确认（§6 ②）；若固件无内置超时，主机卡死时电机保持最后力矩指令，需外部看门狗兜底 |
| 无硬件闭环验证 | 全部 | 从未在真电机上运行过，首次上电建议先**卸掉轮子、架空机身、限幅降到 10%** |

---

## 8. 参考

- 手册：`关节模组使用手册（CANFD版）V1.2`，智身奇点（苏州），2026.4.22
  —— **PDF 已收档 `docs/智身奇点关节模组使用手册V1.2.pdf`**；
  P100MAX-S 阈值表（手册型号阈值章节）：p ±12.5 / v ±65 / t ±650 / KP 500 / KD 50，
  与 `ConfigureMotorTypes()` 数值一致（2026-11-24 逐项核对）
- 轮毂电机（当前主用 CANopen 协议）：完整指令集、7 步握手、术语表见
  **`docs/eyou_rp_canopen_protocol.md`**；旧私有协议转录与厂商 PDF 收档见 `docs/yiyou_wheel_protocol.md`
  （`意优RP系列行星关节CAN-FD通信协议.pdf` + `EYOU-RP关节模组用户手册V2.0-20260608-CN .pdf`，
  意优 RP 系列，额定 48V / 最大 60V）
- IMU：手册 PDF `docs/imu_cum_cn.pdf`（Hipnuc Rev 1.2），收档 `docs/ancnW1_imu_protocol.md`
- 协议章节：§3.1 力矩模型 / §3.2 帧格式 / §3.3 指令集 / §3.3.4 型号阈值表
- 仿真对照：`policy/ancnW1/base.yaml`（关节映射注释详尽）、`policy/ancnW1/robot_lab/config.yaml`（RL 侧详细的 sim2real 说明）

---

## 9. SDK 归属：哪几个文件在充当「厂商 SDK」

### 9.1 背景

rl_sar 已适配的真机都依赖厂商 SDK，统一放在 `library/thirdparty/robot_sdk/`：

| 机器人 | SDK | 形态 | 适配层行数 |
|---|---|---|:--:|
| go2 / g1 | `unitree_sdk2` | 源码子目录 | 478 / 414 |
| a1 | `unitree_legged_sdk` | `.so` + include | 321 |
| l4w4 | `l4w4_sdk` | 纯头文件（INTERFACE） | 341 |
| Lite3 | `Lite3_MotionSDK` | `.so` | — |
| agibot D1 | `libmc_sdk_zsl_1` | `.so` | — |

它们的 `rl_real_*.cpp` **只做胶水**：拿 SDK 的类型收发，再转成 rl_sar 的 `RobotCommand` / `RobotState`。典型如 go2：

```cpp
this->lowcmd_publisher.reset(
    new ChannelPublisher<unitree_go::msg::dds_::LowCmd_>(TOPIC_LOWCMD));
```

ancnW1 **没有厂商 SDK**，所以 §1 分组①那 1748 行是我们自己写的替代品 —— 它们站在厂商 SDK 的位置上。

### 9.2 分层证据：单向依赖

```
═══════ rl_sar 侧（留下来） ═══════
  src/rl_real_ancnW1.cpp     594    ← 对标 rl_real_go2.cpp (478)
  fsm_robot/fsm_ancnW1.hpp   482    ← 对标 fsm_go2.hpp
        │  #include "rl_sdk.hpp" / "fsm.hpp"
        ↓ 单向调用
═══════ 充当 SDK（可整包抽走） ═══════
  ancnW1_motor_fsm           485    ↓ include driver
  ancnW1_motor_driver        304    ↓ include can_interface
  ancnW1_can_interface       427    ← 只有 <array> <cstdint> <thread>…
```

**关键点**：这三个 `.hpp` 里**没有一个 `#include "rl_sdk.hpp"`**，全部依赖只是 C++ 标准库。这是能抽离的硬依据。

### 9.3 逐层对应到厂商 SDK

| ancnW1 文件 | 行数 | 相当于厂商 SDK 的什么 | 厂商大概率会提供吗 |
|---|:--:|---|---|
| `ancnW1_can_interface` | 427 | 通信层：对应 unitree 的 `ChannelPublisher/Subscriber`、`InitChannel()`、异步接收线程 | 较可能仍需自写（要跑在 RK3588 的 socketcan 上） |
| `ancnW1_motor_driver` | 304 | 协议层：对应 `LowCmd_/LowState_` 结构体定义 + `Crc32Core()` + 单位换算 + **型号阈值表** | **这层最可能由厂商提供** |
| `ancnW1_motor_fsm` | 485 | 设备管理：enable / disable / setZero 流程 + 故障检测 | 宇树无此层（Go2 直发 cmd 即可）；工业关节 SDK 一般会有 |

对照用的数字：

> 有 SDK 的机器人，适配层是 **321-478 行**；
> ancnW1 的适配层 **594 行**，量级相当 —— 说明胶水层没臃肿；
> 多出来的 **1748 行**，正是本该厂商提供的部分。

### 9.4 ⚠️ 注意事项：维护 SDK 层的四条铁律

守住这几条，将来抽离不需重构；一旦破戒，这一层永久沦为 rl_sar 专属代码。

1. **不许 include rl_sar 的任何头文件**
   禁止清单：`rl_sdk.hpp`、`loop.hpp`、`fsm.hpp`、`fsm_ancnW1.hpp`、`rl_real_ancnW1.hpp`、`observation_buffer.hpp`。当前三层都干净，改动时请保持。

2. **不许读 yaml 配置**
   配置（如 `torque_limits`、`fixed_kp`）必须由适配层读好后，**以结构体或函数参数传进来**。SDK 层一旦出现 `params.Get<...>()`，就绑死 rl_sar 的配置体系。

3. **不许出现 RL 概念**
   SDK 层只认 `motor_id`（1-16 物理编号），不知道 policy 顺序、不知道 action / observation。`policy ⇄ physical` 的重排属于适配层（见 §4.3）。

4. **日志只用 `std::cout` / `std::cerr`**
   不要用 rl_sar 的 `LOGGER::*`。统一用 `[CanInterface]` / `[MotorDriver]` / `[MotorFsm]` 前缀。

补充：**线程安全由 SDK 层自己保证**。can 的 per-motor 反馈缓存、MotorFsm 的 `last_fault_` 都已加锁，适配层调用时无需额外加锁；但也**不要在 200Hz 控制线程里直接调用 SDK 的阻塞式 API**。

### 9.5 何时抽离、怎么抽

**现在不要抽**：Q2 未答复，若需拆多 CAN 总线则 `motor_driver` 要重写；且从未上电验证，此刻抽离只是换个目录。

**触发条件**：真机上电跑通 + Q1/Q2 明确答复之后。

**目录层面已预分层**（2026-11-24）：底软已按 transport/joints/wheels/imu/diag 归入
`include/ancnw1/` 与 `src/ancnw1/`，将来抽仓库 = 整目录搬走，无需再理文件。

**届时操作**（约 1 小时，不动逻辑只挪位置）：

```bash
mkdir -p library/thirdparty/robot_sdk/ancnw1/{include,src}
git mv include/ancnw1/joints include/ancnw1/transport \
       library/thirdparty/robot_sdk/ancnw1/include/
git mv src/ancnw1/joints src/ancnw1/transport \
       library/thirdparty/robot_sdk/ancnw1/src/
```

```cmake
add_library(ancnw1_sdk STATIC
    library/thirdparty/robot_sdk/ancnw1/src/joints/ancnW1_motor_driver.cpp
    library/thirdparty/robot_sdk/ancnw1/src/transport/ancnW1_can_interface.cpp
    library/thirdparty/robot_sdk/ancnw1/src/joints/ancnW1_motor_fsm.cpp)
target_include_directories(ancnw1_sdk PUBLIC library/thirdparty/robot_sdk/ancnw1/include)
target_link_libraries(ancnw1_sdk PUBLIC Threads::Threads)

# rl_real_ancnW1 原先列出的这些 src/ancnw1/*.cpp 删除，改为：
target_link_libraries(rl_real_ancnW1 ancnw1_sdk)
```

**若厂商后来真给了 SDK**：优先用厂商的替换 `motor_driver`（协议层），保留自写的 `can_interface`（要上 RK3588）与 `motor_fsm`（若厂商没给）。只要新 driver 保持原有公开接口，上面两层不用动 —— 这就是当初分层的收益。

---

## 10. TCP 桥接 ancnW1_tcp_bridge（上位机对接）

### 10.1 现状：已搁置

| 项 | 说明 |
|---|---|
| 文件 | `include/ancnw1/transport/ancnW1_tcp_bridge_protocol.hpp`（498 行） |
| 编译状态 | **孤儿文件** —— 无任何 `.cpp` include 它，不参与编译链接 |
| 影响 | 对机器人行为**零影响**，不存在半成品依赖 |
| 验证 | 已用临时 round-trip 程序验证通过（见 §10.4，验证程序已删除） |

**搁置原因**：三个硬件阻塞项未解，此刻做完也只能在假数据上调。等真机跑通、确有上位机需求时再实现本体（收发线程 + 集成）。

### 10.2 架构位置与命名

```
Windows PC                              RK3588
┌──────────────┐        TCP           ┌───────────────────────────┐
│  C# 上位机    │ ←── 遥测 @200Hz ──── │  rl_real_ancnW1           │
│  （connect）  │ ── FSM/速度指令 ───→ │   └ TcpBridge（成员模块）  │
└──────────────┘                      └───────────────────────────┘
```

> ⚠️ **命名上踩过的坑：不要叫 `Server`**。`listen/connect` 只是 TCP 连接角色；**架构上它不是独立层，而是嵌在 `rl_real_ancnW1` 内的成员模块**。文件名也因此定为 `tcp_bridge` 而非 `tcp_server`。

### 10.3 为什么是二进制而非 JSON

> ⚠️ 早期注释里写的理由是"省带宽"，**这个理由是错的**：368B × 200Hz = 73.6 KB/s，千兆网毫无压力。

真正理由是两条：

1. **CPU 开销** —— 16 关节浮点打成 JSON 要逐个转字符串（每个约 10-12 字符），加 key 名后整帧膨胀到 2-3 KB，是二进制的 5-8 倍。200Hz 下 RK3588 的 ARM 核持续序列化、对端持续字符串解析，这部分开销实打实抢控制线程 CPU。
2. **浮点精度** —— `float32 → 十进制文本 → 解析回 float32` 会丢精度，除非用 `%.9g`（又把空间代价拉回来）。关节角度、力矩进了 RL 观测会被放大。

没用 protobuf 是因为要引入第三方库与 `.proto` 编译步骤，对这个固定布局偏重；没用 ROS topic 是因为上位机是 Windows C# 不跑 ROS。

> **注意区分两个概念**：「二进制」是选择，「流式粘包处理」是 TCP 的固有属性 —— 用 JSON 照样要处理粘包，只是把 `magic+CRC` 换成分隔符。

### 10.4 帧格式与已验证内容

```
┌────────┬─────┬──────┬─────┬─────┬──────────┬────────┐
│ magic  │ ver │ type │ len │ seq │ payload  │ crc16  │
│  2B    │ 1B  │  1B  │ 2B  │ 2B  │  len B   │   2B   │
└────────┴─────┴──────┴─────┴─────┴──────────┴────────┘

magic = 0xA55A（小端上线字节：5A A5）
len   = payload 字节数（不含头部与 CRC）
crc16 = CRC16-Modbus，覆盖 [magic .. payload] 全部字节
字节序 = 统一小端（与电机 CAN 协议一致；C# BinaryWriter/BinaryReader 默认即小端，无需反转）
```

命令字**按方向分区**：`0x01-0x0F` = 桥接→上位机，`0x10-0x1F` = 上位机→桥接。好处是对端收到非本方向区间的命令字可直接判为异常帧，不必等到业务层才发现"方向搞反"。

| 命令字 | 方向 | payload | 说明 |
|---|---|:--:|---|
| `kMsgRobotState` `0x01` | → 上位机 | 368 B | 关节 + IMU + 电机健康 + FSM，200Hz |
| `kMsgAck` `0x02` | → 上位机 | 2 B | 命令应答（`acked_type` 回显，便于并发时对应） |
| `kMsgCmdFsm` `0x10` | → 桥接 | 2 B | 切状态 / 急停（`stop` 优先级**高于** `target_state`） |
| `kMsgCmdVelocity` `0x11` | → 桥接 | 12 B | `vx, vy, omega` |
| `kMsgCmdPing` `0x12` | → 桥接 | 0 B | 心跳 |

遥测帧 368 B 的完整偏移表见源文件注释（与 C# `BinaryReader` 读取顺序必须逐字段一致）。

已验证（`g++ -Wall -Wextra -Wpedantic` 下头文件零警告）：

```
[OK] round-trip 正常帧
[OK] CRC 损坏被拒绝并滑窗
[OK] 半包不消耗字节        ← 关键：consumed 必须为 0，否则半包会被吃掉一截
[OK] 补齐后半包可解出
[OK] 垃圾前缀后成功重新同步
[OK] 序列化/反序列化 + 越界保护
```

### 10.5 ⚠️ 实现本体时的三条失效保护（必须做到）

C# 不调用时应当完全无感，真正要防的是"连上之后上位机崩溃 / 断网"。

**1. 网络 IO 绝不能进控制线程**
所有 `accept/recv/send` 只在独立线程里做，socket 设非阻塞。
> 违反后果：上位机断网后不再读，发送缓冲区满 → `send` 阻塞 → **200Hz 控制环卡死 → 机器人当场摔倒**。这是整个模块最致命的失败模式。

**2. 上位机指令必须带超时**
超过 500ms 没收到新指令就自动把 `commands` 清零。因此 C# 端要**持续发送**（≥50Hz，哪怕值不变），不能发一次就停。
> 违反后果：上位机发"前进 1 m/s"后掉线，机器人带着这条指令一直跑到撞墙。

**3. 本地安全永远压过远端**
键盘 / 物理急停优先级最高；TCP 下发的任何指令都不能绕过 `motor_fsm` 的故障检测。建议在 yaml 给桥接加 `enable` 开关，现场出问题能一键关掉排查。

做到这三条，桥接就是**纯旁路观察者**：连不连都不改变机器人行为，最坏只是上位机黑屏。

---

## 11. 当前进度总表

| 模块 | 状态 | 说明 |
|---|---|---|
| CAN-FD 通信 `can_interface` | ✅ 完成 | 已修 busy-loop 隐患（错误分支加退避休眠） |
| 协议编解码 `motor_driver` | ✅ 完成 | 组帧 / 解析 / 单位换算已验证；反馈按电机型号取阈值（§4.4），未知 CAN ID 有诊断日志 |
| 使能状态机 `motor_fsm` | ✅ 完成 | 已修 `AllMotorsHaveBit` 空集误判 |
| RL 适配层 `rl_real_ancnW1` | ✅ 完成 | 含 Kp 透传修正（见 §4.1） |
| RLFSM 四状态 `fsm_ancnW1` | ✅ 完成 | Passive / GetUp / GetDown / RL |
| 构建集成 | ✅ 完成 | `./build.sh -m rl_real_ancnW1` 通过 |
| IMU（Hipnuc 串口） | ✅ 代码完成 | 2026-11-10：HI91 解析 + CRC16 + 安装角补偿，见 §13.2 |
| 兜底安全看门狗 | ✅ 代码完成 | NaN / IMU 失联 / 翻倒 / RL 心跳 / 轮毂失效（12-30 补）→ 阻尼缓降，见 §13.1/§13.2 |
| 日志 / 黑匣子 | ✅ 代码完成 | 2026-11-10：统一时间戳日志 + 160 列故障快照 CSV + 5s 统计，见 §14；离线桩已验证，真机未跑 |
| height_scan（真机） | ⏸ 第一阶段恒 0 | 平地闭环可用（config.yaml 有说明）；第二阶段接深度相机 |
| TCP 协议文件 | ⏸ 搁置 | 孤儿文件，见 §10 |
| SDK 抽离 | ⏸ 待触发 | 见 §9.5 |
| CANID 烧录 | ❌ **未做** | 出厂全 0x03，需逐个烧成 1-6（Q3），台架第一件事 |
| `default_dof_pos` | ✅ 已修复 | 2026-11-11 确认 m20 残留并归零（与训练 / 仿真 / FSM 一致），见 §7 |
| **硬件闭环验证** | ❌ **未做** | **从未上电**；IMU / 相机待硬件到手 |
| `torque_limits` = 113 | ✅ 正确 | 机构/训练 effort 限幅，与 P100MAX-S 的 650 N·m 电机能力是两层，**不要合并**（§6 Q1） |
| 关节电机寻址 | ✅ 架构已解 | 12 关节拆 2 条 CAN-FD（6+6），每条一帧装满；代码已重构为双总线 |
| 意优轮毂驱动 | 🔶 新协议已实现，未真机验证 | 主用 `CanOpenWheelDriver`（`ancnW1_canopen_wheel_driver.hpp/cpp`，CANopen DS402 PV：7 步握手 + SDO 应答监听 + 0x60FF 速度广播 + 0x080 触发 + 4 路 TPDO 解析）；`YiyouWheelDriver` 保留旧协议回退；两者继承 `WheelDriverBase`，`base.yaml wheel_protocol` 切换。集成 `rl_real_ancnW1.cpp`：can2 打开失败不阻塞腿；policy 12~15 的 dq → 轮毂目标速度。完整协议见 `eyou_rp_canopen_protocol.md`，上电前核对 Q6：节点映射 / 握手应答 / 采样点 / 状态字 |

**结论**：代码链路约 95%，闭环验证 0%。严格来说 sim2real 适配**尚未完成** —— 直到有一帧真实反馈进来、且 policy 输出能驱动电机为止。

---

## 12. 后续启用清单（按依赖顺序）

1. ~~拿到厂商答复~~（Q1 / Q2 / Q3 / Q4 已关闭；Q6 缺 EDS，见 §6）
   → 剩余前置动作：用厂商工具**逐个**烧录 CANID 为 1-6（Q3 的流程）
2. ~~接 IMU~~ ✅ 驱动已写完（Hipnuc 串口协议）；剩硬件接线 + 一次性模块配置（`SERIALCONFIG 460800` + `LOG HI91 ONTIME 0.002` + `SAVECONFIG`，见 base.yaml 注释）
3. ~~按 BOM 改 `torque_limits`~~ → 已确认**保持 113**（电机能力 650 是另一层，见 §6 Q1）；`base.yaml` 的 `step_wheel_kp: 15.0 → 0.0`
4. ~~核对 `default_dof_pos`~~ ✅ 2026-11-11 已归零（m20 残留，见 §7）+ **台架试验**：卸轮子、架空机身、限幅降到 10%
   → 先验单关节使能 / 阻抗，再整机上电；看门狗触发/复位（按 5）也要在此阶段实测
5. **sim2real 调参**：`config.yaml` 的 `rl_kp` / `rl_kd` / `action_scale`
6. **第二阶段 height_scan**：深度相机 → 17×11 网格采样 → 填 `obs.height_scan`（基准 = 相对机体高度 + 0.537，clip ±1；详见 config.yaml height_scan 段注释）
7. （可选）**启用 TCP 上位机**：补 `ancnW1_tcp_bridge.{hpp,cpp}` 本体 + CMake，实现 §10.5 三条保护
8. （可选）**SDK 抽离**：按 §9.5 挪到 `library/thirdparty/robot_sdk/ancnw1/`

---

## 13. 兜底安全设计（底软）

### 13.1 分层兜底：策略崩了不能砸地

**核心原则：绝不用"直接失能"兜底。** 失能 = 关节零力矩 = 机身自由落体砸地，
对自身结构、地面、周围人员都是硬冲击。正确做法是**阻尼缓降**：
`tau = -kd·dq`，方向恒对抗当前速度，机器人柔性瘫下 —— 软着陆。

| 层 | 触发条件 | 动作 | 状态 |
|---|---|---|---|
| L0 电机层（厂商侧） | 过流/超温/通信超时（**Q6 未答复**） | 电机自保护 | ⏸ 待确认 |
| L1 电机通信层 `MotorFsm::Tick` | 使能超时 2s / 零位超时 / 状态码故障位 | 进 Fault，不再发运行指令 | ✅ 已有 |
| L2 限幅 | `clip_actions` ±18.85 / `torque_limits` / 输出幅度 | 硬截断 | ✅ 已有 |
| **L3 策略层看门狗** `CheckSafety()` | 五类崩溃（见下） | **阻尼缓降**，按 5 复位 | ✅ 2026-11-10 / 12-30 补轮毂 |

### 13.2 L3 看门狗的五类触发条件

| # | 条件 | 判定依据 | 阈值 |
|---|---|---|---|
| ① | NaN/Inf | `robot_state` 的 q/dq、`robot_command` 的 q/dq/tau 含非有限值 | 立即触发 |
| ② | IMU 失联 | `AncnW1HipnucImu::MsSinceLastFrame()` 超时 | >300ms |
| ③ | 机身翻倒 | 机体系重力 z 分量 \|gz\|=cosθ（QuatRotateInverse） | \|gz\|<0.5（倾角>60°）持续 200ms |
| ④ | RL 心跳丢失 | `RunModel`（50Hz）最近推理时刻超时 | >300ms（丢 15 个周期） |
| ⑤ | **轮毂失效** | `GetState` 缓存：任一轮 `any_fault`（0x603F/DS402 Fault 或老协议 Level2 故障）/ 掉使能（`!enabled`）/ 反馈连续超时 | 故障、掉使能立即；超时连续 4 周期=20ms（对齐 `MotorFsm::kFeedbackTimeout`），且仅 `wheel_enabled_` 后监控 |

第 ⑤ 条与腿侧 `MotorFsm` 的 Fault 语义对齐：单轮失效后其余三轮继续推着机身会跛行带翻，故整机进阻尼缓降（其余腿 `-kd·dq`、其余轮 `dq=0`）；故障轮本身已由电机自保护停机，真正要停的是其余健康轮腿。

**日志口径**：`GetState` 每周期汇总**全部**失效节点，故障/掉使能（带 `0x603F` 故障码与 `status`）优先于超时、两类可同时报出；超时列出节点 ID 与个数。例如整条 can2 掉线时日志为「轮毂反馈超时：节点 1,2,3,4（共 4 个，连续 4 周期=20ms）」，不会只报最后一个节点而误读成单轮故障；节点 ID ↔ 轮位见 §12（`1/2/3/4` = FL/FR/HL/HR）。按 5 解除；若故障未排除，解除后下一周期会再次触发（与腿侧需 `ClearFault()` 才能重试同理）。

设计原则：**宁可误触发缓降，不可漏触发砸地。**

### 13.3 触发后的行为与恢复

1. `EngageSafety()` 打印 `⚠ SAFETY ENGAGED: <原因>`（一次性）；
2. 此后每 200Hz tick，`OverwriteToDampingCommand()` 在 `SetCommand` 之前覆盖指令：
   - 腿：kp=0、tau = -fixed_kd·dq（base.yaml 的 fixed_kd=20/20/6，dq=5rad/s → 100N·m，
     逼近 torque_limits=110，上板前需实测确认缓降不冲击关节，见 §12 变更记录与 version.yaml）
   - 轮：速度指令归零（电机内部速度环刹车）
   - 每 2s 打印一次 `[ancnW1] SAFETY damping descent active — press 5 to release`
3. **恢复**：按键盘 `5`（空闲键位，不与 0/1/2/3/4/9 状态键冲突）解除安全态，
   FSM 在下一次状态键按下时正常接管（按 0 → GetUp 重新起身）。
   恢复时机由操作者判断 —— 机器人缓降到位后再按。

### 13.4 IMU 驱动（Hipnuc 超核电子，RS-485 物理层）

- 协议：《指令与编程手册 imu_cum_cn Rev 1.2》，CH0X0/HI04/HI12/HI13/HI14/HI50 系列
- 帧格式 `5A A5 | len(2B LSB) | CRC16(2B LSB) | payload`；CRC16-CCITT（poly 0x1021）
- HI91 浮点帧（82B/帧含帧壳，本项目唯一使用），单位换算见 `ancnW1_imu_protocol.md`
- RS-485 半双工：驱动 `O_RDONLY` 只收不发，无方向切换问题；
  一次性配置（`SERIALCONFIG 460800` + `LOG HI91 ONTIME 0.002` + `SAVECONFIG`）
  用 PC + USB-RS485 适配器发给模块
- 布线：A/B 双绞 + 120Ω 端接（短线可省）；**必须共地**，否则 `bad_frame_count_` 持续增长
- 自检：启动 300ms 内无帧 → `no frame received` 告警；运行期 >200ms 无更新 → `data stale` 告警

### 13.5 height_scan 真机数据来源（两阶段）

- **第一阶段（当前）**：恒 0 = 平地语义（`InitObservations` 初始化后无人更新）。
  m20 实测确认本 checkpoint 的基准是"世界绝对高度、平地 ≈ 0"，
  零填充恰是平地的正确观测值，**平地闭环无需重训**。
  边界：策略看不到真实地形，上台阶/斜坡必踩空。
- **第二阶段**：深度相机（30fps，USB3）→ 深度图反投影 → 剔除自遮挡 → 外参变换到机体系
  → 按 GridPatternCfg(0.1, [1.6, 1.0]) 采样 17×11 网格 → 每格取最低点
  → 基准换算 = 相对机体高度 + 标称站立高度 0.537（无需全局定位）→ clip ±1。
  建议做成独立 `ancnW1_height_scan_camera.{hpp,cpp}`，处理压在 10ms 内
  （直接在深度图上按网格投影采样，不做全量点云）。

---

## 14. 日志与黑匣子（可观测性）

### 14.1 三层设计

| 层 | 产物 | 采样/触发 | 用途 |
|---|---|---|---|
| **L1 事件日志** | `logs/ancnW1_<时间戳>.log` | 事件驱动 | 人看：状态转移、故障、限流告警 |
| **L2 黑匣子** | `logs/blackbox_<时间戳>_<原因>.csv` | 100Hz 采样，**仅故障/退出时落盘** | 机器看：故障前后全量时序 |
| **L3 周期统计** | 同一日志文件里的 `[STATS]` 行 | 每 5s | 预警：丢帧率、反馈年龄、周期抖动 |

日志格式（终端带颜色，文件纯文本）：

```
2026-11-10 14:32:01.234 [WARN ] [CAN] bus0 (can0) send failed, err_count=17
└──── 墙上时间(毫秒) ────┘ └级别┘ └模块┘ └──────── 内容 ────────┘
```

模块标签：`ROBOT` 装配层 / `FSM` 电机状态机 / `CAN` 总线 / `IMU` / `BB` 黑匣子 /
`STATS` 统计 / `MAIN` 进程。

- 每行写完立即 flush —— 崩溃/断电时最后几行不会丢在缓冲区里，而那恰恰是最需要的
- 单文件 32MB 自动轮转（`ancnW1_<时间>_1.log`）
- 200Hz 路径上的告警**一律走限流宏**（`ANCN_WARN_EVERY`），否则一旦出错就是
  每秒数百行，写盘开销反过来加剧控制周期抖动
- 信号处理函数只用 `write()`（async-signal-safe），日志器内部还有重入保护，
  避免"Ctrl+C 按下没反应"（信号打断持锁线程导致死锁）

### 14.2 启动快照

启动时打印一次（`LogStartupSummary()`），是接线核对的第一手证据：

- 关节数（腿/轮）、每条总线的接口名与开关状态
- `map policy[i] -> canN motor M` 共 12 行 —— **换线后先看这 12 行**
- 反馈超时阈值（运行期 20ms / 过渡期 200ms）、电机阈值占位值、IMU 端口与波特率

### 14.3 黑匣子 CSV 列定义

宽表、固定 160 列（16 关节；轮毂未实现时补 0），pandas / Excel 直接读：

| 列 | 含义 |
|---|---|
| `t_ms` | 单调时钟毫秒（算间隔，不受校时影响） |
| `wall_ms` | 墙上时钟毫秒（与视频/外部日志对齐） |
| `after_trigger` | 1 = 故障之后（含当拍），0 = 故障之前 |
| `safety` | 1 = 安全看门狗已触发（阻尼缓降中） |
| `fsm0` / `fsm1` | 两条总线电机状态机：0 Disabled / 1 Enabling / 2 Enabled / 3 Disabling / 4 Zeroing / 5 Fault |
| `quat_w,x,y,z` | 姿态四元数（w 在前） |
| `gyro_x,y,z` | 机体系角速度 rad/s |
| `accel_x,y,z` | 机体系加速度 m/s² |
| `jN_q` `jN_dq` `jN_tau_est` | 关节 N 的反馈：位置 rad / 速度 rad/s / 力矩 N·m |
| `jN_q_cmd` `jN_dq_cmd` `jN_kp` `jN_tau_cmd` | 下发给关节 N 的指令 |
| `jN_status` | 电机状态字节：bit1 过压 / bit2 过流 / bit3 过温 / bit4 过速 / bit5 编码器 / bit6 欠压 |
| `jN_age_ms` | 反馈年龄；**65535 = 从未收到该电机反馈** |

`N` 为 policy 顺序 0-15（0-11 腿，12-15 轮）。出现 `nan` 说明策略输出或传感器已坏——
这是**有价值的信号**，黑匣子刻意不做过滤。

### 14.4 常见问题的定位路径

| 现象 | 看什么 |
|---|---|
| 某关节不动 / 报 `CommTimeout` | 日志 `[FSM] motor N feedback ...`；CSV 里 `jN_age_ms` 是 65535（从未通）还是突然变大（掉线） |
| 机器人突然软掉 | 日志 `[ROBOT] SAFETY ENGAGED: <原因>`；CSV 取 `after_trigger=1` 前后，看 `quat`/`gyro`/`tau_cmd` |
| 走起来发飘 / 腿乱蹬 | 先核对启动快照 12 行 `map policy[i] -> ...`；再看 CSV 里 `jN_q` 与 `jN_q_cmd` 是否同一条腿 |
| 周期性抖动 / 卡顿 | `[STATS] ctrl ...Hz period max=...ms overrun=x/y` —— overrun 增长即有周期超时 |
| 总线丢帧 / 发送失败 | `[STATS] busN tx= rx= err= age_max=`；err 增长或 age_max 逼近 20ms |
| 故障类型对不上 | 黑匣子文件名带首因（`fsm_fault_b0_m3_t4` = bus0/电机3/故障码4），Fault 后 Tick 不再重复检测，首因不会被 CommTimeout 覆盖 |

### 14.5 使用建议

- 台架/首次上电：`base.yaml` 的 `log_dir` 指向大容量分区，保留全部文件
- 每次实验把 `blackbox_*.csv` 与视频同名归档；事后先看日志 `[STATS]` 有无异常，
  再按 `after_trigger` 切故障段
- `pandas.read_csv("blackbox_xxx.csv")` 直接可用；列数固定，多文件可拼接
