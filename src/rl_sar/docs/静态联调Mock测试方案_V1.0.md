# 防爆轮足机器人静态联调（Mock）测试方案

> ℹ️ **历史归档（V1.0）**：本文轮毂部分基于**旧私有协议**（`yiyou_wheel_protocol.md`，12B 应答帧 / 8B PV 指令）。
> 轮毂现已切换新 CANopen 协议，新协议与联调说明见 `eyou_rp_canopen_protocol.md`；本文正文保留作为当时测试记录，未改写。

对应文档：《防爆轮足机器人软件静态联调测试规范》V1.0
编制日期：2026-12
原则：**主控业务代码零改动**，全部模拟通过 Linux 内核设施（vcan / pty）+ 独立测试资产实现。

---

## 1. 总体思路

主控程序通过 SocketCAN 打开 CAN 接口、termios 打开串口，且接口名/串口全部可配置：

| 配置项 | 默认值 | Mock 值 | 代码位置 |
|---|---|---|---|
| `joint_can_ifs` | `can0, can1` | `vcan0, vcan1` | `rl_real_ancnW1.cpp:128` |
| `wheel_can_if` | `can2` | `vcan2` | `rl_real_ancnW1.cpp:155` |
| `imu_port` | `/dev/ttyUSB0` | pty 从设备 | `rl_real_ancnW1.cpp:428` |

因此 Mock 架构为三层替换：

```
物理层        can0/can1/can2 + RS-485        ← 被替换
内核虚拟层    vcan0/vcan1/vcan2 + pty 对      ← 内核提供，无需改码
注入与验证层  注入器（模拟电机/IMU）+ 抓包比对 ← 本次需开发的测试资产
```

被测程序视角与真机完全一致：它仍然"以为"自己在跟 12 个腿电机、4 个轮毂、1 个 IMU 通信。

## 2. 环境搭建（脚本 `mock_env_setup.sh`）

```bash
# 三路虚拟 CAN（内核模块 vcan 支持 CAN-FD 帧）
modprobe vcan
for i in 0 1 2; do
  ip link del vcan$i 2>/dev/null
  ip link add vcan$i type vcan
  ip link set vcan$i up
done

# 虚拟串口对：/tmp/imu_master(注入端) ↔ /tmp/imu_slave(主控程序打开)
socat -d -d pty,raw,echo=0,link=/tmp/imu_master pty,raw,echo=0,link=/tmp/imu_slave &
```

- vcan 不需要 bitrate 配置（无真实仲裁），CAN-FD 64 字节帧可直接收发
- pty 上 termios 波特率设置无实际效果但无害，主控照常以 460800 打开
- 抓包统一 `candump -L vcanX`（log 格式，带时间戳，可回放比对）

## 3. 配置切换（`base_mock.yaml`）

复制 `policy/ancnW1/base.yaml` 为 `base_mock.yaml`，仅改通信段：

```yaml
joint_can_ifs: [vcan0, vcan1]
wheel_can_if: vcan2
imu_port: /tmp/imu_slave
```

启动主控程序时指定该配置，其余参数（电机映射、阈值、模型路径）与真机完全一致，保证被测逻辑不走样。

## 4. 注入器设计（模拟"外设"）

三路注入器独立进程，可用场景参数统一编排。核心原则：**注入器按协议文档逐字节构造报文，与主控解码互为镜像**——编码侧用协议文档/收档 md 的映射常数，不引用主控代码，避免"自己验证自己"。

### 4.1 `inject_legs.py`（vcan0 / vcan1，智身奇点协议）

- 周期 500 Hz，每通道 6 个电机反馈帧（ID=1~6，CAN-FD 64 字节，小端）
- 反馈帧按手册 §3.3.2 编码：状态字 + 角度/速度/力矩 16 位线性映射原始值
- 映射区间与 `base.yaml` 的 `joint_*_min/max` 一致（当前 ±12.5 / ±65 / ±650）
- 场景参数：
  - `normal`：按正弦慢摆注入连续运动反馈
  - `zero`：全零位帧（角度编码中点值，用于协议核对基准）
  - `out_of_range`：注入超限角度（如 3.0 rad 原始编码）
  - `fault_code`：置位过温/过流故障位
  - `freeze`：**停止注入**（断线保护用例）
  - `jitter`：注入延迟抖动（并发隔离用例）

### 4.2 `inject_wheels.py`（vcan2，意优协议）

- 按意优协议反馈帧格式构造（PV 模式反馈，12/16 bit 位域，跨字节拼接）
- 映射区间取意优 Pn3 出厂值口径（与 `base.yaml` 轮毂区间一致）
- 场景：`normal` / `over_speed`（超速故障位）/ `freeze`
- 注意：**不得复用 legs 注入器的偏移表**（规范 3.3.2 明确要求，两协议位域不同）

### 4.3 `inject_imu.py`（pty，HI91 @100 Hz）

- 帧结构按 `docs/ancnW1_imu_protocol.md`：帧头 `5A A5` + 长度 + HI91 数据包（欧拉角/角速度）+ CRC16-CCITT（poly 0x1021，初值 0，无反射——与主控 `Crc16()` 同型）
- 场景参数：
  - `normal`：静止姿态（roll=pitch=0）+ 微幅晃动
  - `tilt`：注入俯仰/横滚 > 45°（姿态保护用例，可设 50°/70° 两档）
  - `crc_bad`：发送 CRC 篡改帧（验证丢弃与 bad_frame 计数）
  - `freeze`：停止发送（IMU 失联用例）

### 4.4 场景编排器 `run_scenario.sh`

按用例串起"起环境 → 起注入器（带场景）→ 起主控 → 采 candump/日志 → 停止归档"，保证每次执行环境一致（规范 6.3）。

## 5. 验证工具（`verify_frames.py`）

规范要求"逐字节核对"，人工看 hex 效率低且易漏。做一个自动比对器：

- 输入：`candump -L` 抓包文件 + 用例预期描述（JSON：电机号、目标角度、期望各字段原始编码）
- 输出：逐字段 PASS/FAIL + 差异字节定位
- 检查项直接对应规范 3.3.1/3.3.2：帧长 64、小端序、偏移表、位域拼接、零位编码、无空洞无重叠
- 抓包文件即交付物（规范 5.2），比对输出贴进测试报告

## 6. 用例 → 工具映射（规范表 4 的 9 条）

| # | 用例 | 执行方式 | 留档 |
|---|---|---|---|
| 1 | 实时性与内存 | 全通道 normal 注入，主控跑 30 min，`pidstat -d` + 逐周期耗时日志 | 耗时/内存曲线 |
| 2 | 推理耗时 | IMU+关节固定输入驱动推理，打印单帧耗时 | 耗时分布 |
| 3/4 | can0/can1 协议拼装 | 注入 `zero` + `normal`，candump 抓两路，verify_frames 逐字节比对 | 抓包+比对输出 |
| 5 | can2 协议拼装 | 同上，用意优偏移表 | 抓包+比对输出 |
| 6 | IMU 解析 | `normal` + `crc_bad` + 帧错位序列 | 日志 bad_frame 计数 |
| 7 | 总线并发隔离 | 四路 500 Hz 并发 30 min，中途 vcan0 冻结注入 5 s，观察其余三路 | 抓包时间轴 |
| 8 | 通讯超时保护 | 逐路 `freeze`（四路各一次），测断线→切阻尼下发时间 | 抓包时间戳差 |
| 9 | 姿态超限保护 | IMU `tilt` 场景 | 抓包+状态记录 |

## 7. 预期暴露的偏差（提前声明，避免验收时扯皮）

静态联调会直接撞上代码现状与规范 V1.0 的口径差异，先列出来：

| 规范要求 | 代码现状 | 处理建议 |
|---|---|---|
| 断线 10 ms 内切阻尼 | 反馈超时判定 20 ms | 改码或修订规范，二选一，验收前定 |
| 姿态 >45° 立即急停 | 倾角 >60° 持续 200 ms 去抖后阻尼 | 同上；`tilt` 场景需注入 >60° 才能触发现行代码 |
| 目标角度连续无跳变 | SR-03 斜坡限幅已实现（SetCommand 入口，`leg_q_ramp_rate` 10 rad/s / `wheel_dq_ramp_accel` 20 rad/s²） | 用例 2/9 可直接验收；阶跃应被摊平为 ≤0.05 rad/周期（腿）的斜坡 |
| 输出落 ±2.5 rad | 打包区间 ±12.5（电机量程），无 ±2.5 二次限幅 | 同上 |
| "向三路 CAN 切阻尼" | 腿=Kp0/Kd 阻尼、轮=速度置零 | 概念对齐：轮毂无 Kp/Kd，切阻尼等价于刹车，验收口径需注明 |

另注意：**用例 1 要求注入脚本自身不引入抖动**——注入器建议设 `SCHED_FIFO` 实时优先级（或至少记录其抖动作为背景噪声），否则 vcan 注入脚本的调度抖动会污染主控周期统计。

## 8. 开发清单与顺序

| 序 | 资产 | 工作量 |
|---|---|---|
| 1 | `mock_env_setup.sh` + `base_mock.yaml` | 0.5 天 |
| 2 | `inject_legs.py` / `inject_wheels.py` / `inject_imu.py` | 2~3 天（协议编码对齐占大头） |
| 3 | `verify_frames.py` | 1 天 |
| 4 | `run_scenario.sh` + 记录模板 | 0.5 天 |
| 5 | （视偏差处理决定）10 ms 看门狗 / 45° 阈值 / 斜坡限幅改码 | 另行评估 |

执行顺序照规范 6.1：**先协议核对（3/4/5/6）→ 并发隔离（7）→ 实时性（1/2）→ 保护逻辑（8/9）**。

依赖：RK3588 板卡需内核加载 vcan 模块、安装 can-utils / socat / python-can；若板上无 RT 内核，用例 1 的周期确定性结论需注明环境差异。
