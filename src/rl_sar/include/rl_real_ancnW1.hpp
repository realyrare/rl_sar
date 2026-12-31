/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 真机 RL 节点
 * ----------------------------------------
 * 继承 RL 基类，实现 GetState / SetCommand / RunModel。
 *
 * 硬件（2026-11-10 架构定型）：
 *   - 12 个智身新创关节电机 → **2 条 CAN-FD**（每条 6 个，恰好一帧 6 槽位，解决 Q2）
 *   - 4 个意优轮毂电机 → **第三路 CAN-FD can2**（新 CANopen DS402 PV 主用，
 *     见 docs/eyou_rp_canopen_protocol.md 与 ancnW1_canopen_wheel_driver.hpp；
 *     旧私有协议 yiyou_wheel_protocol.md 保留回退，由 base.yaml wheel_protocol 切换）
 *   - IMU：Hipnuc 超核电子 CH0X0/HI 系列模块，**RS-485** 物理层 + 原生串口协议
 *     （协议见 include/ancnW1_imu_hipnuc.hpp，手册《imu_cum_cn Rev 1.2》）
 *
 * 总线拓扑：
 *   can0 (CAN-FD, 1M/5M) ── 关节 1~6   （policy 0~5， 建议 FL+FR）
 *   can1 (CAN-FD, 1M/5M) ── 关节 7~12  （policy 6~11，建议 HL+HR）
 *   can2 (CAN-FD, 1M/5M, 采样点0.75) ── 意优轮毂 1~4（policy 12~15，CANopen PV）
 *   /dev/ttyUSB* (RS-485) ── IMU
 *
 * 轮毂上电前待核对（README §6 Q6 / eyou_rp_canopen_protocol.md §7）：
 *   - 节点 ID 1~4 ↔ FL/FR/HL/HR 映射、7 步握手 SDO 应答、采样点 0.75、状态字 0x6041
 */

#ifndef RL_REAL_ANCNW1_HPP
#define RL_REAL_ANCNW1_HPP

#include "rl_sdk.hpp"
#include "observation_buffer.hpp"
#include "loop.hpp"
#include "fsm_ancnW1.hpp"

#include "transport/ancnW1_can_interface.hpp"
#include "joints/ancnW1_motor_driver.hpp"
#include "wheels/ancnW1_wheel_driver_base.hpp"
#include "wheels/ancnW1_wheel_driver.hpp"
#include "wheels/ancnW1_canopen_wheel_driver.hpp"
#include "imu/ancnW1_imu_hipnuc.hpp"
#include "joints/ancnW1_motor_fsm.hpp"
#include "diag/ancnW1_blackbox.hpp"
#include "diag/ancnW1_log.hpp"

#include <array>
#include <atomic>
#include <memory>
#include <mutex>

namespace ancn_w1
{

/**
 * @brief ancnW1 真机 RL 节点
 *
 * 启动流程：
 *   1. 构造 → 读 yaml → 加载 FSM → 打开 CAN 接口 → 配置电机类型表 → 启动接收线程
 *   2. 等 100ms 让反馈填充 → 调 motor_fsm_.Enable() 异步发起使能
 *   3. 等 motor_fsm_.State() == Enabled（用户在键盘按 'M' 也可触发）
 *   4. 进入主循环：
 *        loop_keyboard (50Hz)  → 处理键盘输入
 *        loop_control (200Hz)  → GetState + MotorFsm::Tick + SetCommand
 *        loop_rl      (50Hz)   → Forward + 决策 + ComputeOutput
 *
 * 线程模型：
 *   - 主线程：3 个 LoopFunc 协作
 *   - CanInterface 后台线程：持续接收反馈
 *   - HipnucImu 后台线程：串口收帧 + CRC 校验 + 安装角补偿
 */
class RL_Real_AncnW1 : public RL
{
public:
    RL_Real_AncnW1(int argc, char **argv);
    ~RL_Real_AncnW1();

    /// 启动所有循环（构造完成后调用）
    void Run();

private:
    // ===== 总线拓扑常量 =====
    /// 12 关节分 2 条 CAN-FD，每条 6 个电机 —— 单帧 6 槽位刚好装满，
    /// 不存在"第 2 帧被同一批电机重复接收"的寻址问题（README §6 Q2 已解决）
    static constexpr int kJointBusCount = 2;
    static constexpr int kJointsPerBus = 6;
    static constexpr int kNumLegJoints = kJointBusCount * kJointsPerBus;  // 12

    // ===== RL 接口实现 =====
    std::vector<float> Forward() override;
    void GetState(RobotState<float> *state) override;
    void SetCommand(const RobotCommand<float> *command) override;

    // ===== 控制循环 =====
    void RobotControl();
    void RunModel();

    // ===== IMU（Hipnuc 串口驱动，见 ancnW1_imu_hipnuc.hpp） =====
    /// 打开串口、启动接收线程；参数来自 base.yaml 的 imu_port/imu_baud/imu_mount_rpy_deg
    bool InitImu();
    /// 从 IMU 驱动取最新帧写入 imu_quat_/imu_gyro_/imu_accel_（线程安全）
    void UpdateImuData();

    // ===== 电机命令组装辅助 =====
    /// 把 RobotCommand（policy 顺序）的 12 个腿关节拆成 2 帧（每条 CAN-FD 6 个槽位）
    /// 轮毂走 CANopen，不在此处组帧（见 WheelCommandStub）
    void AssembleRunFrames(
        const RobotCommand<float> *command,
        std::array<std::array<uint8_t, CanInterface::kMaxFrameLen>, kJointBusCount> *frames,
        uint16_t msgid);

    /// 轮毂指令下发：PV 速度模式（0x80+N float）—— policy 12~15 的 dq 直接映射
    /// （MIT 广播为调试/降级档，见 ancnW1_wheel_driver.hpp）
    void SendWheelCommands(const RobotCommand<float> *command);

    /// SR-03 目标量斜坡限幅：对指令副本的腿目标角 / 轮目标速度做每周期步长钳位
    /// （速率 × dt；入口在 SetCommand，兜住 RL / FSM 切换 / 键盘所有路径的阶跃）
    void ApplyTargetRamp(RobotCommand<float> *command);

    /// policy 顺序的腿关节索引 → (总线索引, 电机 ID)；来自 base.yaml 的 leg_motor_map
    void PolicyLegToBusMotor(int policy_idx, int *bus, uint8_t *motor_id) const;

    /// 配置电机类型表（BOM 确认后填具体型号；目前全部用通用阈值）
    void ConfigureMotorTypes();

    // ===== 兜底安全看门狗（详见 docs/README_ancnW1.md §13） =====
    /// 每 tick 检查五类崩溃条件：NaN / IMU 失联 / 机身翻倒 / RL 推理心跳丢失 / 轮毂失效
    void CheckSafety();
    /// 进入安全态：置标志、打印原因（之后每 tick 覆盖为阻尼缓降指令）
    void EngageSafety(const std::string &reason);
    /// 把 robot_command 覆盖为"阻尼缓降"指令（不是失能！失能=自由落体砸地）
    void OverwriteToDampingCommand();

    bool safety_engaged_ = false;      ///< 安全态标志（触发后保持，按数字键复位）
    std::string safety_reason_;        ///< 触发原因（打印与日志）
    int tilt_counter_ = 0;             ///< 倾角超限连续计数（防瞬时误触发）
    int64_t last_rl_update_ms_ = -1;   ///< 最近一次 RunModel 推理完成时刻（RL 心跳）
    int64_t safety_last_log_ms_ = 0;   ///< 安全态周期性日志的节流
    int64_t fault_log_ms_ = 0;         ///< 电机故障告警日志的节流（Fault 态每周期都进故障分支，不节流会刷屏）

    // ===== 可观测性（README §14：事件日志 / 黑匣子 / 周期统计）=====
    /// 每控制周期开头调用：周期抖动统计、黑匣子采样、故障触发、5s 摘要
    /// @note 必须放在 RobotControl 最前面 —— 故障路径会提前 return，
    ///       若放在末尾，恰恰在最需要留证据的时候不会执行
    void UpdateObservability(int64_t now_us);
    /// 用当前状态/指令/反馈组装一帧黑匣子数据
    void BuildBlackboxFrame(BlackboxFrame *f);
    /// 启动时打印一次接线与配置快照（核对 leg_motor_map 用）
    void LogStartupSummary();
    /// 每 5s 打印一次运行统计（总线计数、反馈年龄、周期抖动、IMU）
    void LogPeriodicStats(int64_t now_ms);

    Blackbox blackbox_;                                  ///< 故障前后状态快照
    std::array<uint8_t, kNumLegJoints> motor_status_{};  ///< policy 序：最近一帧状态字节
    std::array<uint16_t, kNumLegJoints> motor_age_ms_{}; ///< policy 序：反馈年龄（65535=从未收到）

    int64_t last_control_us_ = 0;       ///< 上次进入 RobotControl 的时刻（测真实周期）
    int num_dofs_ = 0;                  ///< 缓存 num_of_dofs（200Hz 路径上不重复查 YAML）
    double control_dt_ms_ = 5.0;         ///< 缓存标称控制周期（ms），用于超时判定
    int64_t stats_window_start_ms_ = 0; ///< 当前统计窗口起点
    uint64_t stats_control_count_ = 0;  ///< 窗口内控制周期数
    double stats_period_sum_ms_ = 0.0;  ///< 周期累加（算平均）
    double stats_period_max_ms_ = 0.0;  ///< 窗口内最大周期
    uint64_t stats_overrun_ = 0;        ///< 周期超过 1.5 倍标称值的次数
    uint64_t stats_send_fail_ = 0;      ///< 发送失败累计
    bool blackbox_triggered_ = false;   ///< 本次运行是否已触发过导出

    // ===== 硬件 =====
    std::array<std::unique_ptr<CanInterface>, kJointBusCount> can_fd_;  ///< can0 / can1
    std::array<std::unique_ptr<MotorFsm>, kJointBusCount> motor_fsm_;   ///< 每条总线一套状态机
    MotorDriver driver_;           ///< 电机协议封装（两条总线共用阈值表：ID 1~6 同型号假设）
    std::unique_ptr<AncnW1HipnucImu> imu_;  ///< Hipnuc RS-485 IMU（含接收线程）

    // ===== 轮毂（can2，见 wheel_driver_base.hpp；按 wheel_protocol 二选一）=====
    std::unique_ptr<CanInterface> wheel_can_;      ///< 第三路 CAN-FD（can2）
    std::unique_ptr<WheelDriverBase> wheel_driver_;///< 统一驱动接口（canopen / yiyou_legacy）
    bool wheel_can_opened_ = false;                ///< can2 打开成功（失败不阻塞腿关节）
    bool wheel_enabled_ = false;                   ///< 已广播使能

    // ===== 轮毂失效监控（与腿 MotorFsm 对等的故障/超时闭环，供 CheckSafety 第 ⑤ 条）=====
    // 由 GetState 每周期更新、CheckSafety 消费，同在 RobotControl 主线程顺序执行，无需加锁。
    // 判据（对齐腿侧即时 Fault，不做长去抖）：任一轮 any_fault / 掉使能(非 enabled) /
    // 反馈连续超时。连续超时计数阈值 = kFeedbackTimeout(20ms)/5ms = 4 周期，
    // 既覆盖握手后头几个周期 TPDO 未到的启动窗口，又与腿侧 20ms 超时口径一致。
    std::array<int, 4> wheel_fb_miss_cnt_{};       ///< 各轮连续反馈超时周期数
    bool wheel_fault_detected_ = false;            ///< 本周期是否检测到任一轮毂失效
    std::string wheel_fault_reason_;               ///< 汇总全部失效节点的描述（故障/掉使能带故障码，超时列 ID+个数，供安全态日志）

    /// 缓存 base.yaml 的 leg_motor_map（policy 0~11 → {总线索引, 电机 ID}）。
    /// 构造时读一次：GetState/SetCommand 都在 200Hz 热路径上，不能每 tick 解析 YAML。
    std::vector<std::vector<int>> leg_motor_map_;
    std::vector<int> wheel_node_ids_;       ///< 轮毂设备 ID 1~4（缓存，policy 12~15 对应）

    // ===== SR-03 目标量斜坡限幅（评审意见 R11 口径：速率 × dt(5ms) = 每周期步长）=====
    std::array<float, kNumLegJoints> last_leg_q_{};  ///< 上周期实际下发的腿目标角（斜坡起点）
    std::array<float, 4> last_wheel_dq_{};           ///< 上周期实际下发的轮目标速度
    bool ramp_initialized_ = false;                  ///< 首周期以当期指令为斜坡起点，不做钳位
    float leg_q_ramp_rate_ = 0.f;                    ///< 腿目标角速率上限 rad/s（0=关闭）
    float wheel_dq_ramp_accel_ = 0.f;                ///< 轮目标速度加速度上限 rad/s²（0=关闭）
    float control_dt_s_ = 0.005f;                    ///< 缓存标称控制周期（s），热路径不查 YAML
    std::vector<int> wheel_indices_;                 ///< 缓存 wheel_indices（policy 序 12~15）

    // ===== 控制循环 =====
    std::shared_ptr<LoopFunc> loop_keyboard_;
    std::shared_ptr<LoopFunc> loop_control_;
    std::shared_ptr<LoopFunc> loop_rl_;

    // ===== IMU 缓存 =====
    std::mutex imu_mtx_;
    float imu_quat_[4] = {1.0f, 0.0f, 0.0f, 0.0f};   ///< w, x, y, z
    float imu_gyro_[3] = {0.0f, 0.0f, 0.0f};          ///< rad/s
    float imu_accel_[3] = {0.0f, 0.0f, 0.0f};         ///< m/s^2

    // ===== 帧 ID 计数器 =====
    uint16_t msgid_counter_ = 0;

    // ===== 启动状态 =====
    bool can_opened_ = false;
    bool imu_initialized_ = false;
};

}  // namespace ancn_w1

#endif  // RL_REAL_ANCNW1_HPP
