/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 电机初始化状态机
 * ----------------------------------------
 * 封装"使能 → 运行 → 失能 → 设零位"的状态转换逻辑。
 *
 * 状态转换图：
 *   Disabled ──Enable()──> Enabling ──all enabled──> Enabled
 *   Enabled  ──Zero()───> Zeroing   ──done─────────> Enabled
 *   Enabled  ──Disable()─> Disabling ──all disabled─> Disabled
 *   *        ──fault───> Fault        ──ClearFault()──> Disabled
 *
 * 安全设计：
 *   - 使能前必须收到每个电机的 bit0=1 才进 Enabled
 *   - 任何电机出现 bit1~bit6 任一故障 → 立即进 Fault
 *   - 反馈超时（运行期 >20ms 未更新 / 过渡期 >200ms）→ 进 Fault
 *   - Fault 状态下不再发任何运行指令（防止故障电机被持续驱动）
 *
 * 依赖：
 *   - CanInterface（接收反馈、发送指令）
 *   - MotorDriver（组帧）
 */

#ifndef ANCNW1_MOTOR_FSM_HPP
#define ANCNW1_MOTOR_FSM_HPP

#include <array>
#include <cstdint>
#include <chrono>
#include <mutex>

#include "transport/ancnW1_can_interface.hpp"
#include "joints/ancnW1_motor_driver.hpp"

namespace ancn_w1
{

/// 电机状态机状态
enum class MotorFsmState
{
    Disabled,   ///< 初始/失能态：未发送使能指令，或全部电机 bit0=0
    Enabling,   ///< 已发出使能帧，等待 bit0=1
    Enabled,    ///< 所有电机使能，可以发运行指令
    Disabling,  ///< 已发出失能帧，等待 bit0=0
    Zeroing,    ///< 已发出设零位帧（手动流程，短暂状态）
    Fault,      ///< 检测到故障，停止一切输出
};

/// 故障类型（用于上报上层）
enum class MotorFault : uint8_t
{
    None = 0,
    Overvoltage = 0x02,
    Overcurrent = 0x04,
    Overtemperature = 0x08,
    Overspeed = 0x10,
    EncoderFault = 0x20,
    Undervoltage = 0x40,
    CommTimeout,  ///< 通信超时（非状态码 bit，来自应用层判断）
    EnableTimeout,   ///< 使能握手超时（2s 内未全部 bit0=1）
    DisableTimeout,  ///< 失能握手超时（2s 内未全部 bit0=0）
};

/// 故障记录（最近一次）
struct MotorFaultRecord
{
    uint8_t motor_id = 0;       ///< 故障电机 ID
    MotorFault type = MotorFault::None;  ///< 故障类型
    uint64_t timestamp_us = 0;   ///< 故障发生时刻（steady_clock 微秒）
};

/**
 * @brief 电机初始化状态机
 *
 * 用法（控制循环中每 dt 调用一次 Tick）：
 *   MotorFsm fsm(&can, &driver);
 *   fsm.SetMotorIds({1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16});  // 物理电机 ID 列表
 *   fsm.Start();  // 触发 Disabled → Enabling
 *
 *   while (running) {
 *       fsm.Tick();
 *       if (fsm.State() == MotorFsmState::Enabled) {
 *           // 安全发运行指令
 *       }
 *       if (fsm.State() == MotorFsmState::Fault) {
 *           // 报警，等待人工处理
 *       }
 *   }
 */
class MotorFsm
{
public:
    /// 运行期反馈超时：Enabled 状态下超过此时长没有新反馈 → 报 CommTimeout 故障
    ///
    /// @note 为什么是 20ms：控制周期 5ms（200Hz），20ms = 4 个周期。
    ///       容得下偶发丢帧（CAN 抖动、单帧重传），又能在 4 个周期内发现掉线。
    ///       原先的 100ms 意味着用 20 个周期的陈旧 q/dq 算力矩，真机上太晚：
    ///       腿已经落到目标位置之下，控制器还在朝旧误差方向加力。
    static constexpr std::chrono::milliseconds kFeedbackTimeout{20};

    /// 过渡期反馈宽限：Enabling / Disabling / Zeroing 状态下使用
    ///
    /// @note 这些阶段电机可能刚上电、总线刚 `ip link up`，
    ///       若同样用 20ms 会因上电瞬态误报故障，因此放宽到 200ms。
    ///       一旦进入 Enabled（真正开始出力），立刻切回严格阈值。
    static constexpr std::chrono::milliseconds kStartupFeedbackTimeout{200};

    /// 使能后稳定等待时间（手册 §3.3.1.1：使能后电机进入阻抗控制模式）
    static constexpr std::chrono::milliseconds kEnableSettleTime{50};

    /// 设零位后稳定等待时间
    static constexpr std::chrono::milliseconds kZeroSettleTime{100};

    /**
     * @param can 本状态机绑定的 CAN 接口
     * @param driver 共享的电机驱动（阈值表按 总线×ID 索引）
     * @param bus 本状态机所在总线编号（0=can0, 1=can1），解析反馈时
     *            需要它 + 电机 ID 才能查到正确的型号阈值
     */
    MotorFsm(CanInterface *can, MotorDriver *driver, uint8_t bus);

    /// 设置本机器人包含的电机 ID 列表（ancnW1 = [1..16]）
    void SetMotorIds(const std::array<uint8_t, CanInterface::kMaxMotorId> &ids);

    /// 当前状态（线程安全读）
    MotorFsmState State() const;

    /// 当前状态字符串（用于日志）
    static const char *StateName(MotorFsmState s);

    /// 故障类型名（日志可读化；避免上层把枚举值打成裸数字）
    static const char *FaultName(MotorFault t);

    /**
     * @brief 请求使能（Disabled → Enabling）
     * @note 立即发送使能帧；Tick() 内根据反馈推进状态
     */
    void Enable();

    /// 请求失能（任何状态 → Disabling）
    void Disable();

    /// 请求设零位（仅在 Enabled 有效 → Zeroing）
    void Zero();

    /// 清除故障（Fault → Disabled）
    void ClearFault();

    /// 周期性调用：检查反馈、推进状态、检测故障
    /// @note 应在每个控制 dt 调用
    void Tick();

    /// 是否处于可以发运行指令的安全状态
    bool CanSendRunCommand() const { return State() == MotorFsmState::Enabled; }

    /// 获取最近一次故障
    MotorFaultRecord LastFault() const;

private:
    /// 发送使能/失能/设零位帧（3 帧覆盖 16 电机）
    void SendCommandFrames(uint8_t last_byte);

    /// 检查所有电机反馈，更新状态/故障
    void ProcessFeedback();

    /// 是否所有目标电机都处于指定 bit 状态
    bool AllMotorsHaveBit(uint8_t bit_mask, bool set) const;

    /// 找到第一台不满足指定 bit 状态的电机（超时路径写入故障记录用）
    /// @return 电机 ID；全部满足时返回最后一台（正常情况下不该被调用到）
    /// @note 与 AllMotorsHaveBit 同口径：无新鲜反馈/解析失败按"不满足"处理，
    ///       全部无反馈时返回列表首台——保证超时日志总能指出具体电机号
    uint8_t FirstMotorBitMismatch(uint8_t bit_mask, bool set) const;

    /// 记录一次故障
    void RecordFault(uint8_t motor_id, MotorFault type);

    CanInterface *can_;
    MotorDriver *driver_;

    /// 本状态机所在总线编号（0=can0, 1=can1），查型号阈值表时与电机 ID 配合使用
    uint8_t bus_ = 0;

    /// 本机器人包含的电机 ID（ancnW1 = 1..16）
    std::array<uint8_t, CanInterface::kMaxMotorId> motor_ids_{};
    size_t motor_count_ = 0;

    /// 状态机当前状态
    MotorFsmState state_ = MotorFsmState::Disabled;

    /// 特殊指令（使能/失能/设零位）的 MSGID 计数器，每发一组帧递增一次
    /// 用途：多帧下发时让从站回显可区分帧序；不使用 MSGID 时也可填 0（手册 §3.2.2 注3）
    uint16_t special_msgid_ = 0;

    /// 状态进入时刻（用于超时判断）
    std::chrono::steady_clock::time_point state_enter_time_;

    /// 最近一次故障
    MotorFaultRecord last_fault_{};
    mutable std::mutex fault_mtx_;
};

}  // namespace ancn_w1

#endif  // ANCNW1_MOTOR_FSM_HPP
