/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 意优轮毂电机驱动（YiyouWheelDriver）—— 老协议，保留作回退
 * ----------------------------------------
 * 协议：意优《CAN-FD 关节通信协议方案 V1.0》（2026-03-30，刘灼）
 * 收档：docs/yiyou_wheel_protocol.md
 * 接口：继承 WheelDriverBase（ancnW1_wheel_driver_base.hpp）；
 *       通过 base.yaml wheel_protocol="yiyou_legacy" 选用，与新 CANopen 驱动二选一。
 *
 * 与腿关节 P 系列协议（MotorDriver）**不同构**，不能共用：
 *   - PV 速度指令：CAN ID 0x80+N（N=设备 ID），Byte0-3 = float 目标速度
 *   - MIT 广播：  CAN ID 0x80，64 字节 = 8 槽 × 8 字节（pos 16bit +
 *                 vel/kp/kd/tor 各 12bit 紧凑位交叉）
 *   - 使能/失能： CAN ID 0x00，Byte0 = 0x01 / 0x00（广播）
 *   - 应答帧：    CAN ID = 设备 ID（1~8），12 字节（位交叉 16+12+12 + 状态 16bit）
 *
 * ⚠ 主站打包区间（thresholds_）必须与电机内部 Pn3 寄存器一致，
 *   否则速度/力矩错倍率（协议默认 ±10/±60/±60/500/10，与 BOM 记录的
 *   P65 ±50 N·m 不一致）。上电第一件事用厂商上位机读 Pn3 核对，
 *   本驱动的阈值在 base.yaml 的 wheel_thresholds 段配置。
 *
 * 为什么初版不做寄存器读写（Pn7 整定 / Pn3 读取走厂商上位机）：
 *   寄存器走 29bit 扩展帧，应答 CAN ID 的 Bit0-6 = 设备 ID —— 低 8 位
 *   恰好与反馈帧相同，而 CanInterface::ReceiveLoop 目前不检查 EFF 标志，
 *   扩展帧应答会被当成反馈帧污染槽位。要做寄存器读写必须先给
 *   ReceiveLoop 加 (frame.can_id & CAN_EFF_FLAG) 过滤 + Send 扩展帧支持。
 *
 * 线程模型与 MotorDriver 一致：
 *   - 复用 CanInterface 后台接收线程（12 字节 + ID 1~16 过滤，与意优应答
 *     CAN ID = 设备 ID 1~4 完全兼容，零改动）
 *   - 控制环用 GetLatestFeedbackFresh()（带 20ms 新鲜度判定）
 */

#ifndef ANCNW1_WHEEL_DRIVER_HPP
#define ANCNW1_WHEEL_DRIVER_HPP

#include "transport/ancnW1_can_interface.hpp"
#include "wheels/ancnW1_wheel_driver_base.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <stddef.h>

namespace ancn_w1
{

class YiyouWheelDriver : public WheelDriverBase
{
public:
    /// 设备 ID 范围（协议 §2：Bit0-6，默认 0x01，范围 0x01~0x08）
    static constexpr int kMaxDeviceId = 8;

    /// 应答帧长度（协议 §4.1.3）
    static constexpr size_t kFeedbackLen = 12;

    /// 使能/失能帧 CAN ID（协议 §4.1.1）
    static constexpr uint32_t kEnableCanId = 0x0000;

    /// MIT 广播帧 CAN ID（协议 §4.1.2.1）；PV 单节点 = 0x80 + 设备 ID
    static constexpr uint32_t kMitBroadcastCanId = 0x0080;

    /// 控制模式
    enum class Mode
    {
        kPv,   ///< PV 速度模式：0x80+N，电机内部跑 Pn7 速度 PI（已选定的主模式）
        kMit   ///< MIT 广播：kp/kd/τ 阻抗控制（调试 / 降级档）
    };

    /// 主站打包区间 —— 必须与电机内 Pn3 寄存器一致（默认值 = 协议 Pn3 出厂值）
    struct Thresholds
    {
        float p_min = -10.0f;    ///< 位置最小值（rad）
        float p_max = 10.0f;     ///< 位置最大值（rad）
        float v_min = -60.0f;    ///< 速度最小值（rad/s）
        float v_max = 60.0f;     ///< 速度最大值（rad/s）
        float t_min = -60.0f;    ///< 扭矩最小值（N·m）
        float t_max = 60.0f;     ///< 扭矩最大值（N·m）
        float kp_max = 500.0f;   ///< KP 最大值
        float kd_max = 10.0f;    ///< KD 最大值
    };

    /// MIT 广播帧单槽指令（协议 §4.1.2.1）
    struct MitCommand
    {
        float q = 0.0f;      ///< 目标位置（rad）
        float dq = 0.0f;     ///< 目标速度（rad/s）
        float kp = 0.0f;     ///< 刚度
        float kd = 0.0f;     ///< 阻尼
        float tau = 0.0f;    ///< 前馈力矩（N·m）
    };

    /// 解析后的应答帧（协议 §4.1.3，12 字节）
    struct Feedback
    {
        float q = 0.0f;             ///< 输出端位置（rad）
        float dq = 0.0f;            ///< 输出端速度（rad/s）
        float tau = 0.0f;           ///< 输出端扭矩（N·m）
        float mos_temp_c = 0.0f;    ///< MOS 温度（℃）
        float coil_temp_c = 0.0f;   ///< 线圈温度（℃）
        uint8_t voltage = 0;        ///< 母线电压（0~255 → 0~255 V，量纲待核对 Q6-6）
        uint16_t status = 0;        ///< 16bit 故障寄存器（协议 Pn08 子地址 0x03 位定义）

        bool Enabled() const { return (status & 0x0001) != 0; }

        // Level 1 告警（不掉使能，条件满足自动恢复）
        bool OvervoltageL1() const { return (status & (1u << 1)) != 0; }
        bool OvercurrentL1() const { return (status & (1u << 3)) != 0; }
        bool MosOvertempL1() const { return (status & (1u << 5)) != 0; }

        // Level 2 故障（电机主动保护，需手动清除）
        bool OvervoltageL2() const { return (status & (1u << 2)) != 0; }
        bool OvercurrentL2() const { return (status & (1u << 4)) != 0; }
        bool MosOvertempL2() const { return (status & (1u << 6)) != 0; }
        bool Overspeed() const { return (status & (1u << 7)) != 0; }
        bool Overload() const { return (status & (1u << 8)) != 0; }
        bool TrackingError() const { return (status & (1u << 9)) != 0; }
        bool Stall() const { return (status & (1u << 10)) != 0; }
        bool PreDriverFault() const { return (status & (1u << 11)) != 0; }
        bool EncoderFault() const { return (status & (1u << 12)) != 0; }
        bool Undervoltage() const { return (status & (1u << 13)) != 0; }
        bool CoilOvertempL2() const { return (status & (1u << 15)) != 0; }

        /// 是否存在 Level 2 故障（bit6 以后按协议附录均为不可自动恢复故障）
        bool AnyLevel2Fault() const
        {
            return (status & 0xB7DCL) != 0;  // bit2,4,6,7,8,9,10,11,12,13,15
        }
    };

    explicit YiyouWheelDriver(CanInterface *can);

    // 禁止拷贝
    YiyouWheelDriver(const YiyouWheelDriver &) = delete;
    YiyouWheelDriver &operator=(const YiyouWheelDriver &) = delete;

    /// 配置主站打包区间（必须与电机 Pn3 一致；来自 base.yaml wheel_* 键）
    /// @note getter 用小写 thresholds()：与类型名 Thresholds 区分，避免类内遮蔽
    void SetThresholds(const Thresholds &t) { thresholds_ = t; }
    const Thresholds &thresholds() const { return thresholds_; }

    /// 设置控制模式（PV / MIT）
    void SetMode(Mode m) { mode_ = m; }
    Mode mode() const { return mode_; }

    /**
     * @brief 广播使能所有轮毂电机（协议 §4.1.1：CAN ID 0x00，Byte0=0x01）
     * @return true=帧已进入内核队列（一问一答的应答校验由反馈新鲜度兜底）
     *
     * @note DLC=8：协议只定义了 Byte0，其余 Byte1-7 预留。
     *       CAN-FD 帧 DLC<8 在部分控制器上有兼容性风险，统一发满 8 字节。
     */
    bool Enable() override;
    /// 广播失能（Byte0=0x00）
    bool Disable() override;

    /**
     * @brief PV 速度指令（协议 §4.1.2.3：CAN ID 0x80+N，Byte0-3 float 小端）
     * @param device_id 设备 ID（1~8，本项目 1~4 对应 FL/FR/HL/HR 轮）
     * @param target_vel 目标速度（rad/s，输出轴）；超 ±v_max 部分被钳位
     * @return true=发送成功
     *
     * ⚠ 钳位是硬安全线：观测/策略给的 rad/s 一旦错倍率（历史教训：
     *   action_scale 写 20 应为 5.0 → 4 倍转速），钳位保证不会全速飞转。
     */
    bool SendPvCommand(uint8_t device_id, float target_vel);

    /**
     * @brief MIT 广播帧（协议 §4.1.2.1：CAN ID 0x80，8 槽 × 8 字节位交叉）
     * @param cmds 8 个槽位指令；下标 i → 设备 ID i+1（⚠ 槽位映射待上电确认 Q6-1）
     * @param valid_mask bit i = 1 表示槽 i 有效；无效槽全填 0（= 零指令）
     *
     * 注意：无效槽填 0 的语义是"位置 0 / 速度 0 / kp 0 / kd 0 / τ 0"，
     * 对 kd=0 的电机等价于自由态；本项目 4 轮只用槽 0~3，槽 4~7 恒无效。
     */
    bool SendMitBroadcast(const std::array<MitCommand, kMaxDeviceId> &cmds,
                          uint8_t valid_mask = 0xFF);

    /**
     * @brief 解析 12 字节应答帧（协议 §4.1.3 + §4.1.4 上行转换）
     * @return false = 长度不足（<12 字节）
     */
    bool ParseFeedback(const uint8_t *data, size_t len, Feedback *fb) const;

    /**
     * @brief 取指定设备**新鲜**反馈（控制环唯一应使用的接口）
     * @param max_age 允许的最大陈旧时长（建议 20ms，与腿 MotorFsm 一致）
     * @return false = 从未收到或已超时（调用方应保留上一拍值）
     */
    bool GetLatestFeedbackFresh(uint8_t device_id, Feedback *fb,
                                std::chrono::milliseconds max_age,
                                std::chrono::milliseconds *age_out = nullptr) const;

    // ===== WheelDriverBase 接口实现（把老协议适配到统一接口）=====

    /// 老协议无上电握手，直接返回 true（总线下层已由 rl_real 打开）
    bool Init() override { return true; }

    /**
     * @brief 一次下发 4 轮速度：循环调用 SendPvCommand（0x80+N，逐节点 float）
     * @param wheel_rad_s 下标 i 的设备 ID = wheel_node_ids_[i]（由上层按 1~4 顺序传入）
     */
    bool SendVelocity(const std::array<float, 4> &wheel_rad_s) override;

    /**
     * @brief 取节点最新反馈并转成统一 WheelFeedback
     * @param node 设备 ID（1~kMaxDeviceId）
     * @param fb 统一反馈（q/dq/tau/temp_c/status 由老协议 12 字节帧解析填充）
     * @param max_age 新鲜度阈值；@param age_out 可选输出年龄
     */
    bool GetFeedback(uint8_t node, WheelFeedback *fb,
                     std::chrono::milliseconds max_age,
                     std::chrono::milliseconds *age_out = nullptr) override;

    /// 协议名（启动日志用）
    const char *ProtocolName() const override { return "yiyou_legacy"; }

    /// 底层接口（日志/诊断用）
    const CanInterface *can() const { return can_; }

private:
    /**
     * float → 定点编码（协议 §4.1.4）。12bit 对称量（速度/力矩）中点 0x7FF=0，
     * 12bit 非对称量（kp/kd）0x000=0；与 MotorDriver 的 16bit 映射同一数学。
     */
    static uint32_t FloatToUint(float x, float x_min, float x_max, int bits);
    static float UintToFloat(uint32_t x_int, float x_min, float x_max, int bits);

    CanInterface *can_;             ///< 底层收发（生命周期由持有方管理）
    Thresholds thresholds_;         ///< 主站打包区间（须与 Pn3 一致）
    Mode mode_ = Mode::kPv;         ///< 控制模式（base.yaml wheel_mode）
};

}  // namespace ancn_w1

#endif  // ANCNW1_WHEEL_DRIVER_HPP
