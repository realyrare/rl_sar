/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 意优轮毂电机驱动实现
 * 协议：docs/yiyou_wheel_protocol.md（《CAN-FD 关节通信协议方案 V1.0》）
 */

#include "wheels/ancnW1_wheel_driver.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace ancn_w1
{

/// @brief 构造：绑定 CAN 接口（不打开总线，打开由上层 CanInterface 负责）
YiyouWheelDriver::YiyouWheelDriver(CanInterface *can)
    : can_(can)
{
}

// ============================================================================
// 定点映射（协议 §4.1.4，与 MotorDriver 16bit 映射同一数学，位宽参数化）
// ============================================================================

/// @brief 物理量 → 定点编码（16bit/12bit 通用）：越界钳位，退化区间返回中点编码
uint32_t YiyouWheelDriver::FloatToUint(float x, float x_min, float x_max, int bits)
{
    const float span = x_max - x_min;
    if (span <= 0.0f)
    {
        // 退化区间（配置错误）：返回中点编码，物理量 ≈ 0
        return (1u << (bits - 1));
    }
    float norm = (x - x_min) / span;              // 0~1
    norm = std::max(0.0f, std::min(1.0f, norm)); // 钳位：超范围不发负数/回绕
    const float scale = static_cast<float>((1u << bits) - 1);
    return static_cast<uint32_t>(std::lround(norm * scale));
}

/// @brief 定点编码 → 物理量（上行解码，输出钳位在 [x_min, x_max]）
float YiyouWheelDriver::UintToFloat(uint32_t x_int, float x_min, float x_max, int bits)
{
    const float span = x_max - x_min;
    if (span <= 0.0f)
    {
        return x_min;
    }
    const float scale = static_cast<float>((1u << bits) - 1);
    float x = static_cast<float>(x_int) * span / scale + x_min;
    return std::max(x_min, std::min(x_max, x));
}

// ============================================================================
// 使能 / 失能（协议 §4.1.1：CAN ID 0x00，Byte0 = 0x01 / 0x00，广播）
// ============================================================================

namespace
{
/// @brief 发使能/失能广播帧（CAN ID 0x00，DLC=8，全轮统一动作）
bool SendEnableFrame(CanInterface *can, uint8_t enable)
{
    if (can == nullptr || !can->IsOpen())
    {
        return false;
    }
    // DLC=8：Byte0 使能，Byte1-7 预留填 0（CAN-FD 短帧有控制器兼容性风险，
    // 统一发满 8 字节，见 hpp @note）
    std::array<uint8_t, 8> data{};
    data[0] = enable;
    return can->Send(YiyouWheelDriver::kEnableCanId, data.data(), data.size());
}
}  // namespace

/// @brief 使能全部轮毂（广播）
bool YiyouWheelDriver::Enable()
{
    return SendEnableFrame(can_, 0x01);
}

/// @brief 失能全部轮毂（广播；失能后电机自由态，注意坡道溜车）
bool YiyouWheelDriver::Disable()
{
    return SendEnableFrame(can_, 0x00);
}

// ============================================================================
// PV 速度指令（协议 §4.1.2.3：CAN ID 0x80+N，Byte0-3 = float 目标速度，小端）
// ============================================================================

/// @brief PV 模式下发单轮速度指令（float 直传，先按 [v_min, v_max] 钳位防错倍率飞转）
bool YiyouWheelDriver::SendPvCommand(uint8_t device_id, float target_vel)
{
    if (can_ == nullptr || !can_->IsOpen())
    {
        return false;
    }
    if (device_id < 1 || device_id > kMaxDeviceId)
    {
        return false;
    }

    // 钳位到 ±v_max：策略/观测给出的 rad/s 一旦错倍率，这里挡住全速飞转
    target_vel = std::max(thresholds_.v_min, std::min(thresholds_.v_max, target_vel));

    // DLC=8：Byte0-3 float（小端，协议 §2 "超过 1 字节的数据以小端格式发送"），
    // Byte4-7 预留填 0
    std::array<uint8_t, 8> data{};
    float clamped = target_vel;
    std::memcpy(data.data(), &clamped, sizeof(float));  // IEEE-754 小端（ARM/x86 均满足）
    return can_->Send(kMitBroadcastCanId + device_id, data.data(), data.size());
}

// ============================================================================
// MIT 广播（协议 §4.1.2.1：CAN ID 0x80，8 槽 × 8 字节，12bit 位交叉）
// ============================================================================

/// @brief MIT 广播帧打包（0x80 + 8 槽 × 8B 位交叉；无效槽全 0 = kp0/kd0 自由态）
bool YiyouWheelDriver::SendMitBroadcast(
    const std::array<MitCommand, kMaxDeviceId> &cmds, uint8_t valid_mask)
{
    if (can_ == nullptr || !can_->IsOpen())
    {
        return false;
    }

    const Thresholds &t = thresholds_;
    std::array<uint8_t, CanInterface::kMaxFrameLen> frame{};
    frame.fill(0);

    for (int slot = 0; slot < kMaxDeviceId; ++slot)
    {
        const size_t base = static_cast<size_t>(slot) * 8;
        if ((valid_mask & (1u << slot)) == 0)
        {
            continue;  // 无效槽全填 0（零指令 = kp0/kd0 → 自由态）
        }

        const MitCommand &c = cmds[slot];

        // 编码（协议 §4.1.4 位交叉，下行）：
        //   pos 16bit | vel 12bit | kp 12bit | kd 12bit | tor 12bit = 64bit
        const uint32_t pos = FloatToUint(c.q, t.p_min, t.p_max, 16);
        const uint32_t vel = FloatToUint(c.dq, t.v_min, t.v_max, 12);
        const uint32_t kp = FloatToUint(c.kp, 0.0f, t.kp_max, 12);
        const uint32_t kd = FloatToUint(c.kd, 0.0f, t.kd_max, 12);
        const uint32_t tor = FloatToUint(c.tau, t.t_min, t.t_max, 12);

        frame[base + 0] = static_cast<uint8_t>((pos >> 8) & 0xFF);
        frame[base + 1] = static_cast<uint8_t>(pos & 0xFF);
        frame[base + 2] = static_cast<uint8_t>((vel >> 4) & 0xFF);
        frame[base + 3] = static_cast<uint8_t>(((vel & 0xF) << 4) | ((kp >> 8) & 0xF));
        frame[base + 4] = static_cast<uint8_t>(kp & 0xFF);
        frame[base + 5] = static_cast<uint8_t>((kd >> 4) & 0xFF);
        frame[base + 6] = static_cast<uint8_t>(((kd & 0xF) << 4) | ((tor >> 8) & 0xF));
        frame[base + 7] = static_cast<uint8_t>(tor & 0xFF);
    }

    // 槽位 i → 设备 ID i+1 是协议隐含约定（0x80 广播 8 电机），上电核对 Q6-1
    return can_->Send(kMitBroadcastCanId, frame.data(), frame.size());
}

// ============================================================================
// 应答解析（协议 §4.1.3 + §4.1.4 上行）
// ============================================================================

/// @brief 解析 12 字节应答帧：pos/vel/tor 定点解码 + MOS/线圈温度 + 状态字 + 电压
bool YiyouWheelDriver::ParseFeedback(const uint8_t *data, size_t len, Feedback *fb) const
{
    if (data == nullptr || len < kFeedbackLen || fb == nullptr)
    {
        return false;
    }

    const Thresholds &t = thresholds_;

    // 位交叉上行（协议 §4.1.4）：
    //   pos 16bit（Byte0-1）| vel 12bit（Byte2-3 高 12 位）| tor 12bit（Byte3 低 4 位 + Byte4）
    const uint32_t pos_tmp = (static_cast<uint32_t>(data[0]) << 8) | data[1];
    const uint32_t vel_tmp = (static_cast<uint32_t>(data[2]) << 4) | (data[3] >> 4);
    const uint32_t tor_tmp =
        ((static_cast<uint32_t>(data[3]) & 0xF) << 8) | data[4];

    fb->q = UintToFloat(pos_tmp, t.p_min, t.p_max, 16);
    fb->dq = UintToFloat(vel_tmp, t.v_min, t.v_max, 12);
    fb->tau = UintToFloat(tor_tmp, t.t_min, t.t_max, 12);

    // MOS / 线圈温度：0x00-0xFF → -40~215℃，线性映射恰为 raw-40
    fb->mos_temp_c = static_cast<float>(data[5]) - 40.0f;
    fb->coil_temp_c = static_cast<float>(data[9]) - 40.0f;

    // 状态字 16bit（Byte6 高字节 / Byte7 低字节，小端布局——协议上行示例
    // _data[6] = status & 0xFF; _data[7] = status >> 8）
    fb->status = static_cast<uint16_t>(data[6]) | (static_cast<uint16_t>(data[7]) << 8);

    // 电压：0-255 → 0-255 V（量纲待上电核对 Q6-6）
    fb->voltage = data[8];

    return true;
}

/// @brief 取指定轮毂的最新反馈并检查新鲜度（超 max_age 视为丢失，供安全判断）
bool YiyouWheelDriver::GetLatestFeedbackFresh(uint8_t device_id, Feedback *fb,
                                              std::chrono::milliseconds max_age,
                                              std::chrono::milliseconds *age_out) const
{
    if (can_ == nullptr || device_id < 1 || device_id > kMaxDeviceId || fb == nullptr)
    {
        return false;
    }

    std::array<uint8_t, CanInterface::kFeedbackLen> raw{};
    if (!can_->GetLatestFeedbackFresh(device_id, &raw, max_age, age_out))
    {
        return false;
    }
    return ParseFeedback(raw.data(), raw.size(), fb);
}

// ============================================================================
// WheelDriverBase 接口适配（老协议 → 统一接口）
// ============================================================================

bool YiyouWheelDriver::SendVelocity(const std::array<float, 4> &wheel_rad_s)
{
    if (can_ == nullptr || !can_->IsOpen())
    {
        return false;
    }
    // 约定：wheel_rad_s[i] → 设备 ID i+1（与 base.yaml wheel_node_ids=[1,2,3,4] 一致）
    bool ok = true;
    for (size_t i = 0; i < wheel_rad_s.size(); ++i)
    {
        ok &= SendPvCommand(static_cast<uint8_t>(i + 1), wheel_rad_s[i]);
    }
    return ok;
}

bool YiyouWheelDriver::GetFeedback(uint8_t node, WheelFeedback *fb,
                                   std::chrono::milliseconds max_age,
                                   std::chrono::milliseconds *age_out)
{
    if (fb == nullptr)
    {
        return false;
    }
    Feedback old{};
    if (!GetLatestFeedbackFresh(node, &old, max_age, age_out))
    {
        return false;
    }
    // 老协议 12 字节帧含 q/dq/tau/温度/状态字 → 逐字段映射到统一结构
    fb->q = old.q;
    fb->dq = old.dq;
    fb->tau = old.tau;
    fb->temp_c = old.mos_temp_c;
    fb->status = old.status;
    fb->fault = 0;  // 老协议故障信息编码在 status 位里，无独立故障码
    fb->enabled = old.Enabled();
    fb->any_fault = old.AnyLevel2Fault();
    return true;
}

}  // namespace ancn_w1
