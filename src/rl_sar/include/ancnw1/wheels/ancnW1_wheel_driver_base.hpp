/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 轮毂电机驱动抽象接口（WheelDriverBase）
 * ------------------------------------------------------------
 * 背景：轮毂存在两套互不兼容的 CAN-FD 协议，通过 base.yaml 的 wheel_protocol 二选一：
 *   - "yiyou_legacy"：意优早期私有协议（YiyouWheelDriver，PV float / MIT 广播）
 *   - "canopen"：意优新 CANopen DS402 PV 协议（CanOpenWheelDriver，当前主用）
 * 两者不会在同一条总线上同时运行，切换 = 改配置 + 重启，无需热切换。
 *
 * 本文件只定义"上层依赖的接口"与"统一反馈结构"，不含任何协议实现：
 *   - rl_real_ancnW1 只持有 WheelDriverBase*，上层 200Hz 控制逻辑与具体协议解耦
 *   - 两个具体驱动各自继承本接口，各占一对 .hpp/.cpp，互不依赖
 *
 * 速度约定：所有接口的速度单位统一为 rad/s（输出轴），由各驱动内部换算成
 * 协议规定的线上编码（老协议 float、新协议 int32 plus/s）。
 */

#ifndef ANCNW1_WHEEL_DRIVER_BASE_HPP
#define ANCNW1_WHEEL_DRIVER_BASE_HPP

#include <array>
#include <chrono>
#include <cstdint>

namespace ancn_w1
{

/**
 * @brief 轮毂统一反馈结构（两套协议字段的并集，驱动只填自己有的字段，其余置 0）
 *
 * 上层 rl_real_ancnW1::GetState 只消费 q / dq / tau 三个字段写入 motor_state：
 *   - 老协议（12 字节位交叉）：q / dq / tau / temp_c / status 均有值
 *   - 新协议（CANopen TPDO）：只有 dq(0x606C) / status(0x6041) / fault(0x603F) /
 *     temp_c(0x2779)；q 与 tau 新协议不上报，恒为 0（PV 速度模式不需要位置/力矩反馈）
 */
struct WheelFeedback
{
    float q = 0.0f;         ///< 输出轴位置（rad）；新协议无此反馈，恒 0
    float dq = 0.0f;        ///< 输出轴速度（rad/s）；老=定点解码，新=0x606C plus/s 换算
    float tau = 0.0f;       ///< 输出轴力矩（N·m）；新协议无此反馈，恒 0
    float temp_c = 0.0f;    ///< 温度（℃）；老=MOS 温度，新=0x2779 电机温度
    uint16_t status = 0;    ///< 状态字；老=16bit 故障寄存器，新=0x6041 DS402 状态字
    uint16_t fault = 0;     ///< 故障码；新=0x603F（0=无故障），老=0
    bool enabled = false;   ///< 是否处于使能/可运行态
    bool any_fault = false; ///< 是否存在故障（各协议按自己的位定义判定）
};

/**
 * @brief 轮毂驱动抽象基类
 *
 * 生命周期（由 rl_real_ancnW1 按固定顺序调用）：
 *   1. 构造（绑定 CanInterface，不打开总线）
 *   2. Init()      —— 上电握手（老协议空操作；新协议 7 步 NMT/心跳/PDO/PV/使能）
 *   3. Enable()    —— 使能（老协议 0x00#01；新协议在 Init 内已完成，此处幂等）
 *   4. 200Hz 循环：SendVelocity(4轮) + GetFeedback(node, ...)
 *   5. Disable()   —— 失能/停机
 */
class WheelDriverBase
{
public:
    virtual ~WheelDriverBase() = default;

    /**
     * @brief 上电初始化握手（慢过程，只在启动调用一次，绝不进 200Hz 控制环）
     * @return true=初始化完成且电机就绪；false=握手失败（调用方应禁用轮毂并告警）
     * @note 老协议无需握手，直接返回 true；新协议执行 CANopen 7 步握手（见
     *       ancnW1_canopen_wheel_driver.cpp 文件头流程表）。
     */
    virtual bool Init() = 0;

    /// 广播使能全部轮毂；@return true=帧已发出/已就绪
    virtual bool Enable() = 0;

    /// 广播失能全部轮毂（失能后电机自由态，注意坡道溜车）
    virtual bool Disable() = 0;

    /**
     * @brief 一次下发 4 个轮毂的目标速度（200Hz 热路径）
     * @param wheel_rad_s 长度 4 的目标速度数组（rad/s），下标 i 对应 wheel_node_ids_[i]
     *                    （项目约定 [FL, FR, HL, HR] → 设备 ID 1~4）
     * @return true=发送成功
     * @note 老协议内部循环逐节点发 0x80+N float；新协议一帧广播打包 4 节点 0x60FF。
     *       两版都在内部按 ±v_max 钳位，防止错倍率导致全速飞转。
     */
    virtual bool SendVelocity(const std::array<float, 4> &wheel_rad_s) = 0;

    /**
     * @brief 取指定节点的最新反馈并检查新鲜度（200Hz 热路径）
     * @param node 设备 ID（1~4）
     * @param[out] fb 统一反馈结构，由具体驱动填充
     * @param max_age 允许的最大陈旧时长（如 20ms），超时视为掉线返回 false
     * @param[out] age_out 可选，输出该反馈距今时长
     * @return true=有数据且足够新；false=从未收到/超时/节点非法
     */
    virtual bool GetFeedback(uint8_t node, WheelFeedback *fb,
                             std::chrono::milliseconds max_age,
                             std::chrono::milliseconds *age_out = nullptr) = 0;

    /// 协议名（启动日志用，如 "canopen" / "yiyou_legacy"）
    virtual const char *ProtocolName() const = 0;
};

}  // namespace ancn_w1

#endif  // ANCNW1_WHEEL_DRIVER_BASE_HPP
