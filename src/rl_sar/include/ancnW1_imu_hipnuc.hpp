/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 真机 IMU 驱动 —— 北京超核电子（Hipnuc）CH0X0/HI04/HI12/HI13/HI14/HI50 系列
 *
 * 协议依据：《指令与编程手册 imu_cum_cn Rev 1.2》
 *   - 传输层：串口 UART（不是 SPI/I2C），可选 9600/115200/256000/460800/921600
 *   - 帧格式（手册 §3.1）：
 *       5A A5 | 长度(2B, LSB) | CRC16(2B, LSB) | 数据域(长度字节)
 *     CRC16-CCITT（多项式 0x1021），覆盖除 CRC 两个字节外的所有字段
 *     （即 4 字节帧头+长度，跳过 CRC，再接数据域 —— 手册 §3.5 示例）。
 *   - 数据域由若干"子数据包"组成，包首字节为 tag：
 *       0x91 HI91 浮点帧（76 字节，出厂默认输出）
 *       0x92 HI92 整型帧（48 字节）
 *   - 默认 100Hz@115200；500Hz 需 ≥460800 波特率（手册 §2.2.5.5）
 *
 * 单位换算（填入 rl_sdk 观测的约定）：
 *   quat  WXYZ（手册原文顺序就是 W-X-Y-Z）→ 与 rl_sdk 的 [w,x,y,z] 一致，无需重排
 *   HI91: gyr deg/s → rad/s；acc 单位 G → m/s²（×9.80665）
 *   HI92: gyr ×0.001 即 rad/s；acc ×0.0048828 即 m/s²；quat ×0.0001
 *
 * 安装角补偿：
 *   模块坐标系与机体（URDF base）不一致时，在 base.yaml 配 imu_mount_rpy_deg
 *   （roll/pitch/yaw，度）。角速度/加速度做 R=Rz·Ry·Rx 旋转变换，四元数做
 *   q_body = q_mount ⊗ q_module 合成。
 */

#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ancn_w1
{

class AncnW1HipnucImu
{
public:
    struct Config
    {
        std::string port;                    ///< 串口设备，如 /dev/ttyUSB0、RK3588 的 /dev/ttyS*
        int baud = 460800;                   ///< 波特率（与模块 SERIALCONFIG 设置一致）
        double mount_rpy_deg[3] = {0, 0, 0}; ///< 模块相对机体的安装角 roll/pitch/yaw（度）
    };

    AncnW1HipnucImu() = default;
    ~AncnW1HipnucImu();

    AncnW1HipnucImu(const AncnW1HipnucImu &) = delete;
    AncnW1HipnucImu &operator=(const AncnW1HipnucImu &) = delete;

    /// 打开串口并启动后台接收线程；失败返回 false（fd 打不开 / 线程起不来）
    bool Open(const Config &cfg);

    /// 停止接收线程并关闭串口（析构自动调用）
    void Close();

    /// 取最新一帧（已做安装角补偿，机体坐标系）。还没收到过帧时返回 false
    bool GetData(float quat_wxyz[4], float gyro_radps[3], float accel_mps2[3]);

    /// 距最后一帧的毫秒数；-1 = 从未收到帧。用于 GetState 里的超时告警
    long MsSinceLastFrame() const;

    /// 已收到的有效帧总数（诊断用）
    uint64_t FrameCount() const { return frame_count_; }

    /// CRC 校验失败 / 格式错误的累计帧数（诊断用，线上持续增长说明串口受干扰）
    uint64_t BadFrameCount() const { return bad_frame_count_; }

private:
    void ReadLoop();
    /// 从累积缓冲解析出一帧并校验 CRC，返回消耗的字节数（0 = 数据不够 / 未找到帧头）
    size_t TryParseFrame(const std::vector<uint8_t> &buf, size_t begin, size_t end);
    void ProcessPayload(const uint8_t *payload, uint16_t len);
    void ParseHi91(const uint8_t *p);
    void ParseHi92(const uint8_t *p);
    /// 把传感器系最新值经安装角变换写入机体系缓存
    void ApplyMountRotation();
    static uint16_t Crc16(const uint8_t *src, uint32_t length, uint16_t crc = 0);

    // 帧常量（手册 §3.1 / §3.3.1 / §3.3.2）
    static constexpr uint8_t kTagHi91 = 0x91;
    static constexpr uint8_t kTagHi92 = 0x92;
    static constexpr uint16_t kHi91Len = 76;
    static constexpr uint16_t kHi92Len = 48;
    static constexpr uint16_t kMaxPayload = 512;

    int fd_ = -1;
    std::thread thread_;
    std::atomic<bool> running_{false};
    std::string port_name_;

    Config cfg_;

    mutable std::mutex mtx_;
    // 传感器系原始值（帧内直接解析）
    float raw_quat_[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // WXYZ
    float raw_gyro_[3] = {0.0f, 0.0f, 0.0f};        // rad/s
    float raw_accel_[3] = {0.0f, 0.0f, 0.0f};       // m/s^2
    // 机体系输出值（安装角补偿后）
    float quat_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float gyro_[3] = {0.0f, 0.0f, 0.0f};
    float accel_[3] = {0.0f, 0.0f, 0.0f};

    std::atomic<int64_t> last_frame_ms_{-1};
    uint64_t frame_count_ = 0;
    uint64_t bad_frame_count_ = 0;
};

} // namespace ancn_w1
