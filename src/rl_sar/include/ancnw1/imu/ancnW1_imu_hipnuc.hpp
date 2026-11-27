/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 真机 IMU 驱动 —— 北京超核电子（Hipnuc）CH0X0/HI04/HI12/HI13/HI14/HI50 系列
 *
 * 协议依据：《指令与编程手册 imu_cum_cn Rev 1.2》（PDF 收档 docs/imu_cum_cn.pdf）
 *   （逐字节收档：docs/ancnW1_imu_protocol.md，含 HI91 字段偏移表与滤波现状）
 *   - 传输层：串口 UART（不是 SPI/I2C），可选 9600/115200/256000/460800/921600
 *   - 帧格式（手册 §3.1）：
 *       5A A5 | 长度(2B, LSB) | CRC16(2B, LSB) | 数据域(长度字节)
 *     CRC16-CCITT（多项式 0x1021），覆盖除 CRC 两个字节外的所有字段
 *     （即 4 字节帧头+长度，跳过 CRC，再接数据域 —— 手册 §3.5 示例）。
 *   - 数据域由若干"子数据包"组成，包首字节为 tag：
 *       0x91 HI91 浮点帧（76 字节）—— 本项目唯一使用，出厂默认输出
 *   - 默认 100Hz@115200；500Hz 需 ≥460800 波特率（手册 §2.2.5.5）
 *
 * 单位换算（填入 rl_sdk 观测的约定）：
 *   quat  WXYZ（手册原文顺序就是 W-X-Y-Z）→ 与 rl_sdk 的 [w,x,y,z] 一致，无需重排
 *   gyr deg/s → rad/s；acc 单位 G → m/s²（×9.80665）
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

/**
 * @brief Hipnuc 串口 IMU 驱动（ancnW1 唯一姿态源）
 *
 * 线程模型：Open() 启动后台接收线程（ReadLoop，阻塞读串口 → 帧同步 → CRC →
 * 解析 HI91 → 安装角补偿），控制线程通过 GetData() 加锁取最新机体系数据。
 * 三方数据全部带互斥保护；帧计数/坏帧计数为原子读，供 STATS 日志与共地诊断。
 */
class AncnW1HipnucImu
{
public:
    /**
     * @brief 运行参数（来自 base.yaml 的 imu_* 键）
     */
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
    /// 后台接收线程主循环：read → 累积缓冲 → 循环 TryParseFrame → 丢弃已消费字节
    void ReadLoop();
    /// 从累积缓冲解析出一帧并校验 CRC，返回消耗的字节数（0 = 数据不够 / 未找到帧头）
    size_t TryParseFrame(const std::vector<uint8_t> &buf, size_t begin, size_t end);
    /// 遍历数据域子包（tag + 定长），只处理 HI91，成功后刷新机体系缓存
    void ProcessPayload(const uint8_t *payload, uint16_t len);
    /// 解析 HI91 浮点帧：acc(G→m/s²)、gyr(deg/s→rad/s)、quat(WXYZ 直取)
    void ParseHi91(const uint8_t *p);
    /// 把传感器系最新值经安装角变换写入机体系缓存
    void ApplyMountRotation();
    /// CRC16-CCITT（poly 0x1021，无反射，初值 0；手册 §3.4 例程）
    static uint16_t Crc16(const uint8_t *src, uint32_t length, uint16_t crc = 0);

    // 帧常量（手册 §3.1 / §3.3.1；本项目只用 HI91，HI92 不实现）
    static constexpr uint8_t kTagHi91 = 0x91;
    static constexpr uint16_t kHi91Len = 76;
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
