/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 真机 IMU 驱动实现（Hipnuc 串口协议，详见 ancnW1_imu_hipnuc.hpp 头部说明）
 */

#include "ancnW1_imu_hipnuc.hpp"

#include "ancnW1_log.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>

#include "logger.hpp"

namespace ancn_w1
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kG = 9.80665; // 手册：1G ≈ 9.8 m/s^2，取标准值

int64_t NowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

speed_t BaudToTermios(int baud)
{
    switch (baud)
    {
    case 9600:   return B9600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    // 注意：手册列出的 256000 在 Linux termios 中没有对应 B256000 宏（仅 BSD/macOS 有），
    // 若模块真配了这个波特率，改用 460800 并同步 SERIALCONFIG。
    default:     return B460800;
    }
}
} // namespace

// ============================================================================
// CRC16-CCITT（手册 §3.4 例程逐行照搬：poly 0x1021，无反射，初值 0）
// ============================================================================

uint16_t AncnW1HipnucImu::Crc16(const uint8_t *src, uint32_t length, uint16_t crc)
{
    for (uint32_t j = 0; j < length; ++j)
    {
        crc ^= static_cast<uint16_t>(src[j]) << 8;
        for (int i = 0; i < 8; ++i)
        {
            if (crc & 0x8000)
            {
                crc = (crc << 1) ^ 0x1021;
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

// ============================================================================
// 生命周期
// ============================================================================

AncnW1HipnucImu::~AncnW1HipnucImu() { Close(); }

bool AncnW1HipnucImu::Open(const Config &cfg)
{
    if (running_)
    {
        return true; // 已打开
    }
    cfg_ = cfg;

    fd_ = open(cfg_.port.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0)
    {
        ANCN_ERROR("IMU") << "cannot open '" << cfg_.port
                  << "': " << std::strerror(errno) << std::endl;
        return false;
    }
    port_name_ = cfg_.port;

    // 8N1、原始模式、无流控。接收侧只需 O_RDONLY。
    termios tio{};
    if (tcgetattr(fd_, &tio) != 0)
    {
        ANCN_ERROR("IMU") << "tcgetattr failed on '" << cfg_.port << "'"
                  << std::endl;
        close(fd_);
        fd_ = -1;
        return false;
    }
    cfmakeraw(&tio);
    cfsetispeed(&tio, BaudToTermios(cfg_.baud));
    cfsetospeed(&tio, BaudToTermios(cfg_.baud));
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~static_cast<tcflag_t>(CSTOPB | PARENB | CRTSCTS);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0; // 非阻塞轮询，由本线程 sleep 控制节奏
    if (tcsetattr(fd_, TCSANOW, &tio) != 0)
    {
        ANCN_ERROR("IMU") << "tcsetattr failed on '" << cfg_.port << "'"
                  << std::endl;
        close(fd_);
        fd_ = -1;
        return false;
    }
    tcflush(fd_, TCIOFLUSH);

    running_ = true;
    thread_ = std::thread(&AncnW1HipnucImu::ReadLoop, this);
    ANCN_INFO("IMU") << "opened '" << port_name_ << "' @" << cfg_.baud
              << " (expect HI91@100Hz default)" << std::endl;
    return true;
}

void AncnW1HipnucImu::Close()
{
    if (!running_)
    {
        return;
    }
    running_ = false;
    if (thread_.joinable())
    {
        thread_.join();
    }
    if (fd_ >= 0)
    {
        close(fd_);
        fd_ = -1;
    }
    ANCN_INFO("IMU") << "closed '" << port_name_ << "' (frames="
              << frame_count_ << ", bad=" << bad_frame_count_ << ")" << std::endl;
}

// ============================================================================
// 接收线程：字节流 → 帧同步 → CRC 校验 → 数据包解析
// ============================================================================

void AncnW1HipnucImu::ReadLoop()
{
    std::vector<uint8_t> buf;
    buf.reserve(4096);
    uint8_t chunk[512];

    while (running_)
    {
        ssize_t n = read(fd_, chunk, sizeof(chunk));
        if (n < 0)
        {
            if (errno != EAGAIN && errno != EWOULDBLOCK)
            {
                ANCN_WARN("IMU") << "read error: "
                          << std::strerror(errno) << std::endl;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }

        buf.insert(buf.end(), chunk, chunk + n);

        // 循环解析：每帧消耗若干字节，直到数据不够为止
        size_t consumed = 0;
        size_t parsed;
        do
        {
            parsed = TryParseFrame(buf, consumed, buf.size());
            consumed += parsed;
        } while (parsed > 0);

        // 丢弃已消费部分，防止无帧头噪声无限堆积
        if (consumed > 0)
        {
            buf.erase(buf.begin(), buf.begin() + static_cast<long>(consumed));
        }
        // 上限保护：异常时也不让缓冲超过 2 帧
        if (buf.size() > 2 * (4 + kMaxPayload))
        {
            buf.clear();
        }
    }
}

size_t AncnW1HipnucImu::TryParseFrame(const std::vector<uint8_t> &buf, size_t begin, size_t end)
{
    const size_t avail = end - begin;

    // 找帧头 5A A5
    if (avail < 2)
    {
        return 0;
    }
    size_t head = begin;
    while (head + 1 < end && !(buf[head] == 0x5A && buf[head + 1] == 0xA5))
    {
        ++head;
    }
    if (head + 1 >= end)
    {
        return end - begin; // 整段都没有帧头，全部丢弃
    }

    // 帧头 2B + 长度 2B + CRC 2B + 数据域 len B
    if (end - head < 6)
    {
        return head - begin; // 帧头已找到但后面数据未到齐，先消费掉帧头前的噪声
    }
    const uint16_t payload_len =
        static_cast<uint16_t>(buf[head + 2]) | (static_cast<uint16_t>(buf[head + 3]) << 8);
    if (payload_len == 0 || payload_len > kMaxPayload)
    {
        return head - begin + 1; // 长度非法 → 伪帧头，跳过一个字节继续找
    }
    if (end - head < static_cast<size_t>(6) + payload_len)
    {
        return head - begin; // 帧未到齐
    }

    // CRC 覆盖：帧头+长度(4B) 与 数据域（跳过中间的 2B CRC），见手册 §3.5 示例
    const uint16_t crc_rx =
        static_cast<uint16_t>(buf[head + 4]) | (static_cast<uint16_t>(buf[head + 5]) << 8);
    uint16_t crc_calc = Crc16(&buf[head], 4);
    crc_calc = Crc16(&buf[head + 6], payload_len, crc_calc);
    if (crc_calc != crc_rx)
    {
        ++bad_frame_count_;
        return head - begin + 1; // 从下一个字节重新找帧头
    }

    ProcessPayload(&buf[head + 6], payload_len);
    return head - begin + 6 + payload_len;
}

void AncnW1HipnucImu::ProcessPayload(const uint8_t *payload, uint16_t len)
{
    // 数据域由若干子包组成：tag(1B) + 定长数据（手册 §3.3）
    uint16_t off = 0;
    bool got = false;
    while (off < len)
    {
        const uint8_t tag = payload[off];
        uint16_t pkt = 0;
        if (tag == kTagHi91)
        {
            pkt = kHi91Len;
        }
        else if (tag == kTagHi92)
        {
            pkt = kHi92Len;
        }
        else
        {
            break; // 未知 tag，交由上层按坏帧计数排查
        }
        if (off + pkt > len)
        {
            break;
        }
        if (tag == kTagHi91)
        {
            ParseHi91(payload + off);
        }
        else
        {
            ParseHi92(payload + off);
        }
        got = true;
        off += pkt;
    }

    if (got)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        ApplyMountRotation();
        last_frame_ms_ = NowMs();
        ++frame_count_;
    }
}

// ============================================================================
// HI91（浮点帧，76B，手册 §3.3.1）/ HI92（整型帧，48B，§3.3.2）
// ============================================================================

void AncnW1HipnucImu::ParseHi91(const uint8_t *p)
{
    // 偏移：0 tag | 1 pps(2) | 3 temp(1) | 4 pressure(4) | 8 time(4) |
    //      12 acc[3] | 24 gyr[3] | 36 mag[3] | 48/52/56 rpy | 60 quat[4]
    float acc_g[3], gyr_dps[3], quat_wxyz[4];
    std::memcpy(acc_g, p + 12, 12);
    std::memcpy(gyr_dps, p + 24, 12);
    std::memcpy(quat_wxyz, p + 60, 16); // WXYZ，与 rl_sdk 顺序一致

    std::lock_guard<std::mutex> lock(mtx_);
    for (int i = 0; i < 3; ++i)
    {
        raw_accel_[i] = static_cast<float>(acc_g[i] * kG);
        raw_gyro_[i] = static_cast<float>(gyr_dps[i] * kDegToRad);
    }
    std::memcpy(raw_quat_, quat_wxyz, sizeof(raw_quat_));
}

void AncnW1HipnucImu::ParseHi92(const uint8_t *p)
{
    // 偏移：0 tag | 1 status(2) | 3 temp(1) | 4 pps(2) | 6 pressure(2) |
    //      8 reserved(2) | 10 gyr int16[3] ×0.001 rad/s | 16 acc int16[3] ×0.0048828 m/s² |
    //      22 mag int16[3] | 28/32/36 rpy int32 ×0.001 deg | 40 quat int16[4] ×0.0001 WXYZ
    int16_t gyr_raw[3], acc_raw[3], quat_raw[4];
    std::memcpy(gyr_raw, p + 10, 6);
    std::memcpy(acc_raw, p + 16, 6);
    std::memcpy(quat_raw, p + 40, 8);

    std::lock_guard<std::mutex> lock(mtx_);
    for (int i = 0; i < 3; ++i)
    {
        raw_gyro_[i] = gyr_raw[i] * 0.001f;
        raw_accel_[i] = acc_raw[i] * 0.0048828f;
    }
    for (int i = 0; i < 4; ++i)
    {
        raw_quat_[i] = quat_raw[i] * 0.0001f;
    }
}

// ============================================================================
// 安装角补偿：传感器系 → 机体系（R = Rz(yaw)·Ry(pitch)·Rx(roll)）
// ============================================================================

void AncnW1HipnucImu::ApplyMountRotation()
{
    // ---- 矢量部分：R = Rz(yaw)·Ry(pitch)·Rx(roll)（行主序，全角三角函数）----
    const double cr = std::cos(cfg_.mount_rpy_deg[0] * kDegToRad);
    const double sr = std::sin(cfg_.mount_rpy_deg[0] * kDegToRad);
    const double cp = std::cos(cfg_.mount_rpy_deg[1] * kDegToRad);
    const double sp = std::sin(cfg_.mount_rpy_deg[1] * kDegToRad);
    const double cy = std::cos(cfg_.mount_rpy_deg[2] * kDegToRad);
    const double sy = std::sin(cfg_.mount_rpy_deg[2] * kDegToRad);

    const double R[3][3] = {
        {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
        {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
        {-sp,     cp * sr,                cp * cr                },
    };
    for (int i = 0; i < 3; ++i)
    {
        gyro_[i] = static_cast<float>(R[i][0] * raw_gyro_[0] + R[i][1] * raw_gyro_[1] +
                                      R[i][2] * raw_gyro_[2]);
        accel_[i] = static_cast<float>(R[i][0] * raw_accel_[0] + R[i][1] * raw_accel_[1] +
                                       R[i][2] * raw_accel_[2]);
    }

    // ---- 四元数部分：q_mount = qz(yaw) ⊗ qy(pitch) ⊗ qx(roll)，标准 ZYX 半角展开 ----
    const double crh = std::cos(cfg_.mount_rpy_deg[0] * kDegToRad * 0.5);
    const double srh = std::sin(cfg_.mount_rpy_deg[0] * kDegToRad * 0.5);
    const double cph = std::cos(cfg_.mount_rpy_deg[1] * kDegToRad * 0.5);
    const double sph = std::sin(cfg_.mount_rpy_deg[1] * kDegToRad * 0.5);
    const double cyh = std::cos(cfg_.mount_rpy_deg[2] * kDegToRad * 0.5);
    const double syh = std::sin(cfg_.mount_rpy_deg[2] * kDegToRad * 0.5);

    const double mw = cyh * cph * crh + syh * sph * srh;
    const double mx = cyh * cph * srh - syh * sph * crh;
    const double my = syh * cph * srh + cyh * sph * crh;
    const double mz = syh * cph * crh - cyh * sph * srh;

    const double qw = raw_quat_[0], qx = raw_quat_[1], qy = raw_quat_[2], qz = raw_quat_[3];
    quat_[0] = static_cast<float>(mw * qw - mx * qx - my * qy - mz * qz);
    quat_[1] = static_cast<float>(mw * qx + mx * qw + my * qz - mz * qy);
    quat_[2] = static_cast<float>(mw * qy - mx * qz + my * qw + mz * qx);
    quat_[3] = static_cast<float>(mw * qz + mx * qy - my * qx + mz * qw);
}

// ============================================================================
// 对外取数
// ============================================================================

bool AncnW1HipnucImu::GetData(float quat_wxyz[4], float gyro_radps[3], float accel_mps2[3])
{
    std::lock_guard<std::mutex> lock(mtx_);
    std::memcpy(quat_wxyz, quat_, sizeof(quat_));
    std::memcpy(gyro_radps, gyro_, sizeof(gyro_));
    std::memcpy(accel_mps2, accel_, sizeof(accel_));
    return last_frame_ms_.load() >= 0;
}

long AncnW1HipnucImu::MsSinceLastFrame() const
{
    const int64_t last = last_frame_ms_.load();
    return last < 0 ? -1 : static_cast<long>(NowMs() - last);
}

} // namespace ancn_w1
