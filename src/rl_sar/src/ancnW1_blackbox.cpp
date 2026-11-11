/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 黑匣子实现
 * ----------------------------------------
 * 关键取舍：
 *   1. **只占内存不写盘**：正常运行时 100Hz 采样只写环形数组，
 *      没有任何文件 IO，不会因为 SD 卡慢而拖累 200Hz 控制环。
 *   2. **故障后再写盘**：Trigger 之后继续采 5s（把衰减/瘫下的过程也录下来），
 *      此时机器人已进入阻尼缓降，写盘几十毫秒不会造成风险。
 *   3. **列数固定为 16 关节**：即使某些关节无效也补 0，保证 CSV 列数稳定，
 *      pandas / Excel 直接读不会错列。
 *   4. **文件用 "w" 打开**：每次故障一个独立文件，绝不覆盖上一次的证据。
 */

#include "ancnW1_blackbox.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>

#include "ancnW1_log.hpp"

namespace ancn_w1
{

namespace
{

/// 清洗导出文件名里的原因串（去掉空格/斜杠等，避免生成非法路径）
std::string SanitizeReason(const std::string &s)
{
    std::string out;
    out.reserve(s.size());
    for (char c : s)
    {
        const unsigned char uc = static_cast<unsigned char>(c);
        if (std::isalnum(uc) || c == '-' || c == '.')
        {
            out += c;
        }
        else if (c == ' ')
        {
            out += '_';
        }
        // 其余字符直接丢弃
        if (out.size() >= 40)
        {
            break;
        }
    }
    if (out.empty())
    {
        out = "fault";
    }
    return out;
}

/// 文件名时间戳：20261110_143201
std::string FileStamp()
{
    const auto now = std::chrono::system_clock::now();
    const auto tt = std::chrono::system_clock::to_time_t(now);
    struct tm tmv;
    localtime_r(&tt, &tmv);

    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
                  tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                  tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
    return std::string(buf);
}

void AppendFloat(std::string &line, float v)
{
    if (!std::isfinite(v))
    {
        line += "nan";   // 保留 NaN 是**有价值的信号**：说明策略输出或传感器已经坏了
        return;
    }
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%.4f", static_cast<double>(v));
    line += buf;
}

void AppendInt(std::string &line, long long v)
{
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%lld", v);
    line += buf;
}

/// CSV 表头（与下面的 WriteRow 严格对应，改一处必须改另一处）
std::string BuildHeader()
{
    std::string h =
        "t_ms,wall_ms,after_trigger,safety,fsm0,fsm1,"
        "quat_w,quat_x,quat_y,quat_z,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z";

    for (int j = 0; j < BlackboxFrame::kMaxJoints; ++j)
    {
        char buf[256];
        std::snprintf(buf, sizeof(buf),
                      ",j%d_q,j%d_dq,j%d_tau_est,j%d_q_cmd,j%d_dq_cmd,"
                      "j%d_kp,j%d_tau_cmd,j%d_status,j%d_age_ms",
                      j, j, j, j, j, j, j, j, j);
        h += buf;
    }
    return h;
}

/// 写一行（列顺序必须与 BuildHeader 一致）
void WriteRow(std::FILE *fp, const BlackboxFrame &f, int64_t trigger_ms)
{
    std::string line;
    line.reserve(2048);

    AppendInt(line, f.t_ms);
    line += ',';
    AppendInt(line, f.wall_ms);
    line += ',';
    // after_trigger：1 = 故障之后（含故障当拍），0 = 故障之前
    line += (trigger_ms > 0 && f.t_ms >= trigger_ms) ? '1' : '0';
    line += ',';
    AppendInt(line, f.safety);
    line += ',';
    AppendInt(line, f.fsm_state[0]);
    line += ',';
    AppendInt(line, f.fsm_state[1]);
    line += ',';

    AppendFloat(line, f.quat[0]);
    line += ',';
    AppendFloat(line, f.quat[1]);
    line += ',';
    AppendFloat(line, f.quat[2]);
    line += ',';
    AppendFloat(line, f.quat[3]);
    line += ',';
    AppendFloat(line, f.gyro[0]);
    line += ',';
    AppendFloat(line, f.gyro[1]);
    line += ',';
    AppendFloat(line, f.gyro[2]);
    line += ',';
    AppendFloat(line, f.accel[0]);
    line += ',';
    AppendFloat(line, f.accel[1]);
    line += ',';
    AppendFloat(line, f.accel[2]);

    for (int j = 0; j < BlackboxFrame::kMaxJoints; ++j)
    {
        line += ',';
        AppendFloat(line, f.q[j]);
        line += ',';
        AppendFloat(line, f.dq[j]);
        line += ',';
        AppendFloat(line, f.tau_est[j]);
        line += ',';
        AppendFloat(line, f.q_cmd[j]);
        line += ',';
        AppendFloat(line, f.dq_cmd[j]);
        line += ',';
        AppendFloat(line, f.kp[j]);
        line += ',';
        AppendFloat(line, f.tau_cmd[j]);
        line += ',';
        AppendInt(line, f.status[j]);
        line += ',';
        AppendInt(line, f.age_ms[j]);
    }

    line += '\n';
    std::fwrite(line.data(), 1, line.size(), fp);
}

}  // namespace

void Blackbox::Init(const std::string &dir, int ring_seconds, int sample_hz,
                    int post_trigger_ms)
{
    dir_ = dir;
    if (sample_hz <= 0)
    {
        sample_hz = 100;
    }
    if (ring_seconds <= 0)
    {
        ring_seconds = 15;
    }

    sample_period_ms_ = std::max(1, 1000 / sample_hz);
    post_trigger_ms_ = std::max(0, post_trigger_ms);
    cap_ = static_cast<size_t>(ring_seconds) * static_cast<size_t>(sample_hz);

    ring_.assign(cap_, BlackboxFrame{});
    head_ = 0;
    count_ = 0;
    last_push_ms_ = -1;
    pending_ = false;
    trigger_ms_ = 0;
    inited_ = true;

    ANCN_INFO("BB") << "blackbox ready: " << ring_seconds << "s @ " << sample_hz
                    << "Hz (" << cap_ << " frames, ~"
                    << (cap_ * sizeof(BlackboxFrame) / 1024) << " KiB), dir=" << dir_
                    << ", post_trigger=" << post_trigger_ms_ << "ms";
}

void Blackbox::Push(const BlackboxFrame &f)
{
    if (!inited_)
    {
        Init(dir_);   // 兜底：调用方忘了 Init 也不能丢数据
    }

    // 降采样：调用频率通常高于目标采样率（200Hz → 100Hz）
    if (last_push_ms_ >= 0 && (f.t_ms - last_push_ms_) < sample_period_ms_)
    {
        return;
    }
    last_push_ms_ = f.t_ms;

    ring_[head_] = f;
    head_ = (head_ + 1) % cap_;
    if (count_ < cap_)
    {
        ++count_;
    }
}

void Blackbox::Trigger(const std::string &reason)
{
    if (!inited_)
    {
        Init(dir_);
    }
    if (pending_)
    {
        // 同一故障的后续 Tick 会持续调用 Trigger，这里只记第一次（首因）
        return;
    }

    pending_ = true;
    trigger_ms_ = last_push_ms_ >= 0 ? last_push_ms_ : SteadyMs();
    reason_ = reason;

    ANCN_WARN("BB") << "triggered: " << reason << " — recording "
                    << post_trigger_ms_ << "ms more before dump";
}

void Blackbox::Tick(int64_t now_ms)
{
    if (!pending_)
    {
        return;
    }
    if (now_ms - trigger_ms_ < post_trigger_ms_)
    {
        return;
    }
    Dump();
}

void Blackbox::Flush(const std::string &reason)
{
    if (!inited_ || count_ == 0)
    {
        return;
    }

    // 数据太少不导出：典型的"刚故障导出完就退出"场景，
    // 此时缓冲里只有几帧，单独生成一个文件反而干扰事后查找。
    // ⚠ 但**有未完成的故障导出任务时必须导出**：故障后 5s 内退出时，
    //   缓冲可能只攒到容量的 30%，若跳过就等于把唯一的证据丢了。
    if (!pending_ && count_ < cap_ / 2)
    {
        ANCN_INFO("BB") << "skip flush (" << count_ << " frames < " << (cap_ / 2)
                        << "), keeping previous dump only";
        return;
    }

    if (reason_.empty())
    {
        reason_ = reason;
    }
    Dump();
}

/**
 * @brief 把环形缓冲导出成 CSV
 *
 * @note 无锁（见头文件说明）：只在控制线程调用。
 * @note 导出后清空缓冲：下一次故障录制的是**新**的 15s，不会混入上一次。
 * @note 即使写失败也不抛异常：此时机器人已在故障流程里，
 *       日志问题绝不能升级成二次故障。
 */
void Blackbox::Dump()
{
    const std::string reason = reason_.empty() ? "manual" : reason_;
    const std::string path =
        dir_ + "/blackbox_" + FileStamp() + "_" + SanitizeReason(reason) + ".csv";

    std::FILE *fp = std::fopen(path.c_str(), "w");
    if (fp == nullptr)
    {
        ANCN_ERROR("BB") << "cannot open dump file '" << path << "' — data lost ("
                         << count_ << " frames)";
        pending_ = false;
        return;
    }

    std::setvbuf(fp, nullptr, _IOFBF, 1 << 20);   // 1MB 缓冲，减少 fwrite 次数

    const std::string header = BuildHeader();
    std::fprintf(fp, "%s\n", header.c_str());

    // 环形遍历：满了从 head_（最老）开始绕一圈；没满就从 0 顺序读
    const size_t n = count_;
    for (size_t i = 0; i < n; ++i)
    {
        const size_t idx = (count_ < cap_) ? i : ((head_ + i) % cap_);
        WriteRow(fp, ring_[idx], trigger_ms_);
    }

    std::fclose(fp);

    last_path_ = path;
    pending_ = false;
    trigger_ms_ = 0;
    reason_.clear();
    head_ = 0;
    count_ = 0;
    last_push_ms_ = -1;

    ANCN_INFO("BB") << "dumped " << n << " frames → " << path;
}

}  // namespace ancn_w1
