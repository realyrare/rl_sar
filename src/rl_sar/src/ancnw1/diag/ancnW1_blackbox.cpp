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

#include "diag/ancnW1_blackbox.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>

#include "diag/ancnW1_log.hpp"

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

/// @brief 追加浮点列：NaN/Inf 写成 nan/inf 字符串，保证 CSV 行合法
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

/// @brief 追加整数列（逗号分隔，行尾不带逗号由 WriteRow 收口）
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

    ANCN_INFO("BB") << "黑匣子就绪: " << ring_seconds << "秒 @ " << sample_hz
                    << "Hz（" << cap_ << " 帧，约 "
                    << (cap_ * sizeof(BlackboxFrame) / 1024) << " KiB），目录=" << dir_
                    << "，触发后录制=" << post_trigger_ms_ << "ms";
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

    ANCN_WARN("BB") << "黑匣子触发: " << reason << " — 再录 "
                    << post_trigger_ms_ << "ms 后导出";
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
    // 退出路径：无论是否新导出，都要等后台写盘线程结束，
    // 保证其日志早于 RL_Real_AncnW1 析构里的 Logger::Close()。
    auto wait_writer = [this]() {
        if (writer_.joinable())
        {
            writer_.join();
        }
    };

    if (!inited_ || count_ == 0)
    {
        wait_writer();
        return;
    }

    // 数据太少不导出：典型的"刚故障导出完就退出"场景，
    // 此时缓冲里只有几帧，单独生成一个文件反而干扰事后查找。
    // ⚠ 但**有未完成的故障导出任务时必须导出**：故障后 5s 内退出时，
    //   缓冲可能只攒到容量的 30%，若跳过就等于把唯一的证据丢了。
    if (!pending_ && count_ < cap_ / 2)
    {
        ANCN_INFO("BB") << "跳过导出（" << count_ << " 帧 < " << (cap_ / 2)
                        << "），仅保留上一次导出";
        wait_writer();
        return;
    }

    if (reason_.empty())
    {
        reason_ = reason;
    }
    Dump();
    wait_writer();
}

Blackbox::~Blackbox()
{
    // 等待后台写盘线程完成，避免对象析构/进程退出时丢数据或访问失效栈
    if (writer_.joinable())
    {
        writer_.join();
    }
}

/**
 * @brief 后台线程：把按时间排好序的快照写成 CSV
 *
 * 纯函数式入口：只接收本线程独占的 snapshot / path / trigger_ms，
 * 不访问 Blackbox 的任何成员，因此与运行中的控制线程完全无共享、无需加锁。
 * 即使写失败也不抛异常：此时机器人已在故障流程里，
 * 日志问题绝不能升级成二次故障。
 */
void Blackbox::WriteCsvToFile(std::vector<BlackboxFrame> snapshot,
                              int64_t trigger_ms,
                              const std::string &path)
{
    std::FILE *fp = std::fopen(path.c_str(), "w");
    if (fp == nullptr)
    {
        ANCN_ERROR("BB") << "无法打开导出文件 '" << path << "' — 数据丢失（"
                         << snapshot.size() << " 帧）";
        return;
    }

    std::setvbuf(fp, nullptr, _IOFBF, 1 << 20);   // 1MB 缓冲，减少 fwrite 次数

    const std::string header = BuildHeader();
    std::fprintf(fp, "%s\n", header.c_str());

    for (const BlackboxFrame &f : snapshot)
    {
        WriteRow(fp, f, trigger_ms);
    }

    std::fclose(fp);
    ANCN_INFO("BB") << "已导出 " << snapshot.size() << " 帧 → " << path;
}

/**
 * @brief 把环形缓冲导出成 CSV（控制线程侧只做 O(1) 快照 + 派发）
 *
 * @note 无锁（见头文件说明）：只在控制线程调用。
 * @note 关键取舍：过去本函数直接在控制线程同步写 1.5MB CSV，耗时 ~28ms，
 *       期间 MotorFsm::Tick() 无法运行，故障后所有电机反馈年龄一起涨过 20ms，
 *       被误判为 CommTimeout 且只记录遍历到的第一个电机（真实案例 2026-12-31）。
 *       现在控制线程只把环形缓冲按时间顺序拷进一个局部 vector（纯内存拷贝，
 *       约亚毫秒级、无磁盘 IO），随后立即复位缓冲并派发后台线程写盘。
 * @note 导出后清空缓冲：下一次故障录制的是**新**的 15s，不会混入上一次。
 */
void Blackbox::Dump()
{
    // 若上一次后台导出还没结束，先等它写完（正常 5s 间隔内早已完成）
    if (writer_.joinable())
    {
        writer_.join();
    }

    const std::string reason = reason_.empty() ? "manual" : reason_;
    const std::string path =
        dir_ + "/blackbox_" + FileStamp() + "_" + SanitizeReason(reason) + ".csv";

    // 控制线程侧：按时间顺序做快照（环形遍历：满了从 head_ 最老帧绕一圈，
    // 没满就从 0 顺序读），纯内存拷贝，不做任何磁盘 IO
    const size_t n = count_;
    std::vector<BlackboxFrame> snapshot;
    snapshot.reserve(n);
    for (size_t i = 0; i < n; ++i)
    {
        const size_t idx = (count_ < cap_) ? i : ((head_ + i) % cap_);
        snapshot.push_back(ring_[idx]);
    }
    const int64_t trig = trigger_ms_;

    // 立即复位，让控制线程马上可以继续采集下一次故障
    last_path_ = path;
    pending_ = false;
    trigger_ms_ = 0;
    reason_.clear();
    head_ = 0;
    count_ = 0;
    last_push_ms_ = -1;

    // 写盘交给后台线程，控制线程立刻返回
    writer_ = std::thread(&Blackbox::WriteCsvToFile,
                          std::move(snapshot), trig, path);
}

}  // namespace ancn_w1
