/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 统一日志实现
 * ----------------------------------------
 * 设计要点：
 *   1. **每行立即 flush**：宁可多几次系统调用，也要保证崩溃/断电时
 *      最后几行已经落到磁盘 —— 出问题时最需要看的恰恰是最后几行。
 *   2. **终端与文件分开渲染**：终端带 ANSI 颜色便于人眼扫，文件纯文本便于 grep。
 *   3. **限流**：200Hz 控制路径上的告警必须走 LogThrottled，
 *      否则一旦出错就会以每秒数百行的速度刷屏，反过来拖慢控制线程。
 *   4. **单例不析构**：故意 new 出来不 delete，规避静态对象析构顺序问题
 *      （否则退出阶段其它静态对象再打日志会访问已析构的 Logger）。
 */

#include "diag/ancnW1_log.hpp"

#include <cstdio>
#include <cstring>
#include <ctime>
#include <iostream>

#include <sys/stat.h>   // mkdir
#include <sys/types.h>

namespace ancn_w1
{

namespace
{
/// 单文件上限，超过后自动切到下一个序号（长时间台架测试不至于撑爆磁盘）
constexpr size_t kMaxFileBytes = 32u * 1024u * 1024u;

/**
 * @brief 线程内重入标记
 *
 * 场景：线程正在写日志（持有 mtx_）时被信号打断，信号处理函数又来写日志，
 * 就会永久卡在 mtx_ 上 —— 表现是 Ctrl+C 退不出去。
 * 用 thread_local 标记在**加锁前**置位，重入时直接丢弃这条日志。
 */
thread_local bool g_log_reentry = false;

struct ReentryGuard
{
    ReentryGuard() : prev_(g_log_reentry) { g_log_reentry = true; }
    ~ReentryGuard() { g_log_reentry = prev_; }
    bool prev_;
};

/// 级别名固定 5 字符宽度，保证前缀列对齐
const char *const kLevelNames[] = {"DEBUG", "INFO ", "WARN ", "ERROR"};

/// 终端配色：Debug 绿 / Info 白 / Warn 黄 / Error 红
const char *const kLevelColors[] = {"\033[0;32m", "\033[0;37m", "\033[0;33m", "\033[0;31m"};

/**
 * @brief 生成"2026-11-10 14:32:01.234"格式的时间戳
 *
 * @note 用 system_clock 而不是 steady_clock：日志是给人看、要与视频/外部
 *       时间线对齐的，必须是墙上时间。计算"间隔多久"才用 steady_clock。
 * @note localtime_r 而非 localtime：后者返回共享静态缓冲区，多线程下会串行踩踏。
 */
std::string NowStamp()
{
    const auto now = std::chrono::system_clock::now();
    const auto tt = std::chrono::system_clock::to_time_t(now);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        now.time_since_epoch())
                        .count() %
                    1000;

    struct tm tmv;
    localtime_r(&tt, &tmv);

    char buf[40];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03d",
                  tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                  tmv.tm_hour, tmv.tm_min, tmv.tm_sec,
                  static_cast<int>(ms));
    return std::string(buf);
}

/// 文件名用的紧凑时间戳：20261110_143201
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

}  // namespace

const char *LogLevelName(LogLevel lv)
{
    const int idx = static_cast<int>(lv);
    if (idx < 0 || idx > 3)
    {
        return "?????";
    }
    return kLevelNames[idx];
}

int64_t SteadyMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

int64_t SteadyUs()
{
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

int64_t WallMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

Logger &Logger::Instance()
{
    // 故意不释放：见文件头注释第 4 点
    static Logger *inst = new Logger();
    return *inst;
}

Logger::~Logger()
{
    if (file_.is_open())
    {
        file_.flush();
        file_.close();
    }
}

void Logger::Init(const std::string &dir, LogLevel min_level,
                  bool to_console, bool to_file)
{
    std::lock_guard<std::mutex> lock(mtx_);

    const bool dir_changed = (dir != dir_) || !initialized_;
    dir_ = dir;
    min_level_ = min_level;
    to_console_ = to_console;
    to_file_ = to_file;

    if (!initialized_ || dir_changed)
    {
        initialized_ = true;  // 先置位，避免 OpenFileLocked 里递归调用 EnsureInitLocked
        OpenFileLocked();
    }
}

void Logger::SetMinLevel(LogLevel lv)
{
    std::lock_guard<std::mutex> lock(mtx_);
    min_level_ = lv;
}

LogLevel Logger::MinLevel() const
{
    std::lock_guard<std::mutex> lock(mtx_);
    return min_level_;
}

std::string Logger::FilePath() const
{
    std::lock_guard<std::mutex> lock(mtx_);
    return path_;
}

void Logger::Close()
{
    std::lock_guard<std::mutex> lock(mtx_);
    if (file_.is_open())
    {
        file_.flush();
        file_.close();
    }
    path_.clear();
}

void Logger::EnsureInitLocked()
{
    if (initialized_)
    {
        return;
    }
    initialized_ = true;
    OpenFileLocked();
}

/**
 * @brief 创建目录并打开日志文件（调用方必须已持有 mtx_）
 *
 * 失败处理：不抛异常（构造函数/信号处理路径里抛异常会直接 terminate），
 *          只关掉落盘开关、保留终端输出。
 */
void Logger::OpenFileLocked()
{
    if (!to_file_)
    {
        return;
    }

    if (file_.is_open())
    {
        file_.flush();
        file_.close();
    }

    // 目录不存在则创建（单层足够：logs 或 logs/xxx 的父目录由调用方保证）
    if (::mkdir(dir_.c_str(), 0755) != 0 && errno != EEXIST)
    {
        std::cerr << "[Logger] cannot create log dir '" << dir_
                  << "': " << std::strerror(errno) << " (file logging disabled)" << std::endl;
        to_file_ = false;
        return;
    }

    if (file_stamp_.empty())
    {
        file_stamp_ = FileStamp();
    }

    std::string name = "ancnW1_" + file_stamp_;
    if (rotate_index_ > 0)
    {
        name += "_" + std::to_string(rotate_index_);
    }
    name += ".log";

    path_ = dir_ + "/" + name;
    file_.open(path_, std::ios::out | std::ios::app);
    if (!file_.is_open())
    {
        std::cerr << "[Logger] cannot open '" << path_ << "' (file logging disabled)" << std::endl;
        to_file_ = false;
        path_.clear();
        return;
    }

    file_bytes_ = 0;
}

void Logger::WriteLocked(LogLevel lv, const char *tag, const std::string &msg)
{
    std::string line = NowStamp();
    line += " [";
    line += LogLevelName(lv);
    line += "] [";
    line += (tag != nullptr && tag[0] != '\0') ? tag : "-";
    line += "] ";
    line += msg;

    // 调用点常写 << std::endl，会带一个 '\n'；去掉它，由本函数统一补
    while (!line.empty() && (line.back() == '\n' || line.back() == '\r'))
    {
        line.pop_back();
    }

    if (to_console_)
    {
        const int idx = static_cast<int>(lv);
        std::cout << kLevelColors[idx < 0 ? 1 : (idx > 3 ? 1 : idx)]
                  << line << "\033[0m" << std::endl;
    }

    if (to_file_ && file_.is_open())
    {
        file_ << line << '\n';
        file_.flush();   // 每行落盘：崩溃前最后几行是最有价值的证据
        file_bytes_ += line.size() + 1;
        if (file_bytes_ > kMaxFileBytes)
        {
            ++rotate_index_;
            OpenFileLocked();
        }
    }
}

void Logger::Log(LogLevel lv, const char *tag, const std::string &msg)
{
    if (g_log_reentry)
    {
        return;  // 信号上下文重入，丢弃即可（见 ReentryGuard 注释）
    }
    ReentryGuard guard;

    std::lock_guard<std::mutex> lock(mtx_);
    EnsureInitLocked();

    if (static_cast<int>(lv) < static_cast<int>(min_level_))
    {
        return;
    }
    WriteLocked(lv, tag, msg);
}

void Logger::LogThrottled(LogLevel lv, const char *tag, const std::string &key,
                          int period_ms, const std::string &msg)
{
    if (g_log_reentry)
    {
        return;
    }
    ReentryGuard guard;

    std::lock_guard<std::mutex> lock(mtx_);
    EnsureInitLocked();

    if (static_cast<int>(lv) < static_cast<int>(min_level_))
    {
        return;
    }

    const int64_t now = SteadyMs();
    auto it = throttle_last_.find(key);
    if (it != throttle_last_.end() && (now - it->second) < period_ms)
    {
        return;
    }
    throttle_last_[key] = now;

    WriteLocked(lv, tag, msg);
}

}  // namespace ancn_w1
