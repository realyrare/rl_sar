/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 统一日志
 * ----------------------------------------
 * 解决的问题：原先全部用 `std::cout << LOGGER::INFO` 直接打印，
 *   - 没有时间戳 → 无法与视频/rosbag 对齐，算不出"故障前 200ms 发生了什么"
 *   - 不落盘       → ssh 断开或终端滚动后证据全丢
 *   - 无级别过滤   → 调试信息与错误混在一起
 *   - 无节流       → 200Hz 路径上一旦出错就是刷屏，反过来拖慢控制线程
 *
 * 所有日志统一格式（终端带颜色，文件纯文本）：
 *   2026-11-10 14:32:01.234 [WARN ] [CAN] bus0 send failed (err=3)
 *
 * 用法：
 *   ANCN_INFO("FSM") << "motor " << int(id) << " enabled";
 *   ANCN_WARN_EVERY("CAN", "send_fail", 1000) << "send failed, err=" << err;
 *
 * 注意：
 *   - 日志行在**语句结束时**才输出（LogMsg 析构时），所以 << 链可以跨行书写
 *   - 标签（tag）建议用固定短词：ROBOT / FSM / CAN / IMU / BB / MAIN
 */

#ifndef ANCNW1_LOG_HPP
#define ANCNW1_LOG_HPP

#include <chrono>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>

namespace ancn_w1
{

/// 日志级别（数值越大越严重，低于 MinLevel 的直接丢弃）
enum class LogLevel : int
{
    Debug = 0,
    Info = 1,
    Warn = 2,
    Error = 3,
};

/// 级别名（等宽 5 字符，便于列对齐）
const char *LogLevelName(LogLevel lv);

/// 单调时钟毫秒（间隔/超时计算用；不受 NTP 校时影响）
int64_t SteadyMs();

/// 单调时钟微秒（控制周期抖动统计用）
int64_t SteadyUs();

/// 墙上时钟毫秒（仅用于与外部时间线对齐，不用于算间隔）
int64_t WallMs();

/**
 * @brief 日志器（单例）
 *
 * 线程模型：所有方法内部加锁，可从任意线程调用。
 * 初始化：首次写日志时自动创建 logs/ 目录并打开文件；
 *         也可以在 main/构造函数最早处显式 Init() 指定目录与级别。
 *
 * 落盘策略：
 *   - 一行一条，写完立即 flush —— 崩溃/断电时最后几行不会丢在缓冲区里
 *   - 单文件超过 32MB 自动切换下一个序号（长时间跑台架不至于撑爆磁盘）
 */
class Logger
{
public:
    static Logger &Instance();

    /**
     * @brief 初始化（可重复调用：重复调用只更新级别/开关，不重开文件）
     * @param dir        日志目录（不存在则创建）
     * @param min_level  最低输出级别
     * @param to_console 是否同时打印到终端
     * @param to_file    是否写文件
     */
    void Init(const std::string &dir = "logs",
              LogLevel min_level = LogLevel::Info,
              bool to_console = true,
              bool to_file = true);

    void SetMinLevel(LogLevel lv);
    LogLevel MinLevel() const;

    /// 输出一条日志（msg 末尾的换行会被去掉，由本函数统一补齐）
    void Log(LogLevel lv, const char *tag, const std::string &msg);

    /// 限流输出：同一 key 在 period_ms 内只输出第一次（用于 200Hz 热路径）
    void LogThrottled(LogLevel lv, const char *tag, const std::string &key,
                      int period_ms, const std::string &msg);

    /// 当前日志文件路径（未落盘时为空串）
    std::string FilePath() const;

    /// 关闭文件（析构/退出前调用）
    void Close();

private:
    Logger() = default;
    ~Logger();

    Logger(const Logger &) = delete;
    Logger &operator=(const Logger &) = delete;

    void EnsureInitLocked();
    void OpenFileLocked();
    void WriteLocked(LogLevel lv, const char *tag, const std::string &msg);

    mutable std::mutex mtx_;
    std::ofstream file_;
    std::string dir_ = "logs";
    std::string path_;
    LogLevel min_level_ = LogLevel::Info;
    bool to_console_ = true;
    bool to_file_ = true;
    bool initialized_ = false;
    size_t file_bytes_ = 0;
    int rotate_index_ = 0;
    std::string file_stamp_;

    /// 限流表：key → 上次输出时刻（毫秒）
    std::unordered_map<std::string, int64_t> throttle_last_;
};

/**
 * @brief 流式日志消息（临时对象，析构时真正输出）
 *
 * 存在的意义：让调用点保持 `<<` 拼接的自然写法，同时在**语句结束**时
 * 一次性拿到完整消息，才能正确加时间戳前缀并整行写文件。
 *
 * @warning 不要保存 LogMsg 对象，只在一条语句内使用：
 *          ANCN_INFO("TAG") << "a=" << 1;      // 正确
 *          auto m = ANCN_INFO("TAG");          // 错误（已删除拷贝/移动）
 */
class LogMsg
{
public:
    LogMsg(LogLevel lv, const char *tag)
        : lv_(lv), tag_(tag), period_ms_(0) {}

    /// 限流构造：period_ms > 0 时走 Logger::LogThrottled
    LogMsg(LogLevel lv, const char *tag, std::string key, int period_ms)
        : lv_(lv), tag_(tag), key_(std::move(key)), period_ms_(period_ms) {}

    ~LogMsg()
    {
        std::string msg = oss_.str();
        if (period_ms_ > 0)
        {
            Logger::Instance().LogThrottled(lv_, tag_, key_, period_ms_, msg);
        }
        else
        {
            Logger::Instance().Log(lv_, tag_, msg);
        }
    }

    LogMsg(const LogMsg &) = delete;
    LogMsg &operator=(const LogMsg &) = delete;
    LogMsg(LogMsg &&) = delete;
    LogMsg &operator=(LogMsg &&) = delete;

    template <typename T>
    LogMsg &operator<<(const T &v)
    {
        oss_ << v;
        return *this;
    }

    /// 支持 std::endl / std::flush 等操纵符（换行由 Logger 统一处理）
    using Manipulator = std::ostream &(*)(std::ostream &);
    LogMsg &operator<<(Manipulator m)
    {
        m(oss_);
        return *this;
    }

private:
    LogLevel lv_;
    const char *tag_;
    std::string key_;
    int period_ms_;
    std::ostringstream oss_;
};

}  // namespace ancn_w1

// ---- 便捷宏 ----
#define ANCN_LOG(lv, tag) ::ancn_w1::LogMsg(lv, tag)
#define ANCN_DEBUG(tag) ANCN_LOG(::ancn_w1::LogLevel::Debug, tag)
#define ANCN_INFO(tag) ANCN_LOG(::ancn_w1::LogLevel::Info, tag)
#define ANCN_WARN(tag) ANCN_LOG(::ancn_w1::LogLevel::Warn, tag)
#define ANCN_ERROR(tag) ANCN_LOG(::ancn_w1::LogLevel::Error, tag)

/// 限流版本：同一 key 每 period_ms 最多一条（200Hz 路径必须用它）
#define ANCN_LOG_EVERY(lv, tag, key, period_ms) \
    ::ancn_w1::LogMsg(lv, tag, key, period_ms)
#define ANCN_WARN_EVERY(tag, key, period_ms) \
    ANCN_LOG_EVERY(::ancn_w1::LogLevel::Warn, tag, key, period_ms)
#define ANCN_ERROR_EVERY(tag, key, period_ms) \
    ANCN_LOG_EVERY(::ancn_w1::LogLevel::Error, tag, key, period_ms)
#define ANCN_INFO_EVERY(tag, key, period_ms) \
    ANCN_LOG_EVERY(::ancn_w1::LogLevel::Info, tag, key, period_ms)

#endif  // ANCNW1_LOG_HPP
