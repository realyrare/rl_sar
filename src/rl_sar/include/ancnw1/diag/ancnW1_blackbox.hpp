/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 黑匣子（故障前后状态快照）
 * ----------------------------------------
 * 解决的问题：摔了之后只有几行事件日志，拿不出"故障前 1 秒 12 个关节
 * 各自的 q/dq/tau/状态位/反馈年龄"，无法判断是掉线、过流还是策略发放。
 *
 * 工作方式：
 *   1. 控制线程每周期调用 Push()，按固定频率（默认 100Hz）降采样写入环形缓冲；
 *      缓冲只占内存（默认 15s），**日常运行没有任何磁盘 IO**。
 *   2. 检测到故障（电机 Fault / 安全看门狗触发）时调用 Trigger()，
 *      再继续采样 post_trigger_ms（默认 5s，把故障后的衰减过程也录下来），
 *      然后把整段缓冲导出成一个 CSV。
 *   3. 程序退出时 Flush() 兜底导出，避免"没触发就白跑一趟"。
 *
 * 文件命名：logs/blackbox_20261110_143201_<reason>.csv
 * 列定义见 docs/README_ancnW1.md §14.3。
 */

#ifndef ANCNW1_BLACKBOX_HPP
#define ANCNW1_BLACKBOX_HPP

#include <cstdint>
#include <string>
#include <thread>
#include <vector>

namespace ancn_w1
{

/**
 * @brief 黑匣子单帧
 *
 * 字段全部是"控制线程已经算好的值"，黑匣子本身不做任何换算与判断，
 * 保证它不会成为新的故障源。
 */
struct BlackboxFrame
{
    static constexpr int kMaxJoints = 16;

    int64_t t_ms = 0;        ///< 单调时钟毫秒（算间隔用）
    int64_t wall_ms = 0;     ///< 墙上时钟毫秒（与视频/外部日志对齐用）
    uint8_t num_joints = 0;  ///< 有效关节数（ancnW1 = 16，其中 12 腿 + 4 轮）

    float q[kMaxJoints]{};        ///< 反馈位置 rad
    float dq[kMaxJoints]{};       ///< 反馈速度 rad/s
    float tau_est[kMaxJoints]{};  ///< 反馈力矩 N·m
    float q_cmd[kMaxJoints]{};    ///< 指令位置 rad
    float dq_cmd[kMaxJoints]{};   ///< 指令速度 rad/s
    float kp[kMaxJoints]{};       ///< 指令刚度
    float tau_cmd[kMaxJoints]{};  ///< 指令前馈力矩 N·m
    uint8_t status[kMaxJoints]{}; ///< 电机状态字节（bit1~6 = 过压/过流/过温/过速/编码器/欠压）
    uint16_t age_ms[kMaxJoints]{};///< 反馈年龄 ms（65535 = 从未收到）

    float quat[4]{1.0f, 0.0f, 0.0f, 0.0f};  ///< w, x, y, z
    float gyro[3]{};                        ///< rad/s
    float accel[3]{};                       ///< m/s^2

    uint8_t safety = 0;                      ///< 1 = 安全看门狗已触发（阻尼缓降中）
    int8_t fsm_state[2] = {-1, -1};          ///< 每条 CAN-FD 总线电机状态机
};

/**
 * @brief 环形缓冲 + 故障导出
 *
 * @note **控制线程只做内存操作**：Push/Tick/Trigger/快照都在控制线程，不加锁，
 *       200Hz 热路径上省掉一次 mutex。到点导出时控制线程只把环形缓冲整体
 *       swap 到一个局部 vector（O(1)，零拷贝、无磁盘 IO），再交给后台线程写盘，
 *       避免 Dump 同步写 1.5MB CSV 卡住控制线程 ~28ms 而误触发电机 CommTimeout。
 *       后台线程不访问 Blackbox 任何成员，故无需锁；析构时 join 等待写完。
 */
class Blackbox
{
public:
    ~Blackbox();
    /**
     * @brief 初始化环形缓冲
     * @param dir              导出目录
     * @param ring_seconds     保留时长（秒），内存占用 ≈ 500B × 时长 × 采样率
     * @param sample_hz        采样频率
     * @param post_trigger_ms  触发后继续记录多久再导出
     */
    void Init(const std::string &dir,
              int ring_seconds = 15,
              int sample_hz = 100,
              int post_trigger_ms = 5000);

    /// 写入一帧（内部按采样率降采样，调用频率可以高于 sample_hz）
    void Push(const BlackboxFrame &f);

    /// 记录一次故障（已有待导出任务时忽略，避免同一故障重复触发）
    void Trigger(const std::string &reason);

    /// 周期调用（每控制周期）：到点后执行导出
    void Tick(int64_t now_ms);

    /// 立即导出（退出/析构时兜底）；无数据时不产生文件
    void Flush(const std::string &reason = "manual");

    /// 是否有待导出的故障
    bool Pending() const { return pending_; }

    /// 最近一次导出的文件路径（无导出时为空）
    std::string LastPath() const { return last_path_; }

    /// 已采集的帧数（用于启动自检/统计）
    size_t Size() const { return count_; }

private:
    /// 控制线程调用：把环形缓冲按时间顺序拷进独立快照并复位，派发后台线程写盘（O(1)）
    void Dump();

    /// 后台线程入口：只接收按时间排好序的快照与路径，不访问任何 Blackbox 成员
    static void WriteCsvToFile(std::vector<BlackboxFrame> snapshot,
                               int64_t trigger_ms,
                               const std::string &path);

    std::thread writer_;  ///< 后台写盘线程（下次派发前/析构时 join）

    std::string dir_ = "logs";
    std::vector<BlackboxFrame> ring_;
    size_t cap_ = 0;       ///< 环形容量
    size_t head_ = 0;      ///< 下一个写入位置
    size_t count_ = 0;     ///< 有效帧数（≤ cap_）

    int sample_period_ms_ = 10;
    int post_trigger_ms_ = 5000;
    int64_t last_push_ms_ = -1;

    bool pending_ = false;
    int64_t trigger_ms_ = 0;
    std::string reason_;
    std::string last_path_;

    bool inited_ = false;
};

}  // namespace ancn_w1

#endif  // ANCNW1_BLACKBOX_HPP
