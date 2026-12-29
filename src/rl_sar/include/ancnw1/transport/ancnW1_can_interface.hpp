/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 CAN-FD 底层接口
 * ----------------------------------------
 * 负责 Linux socketcan 通信：打开/关闭接口、配置 CAN-FD 波特率、收发 64/12 字节帧。
 *
 * 通信模型（手册 §3.2.1）：
 *   - 仲裁段 1 Mbps，数据段 5 Mbps，标准帧
 *   - 主站 → 从站：64 字节（最多 6 个电机槽位）
 *   - 从站 → 主站：12 字节（单电机反馈）
 *   - 主站 CANID = 0x00；从站 CANID = 0x01~0x06（一帧内）
 *
 * 线程模型：
 *   - 后台线程持续接收，把每个电机 ID 的最新反馈写入槽位（覆盖式）
 *   - 主线程通过 GetLatestFeedback() 读取最新反馈（非阻塞）
 *   - 主线程调用 Send() 阻塞发送（CAN-FD 单帧 <1ms）
 *
 * 掉线检测：
 *   - 每次写入槽位时记录 steady_clock 时间戳
 *   - 上层用 GetLatestFeedbackFresh() / FeedbackAge() 判断反馈是否陈旧
 *   - GetLatestFeedback() 只保证"曾经收到过"，不能用于控制环的健壮性判断
 */

#ifndef ANCNW1_CAN_INTERFACE_HPP
#define ANCNW1_CAN_INTERFACE_HPP

#include <atomic>
#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace ancn_w1
{

/**
 * @brief CAN-FD 接口封装（Linux socketcan）
 *
 * 用法：
 *   1. 构造 → Open("can0") → StartReceiveThread()
 *   2. 主线程周期性 Send(can_id, data, 64)
 *   3. 主线程 GetLatestFeedback(motor_id, &out) 读最新反馈
 *   4. 析构前 StopReceiveThread() + Close()
 *
 * 注意：
 *   - Open() 失败时需检查 `ip link set can0 up type can fd` 已配置
 *   - 内核需加载 can_raw 模块（默认有）
 */
class CanInterface
{
public:
    /// 电机 ID 范围（手册 §3.2.1：从站 CANID = 0x01~0x06，但 ancnW1 用 1~16 物理编号）
    static constexpr int kMaxMotorId = 16;

    /// CAN-FD 帧最大数据长度（手册 §3.2.1：主机下发 64 字节）
    static constexpr size_t kMaxFrameLen = 64;

    /// 反馈帧长度（手册 §3.2.1：从站返回 12 字节）
    static constexpr size_t kFeedbackLen = 12;

    /// 默认接口名（RK3588 上根据实际 socketcan 网桥名称调整）
    static constexpr const char *kDefaultIfname = "can0";

    CanInterface();
    ~CanInterface();

    // 禁止拷贝：socket fd 不可共享
    CanInterface(const CanInterface &) = delete;
    CanInterface &operator=(const CanInterface &) = delete;

    /**
     * @brief 打开 CAN-FD 接口并绑定
     * @param ifname socketcan 接口名（如 "can0"）
     * @return true=成功，false=失败（权限不足/接口不存在/未配置为 FD）
     *
     * 前置条件（用户态执行一次即可）：
     *   sudo ip link set can2 down
     *   sudo ip link set can2 up type can fd on bitrate 1000000 dbitrate 5000000 \
     *        sample-point 0.75 dsample-point 0.75
     *   （采样点 0.75 见 EYou-RP 协议 §0；5Mbps 数据段用默认 0.5 易误码）
     *
     * 注意：
     *   - 需要 CAP_NET_RAW 权限；通常以 root 启动或给可执行文件 capability
     *   - 接口未配置为 FD 时 send() 会返回 EINVAL
     */
    bool Open(const std::string &ifname = kDefaultIfname);

    /// 关闭接口并停止接收线程
    void Close();

    /// 是否已打开
    bool IsOpen() const { return sock_ >= 0; }

    /**
     * @brief 发送一帧 CAN-FD
     * @param can_id 帧 ID：标准帧取低 11 位；eff=true 时按 29 位扩展帧发送（需带 CAN_EFF_FLAG 语义，
     *               本函数内部自动按 eff 决定用 CAN_EFF_FLAG 还是 CAN_SFF_MASK 掩码）
     * @param data 数据指针
     * @param len 数据字节数（≤64）
     * @param eff 是否扩展帧（29 位 ID）。默认 false = 老意优私有协议的标准帧；
     *            CANopen 广播帧 0x0636F000 需传 true
     * @param brs 是否置 CANFD_BRS（数据段切 5Mbps）。默认 true = 老协议行为；
     *            CANopen 0x080 触发帧要求无 BRS，需传 false
     * @return true=成功进入内核队列，false=失败
     *
     * 注意：
     *   - 非阻塞模式（setsockopt(SNDTIMEO) 短超时）；失败时应重试
     *   - 默认参数保持老协议（标准帧 + BRS）行为不变，新增协议按需显式传 eff/brs
     */
    bool Send(uint32_t can_id, const uint8_t *data, size_t len,
              bool eff = false, bool brs = true);

    /**
     * @brief 同步接收一帧（带超时）
     * @param[out] can_id 收到的 CAN ID
     * @param[out] data 数据缓冲（≥12 字节）
     * @param[in,out] len 输入=缓冲容量，输出=实际字节数
     * @param timeout_ms 0=非阻塞，>0=阻塞最长时长
     * @return true=收到一帧，false=超时或错误
     *
     * 注意：
     *   - 主要用于诊断/测试；正常运行时使用 StartReceiveThread + GetLatestFeedback
     */
    bool Recv(uint32_t *can_id, uint8_t *data, size_t *len, int timeout_ms);

    /// 启动后台接收线程（持续更新 feedbacks_ 槽位）
    bool StartReceiveThread();

    /// 停止后台接收线程（join）
    void StopReceiveThread();

    /**
     * @brief 注册"原始帧回调"：ReceiveLoop 每收到一帧（不论长度/ID）都会先调用它，
     *        再走老的 12 字节槽位分派。供新协议（CANopen TPDO）自行解析多路变长帧，
     *        老协议不注册则完全无感。
     * @param cb 回调签名 (can_id, data, len)；can_id 已去掉 EFF/RTR 等标志位，仅保留纯 ID
     *
     * 线程安全：回调在后台接收线程执行，设置/读取由 raw_cb_mtx_ 保护；
     *          注册应在 StartReceiveThread 之前完成，避免运行中热替换。
     */
    void SetRawFrameCallback(std::function<void(uint32_t, const uint8_t *, size_t)> cb);

    /**
     * @brief 获取电机最新反馈（线程安全，无锁轮询版）
     * @param motor_id 电机 ID（1~16）
     * @param[out] out 12 字节反馈（手册 §3.3.2）
     * @return true=收到过该电机反馈，false=从未收到
     *
     * 注意：
     *   - **不判断新鲜度**：只要历史上收到过就返回 true，数据可能是几秒前的
     *   - 控制环里判断"是否掉线"必须用 GetLatestFeedbackFresh() 或 FeedbackAge()
     *   - 多线程安全：使用 per-slot mutex 保护
     */
    bool GetLatestFeedback(uint8_t motor_id, std::array<uint8_t, kFeedbackLen> *out);

    /**
     * @brief 查询电机反馈的"年龄"（距最后一次收到反馈的时长）
     * @param motor_id 电机 ID（1~16）
     * @return 距今年长；**从未收到过**该电机反馈时返回 std::chrono::milliseconds::max()
     *
     * @note 为什么要有这个接口：
     *       反馈槽位是"覆盖式"的，一旦写入就永久保留旧值。
     *       线缆松脱/总线断开后，GetLatestFeedback() 仍会成功返回陈旧数据，
     *       控制器就会拿着几秒前的 q/dq 继续闭环 —— 这是真机摔机的典型成因。
     *       用时间戳判断"多久没更新"才能识别真正的掉线。
     *
     * @note 用 steady_clock 而非 system_clock：不受 NTP 校时跳变影响。
     */
    std::chrono::milliseconds FeedbackAge(uint8_t motor_id) const;

    /**
     * @brief 获取**新鲜**的电机反馈（年龄 ≤ max_age 才返回数据）
     * @param motor_id 电机 ID（1~16）
     * @param[out] out 12 字节反馈
     * @param max_age 允许的最大陈旧时长（如 20ms）
     * @return true=有数据且足够新；false=从未收到或已超时
     *
     * @note 控制环唯一应该使用的反馈读取接口：
     *       返回 false 即意味着"这条腿的数据不可信"，必须走降级/故障流程。
     */
    bool GetLatestFeedbackFresh(uint8_t motor_id,
                                std::array<uint8_t, kFeedbackLen> *out,
                                std::chrono::milliseconds max_age,
                                std::chrono::milliseconds *age_out = nullptr) const;

    /// 接口名（日志用，如 can0/can1）
    const std::string &Ifname() const { return ifname_; }

    /// 发送帧计数（调试用）
    uint64_t TxCount() const { return tx_count_.load(); }
    /// 接收帧计数
    uint64_t RxCount() const { return rx_count_.load(); }
    /// 错误计数（socket 错误/超时）
    uint64_t ErrorCount() const { return error_count_.load(); }

private:
    /// 后台接收线程入口
    void ReceiveLoop();

    /// socket fd（-1=未打开）
    int sock_ = -1;

    /// 接口名（用于日志）
    std::string ifname_;

    /// 接收线程运行标志
    std::atomic<bool> running_{false};

    /// 后台接收线程
    std::thread recv_thread_;

    /// 每电机反馈槽（索引 = motor_id，索引 0 不用）
    struct FeedbackSlot
    {
        std::array<uint8_t, kFeedbackLen> data{};  /// 反馈内容
        mutable std::mutex mtx;                    /// 保护 data / fresh / ts（const 查询也要加锁）
        bool fresh = false;                        /// 是否收到过
        std::chrono::steady_clock::time_point ts{};/// 最后更新时间（超时检测的唯一依据）
    };
    FeedbackSlot feedbacks_[kMaxMotorId + 1];

    /// 计数器（原子，便于后台线程递增 + 主线程读取）
    std::atomic<uint64_t> tx_count_{0};
    std::atomic<uint64_t> rx_count_{0};
    std::atomic<uint64_t> error_count_{0};

    /// 未知 CAN ID 的日志限流计数：只打印前几条实际 ID 就不再刷屏。
    /// 用于上电自检 —— 若固件的反馈 ID 不是 1~6，帧会被静默丢弃，
    /// 表现为"所有电机 never received"，不给实际 ID 就无从判断。
    std::atomic<int> unknown_id_logs_{0};

    /// 原始帧回调（新协议 TPDO 解析用；为空时 ReceiveLoop 不额外调用）
    std::function<void(uint32_t, const uint8_t *, size_t)> raw_cb_;
    mutable std::mutex raw_cb_mtx_;  ///< 保护 raw_cb_ 的设置与读取
};

}  // namespace ancn_w1

#endif  // ANCNW1_CAN_INTERFACE_HPP
