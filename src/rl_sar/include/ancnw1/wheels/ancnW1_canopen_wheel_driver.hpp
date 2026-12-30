/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 意优轮毂电机驱动（CanOpenWheelDriver）—— 新协议，当前主用
 * ============================================================================
 * 协议：EYou-RP 轮毂模组 CANopen 终端指令集
 *       = 标准 CANopen（CiA 301）+ CiA 402（DS402）PV 模式，跑在 CAN-FD 上，
 *         意优另加了两层私有广播封装（0x0636F000 打包 SDO、0x080 触发 TPDO）。
 * 接口：继承 WheelDriverBase（ancnW1_wheel_driver_base.hpp）；
 *       通过 base.yaml wheel_protocol="canopen" 选用，与老协议二选一。
 *
 * 【上电握手流程顺序 —— 严格按以下 1~7 步执行，不能颠倒】
 *   前置：CanInterface::Open 已把 can2 配成仲裁 1Mbps / 数据 5Mbps FD on（文档 §0）
 *   1. NMT 进入 Pre-Operational：逐节点 000#80NN（标准帧，无 BRS）（文档 §2）
 *      —— 心跳、PDO 映射等 SDO 配置必须在 Pre-Operational 下进行
 *   2. 心跳配置：0x1017:00 = 1000ms，4 节点打包一条广播帧（文档 §3）
 *   3. TPDO 映射配置：4 路 × 4 节点 = 16 条广播帧，每路 6 步合成一条
 *      （TxPDO1 速度 / TxPDO2 状态字 / TxPDO3 故障码 / TxPDO4 温度）（文档 §4）
 *   4. NMT 进入 Operational：逐节点 000#01NN（文档 §5）
 *   5. 设置 PV 模式：0x6060=3，4 节点广播帧（文档 §6）
 *   6. PV 使能序列：0x6040 = 0x06 → 0x07 → 0x0F，每步间隔 ≥150ms（文档 §7）
 *   7. 进入 200Hz 周期运行：每周期发 0x60FF 速度广播 + 0x080 触发帧（文档 §8/§9）
 *
 * 【循环运行】
 *   - SendVelocity：rad/s → int32 plus/s（×524288/2π），4 节点打包成 0x60FF 广播帧
 *   - 同周期发 0x080##000（标准帧、无 BRS）触发 4 路 TPDO 上报
 *   - OnRawFrame（由 CanInterface 原始帧回调驱动）按 TPDO COB-ID 解析：
 *       0x180+N 4B 速度 int32 plus/s；0x280+N 2B 状态字 0x6041；
 *       0x380+N 2B 故障码 0x603F；0x480+N 4B 温度 0x2779
 *   - GetFeedback：取指定节点的统一 WheelFeedback，按速度路时间戳判新鲜度
 *
 * 【与老协议的差异 / 待确认项】
 *   - 新协议不上报位置 q 与力矩 tau，WheelFeedback 中这两项恒 0（PV 不需要）
 *   - 广播帧 0x0636F000 为意优私有封装（A5 5A 头 + 6 子帧 + CRC16-CCITT），
 *     非标准 CANopen，驱动与固件强绑定
 *   - 节点 ID 1~4 ↔ FL/FR/HL/HR 映射、0x6041 状态字位定义需上电 candump 核对
 */

#ifndef ANCNW1_CANOPEN_WHEEL_DRIVER_HPP
#define ANCNW1_CANOPEN_WHEEL_DRIVER_HPP

#include "transport/ancnW1_can_interface.hpp"
#include "wheels/ancnW1_wheel_driver_base.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <utility>
#include <vector>

namespace ancn_w1
{

class CanOpenWheelDriver : public WheelDriverBase
{
public:
    /// 广播帧扩展 CAN ID（文档附录 A：6 子帧 SDO 打包，CAN-FD BRS=1）
    static constexpr uint32_t kBroadcastCanId = 0x0636F000;
    /// 触发帧 CAN ID（文档 §9：标准帧、无 BRS，等效 SYNC 触发 4 路 TPDO）
    static constexpr uint32_t kTriggerCanId = 0x0080;
    /// NMT 控制帧 CAN ID（文档 §2/§5：标准帧、无 BRS）
    static constexpr uint32_t kNmtCanId = 0x0000;
    /// 编码器分辨率：524288 plus = 1 转（2^19）
    static constexpr double kPlusPerRev = 524288.0;
    /// 单条广播帧最多子序列数（64B 扣除帧头 2B + CRC 2B = 60B = 6×10B）
    static constexpr size_t kMaxSubFrames = 6;
    /// 本项目轮毂节点数（FL/FR/HL/HR）
    static constexpr size_t kNumNodes = 4;

    /**
     * @param can 底层 CAN 接口（生命周期由 rl_real 管理；须已 Open 轮毂总线 can2）
     * @param node_ids 4 个轮毂设备 ID（对应 FL/FR/HL/HR），来自 base.yaml wheel_node_ids
     * @param v_max 速度钳位上限（rad/s），来自 base.yaml wheel_v_max（默认 60）
     */
    CanOpenWheelDriver(CanInterface *can, const std::vector<int> &node_ids, float v_max = 60.0f);
    /// 析构时注销原始帧回调，避免接收线程持有已析构对象的 this（悬垂）
    ~CanOpenWheelDriver() override;

    CanOpenWheelDriver(const CanOpenWheelDriver &) = delete;
    CanOpenWheelDriver &operator=(const CanOpenWheelDriver &) = delete;

    // ===== WheelDriverBase 接口 =====

    /**
     * @brief 上电 7 步握手（文档 §2~§7），严格按 NMT预操作→心跳→TPDO映射→
     *        NMT操作→PV模式→使能序列的顺序执行
     * @return true=握手帧全部发出；false=总线未打开或参数非法
     * @note 文档 §4.2 允许 PDO 映射连发不等应答、使能序列每步间隔 ≥150ms；
     *       本实现按文档加延时，未做严格 SDO 应答校验（如需可扩展 0x580+N 监听）。
     */
    bool Init() override;

    /// 使能（新协议在 Init 第 6 步完成 0x6040=0x0F，此处幂等返回 can 是否就绪）
    bool Enable() override;
    /// 失能：0x6040=0x00 广播（文档 §10），失能后电机自由态注意坡道溜车
    bool Disable() override;

    /**
     * @brief 200Hz 下发 4 轮目标速度（文档 §8）
     * @param wheel_rad_s 下标 i 对应 node_ids_[i]（项目约定 FL/FR/HL/HR）
     *        内部先按 ±v_max 钳位再换算成 int32 plus/s，打包一条 0x60FF 广播帧，
     *        随后发 0x080 触发帧（文档 §9）拿 TPDO 上报
     */
    bool SendVelocity(const std::array<float, 4> &wheel_rad_s) override;

    /**
     * @brief 取节点最新反馈并按速度路时间戳判新鲜度
     * @param node 设备 ID（须在 node_ids_ 中）
     * @param[out] fb 统一反馈：dq(0x606C) / status(0x6041) / fault(0x603F) /
     *            temp_c(0x2779)；q 与 tau 新协议无，恒 0
     * @param max_age 新鲜度阈值（如 20ms）；@param age_out 可选输出年龄
     */
    bool GetFeedback(uint8_t node, WheelFeedback *fb,
                     std::chrono::milliseconds max_age,
                     std::chrono::milliseconds *age_out = nullptr) override;

    /// 协议名（启动日志用）
    const char *ProtocolName() const override { return "canopen"; }

private:
    /// 一条 SDO 应答（CAN ID 0x580+N，数据 8 字节，见文档 §4.1/§7）
    struct SdoResponse
    {
        uint8_t node = 0;     ///< 节点 ID = can_id & 0x0F
        uint8_t cmd = 0;      ///< 首字节：0x60=写入成功，0x80=Abort
        uint16_t index = 0;   ///< 对象字典索引（data[1..2] 小端）
        uint8_t sub = 0;      ///< 子索引（data[3]）
        bool abort = false;   ///< cmd==0x80 时为 true
    };

    /// 单个节点的 4 路 TPDO 缓存（各路异步到达，各自更新时间戳）
    struct NodeSlots
    {
        float dq = 0.0f;                        ///< 实际速度 rad/s（0x180+N）
        uint16_t status = 0;                    ///< 状态字 0x6041（0x280+N）
        uint16_t fault = 0;                     ///< 故障码 0x603F（0x380+N）
        float temp_c = 0.0f;                    ///< 温度 ℃（0x480+N）
        std::chrono::steady_clock::time_point ts_vel{};  ///< 速度路到达时刻（新鲜度主依据）
        bool has_vel = false;
    };

    // ---- 广播帧与 SDO 编解码（文档附录 A/B）----

    /// CRC16-CCITT：初值 0xFFFF，多项式 0x1021（无反射、无异或输出）
    static uint16_t Crc16Ccitt(const uint8_t *data, size_t len);

    /**
     * @brief 把 1~6 条 SDO 打包成一条 64 字节广播帧
     * @param subs 每项 = (设备 ID, 8 字节 SDO 命令)；子头 = ((8<<12)|(0x600+node)) 大端
     * @param[out] out 长度 64：[0..1]=A5 5A，[2..61]=子帧，[62..63]=CRC(大端)
     */
    static void EncodeBroadcast(
        const std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> &subs,
        uint8_t out[64]);

    /// SDO expedited 1 字节写：2F idx_lo idx_hi sub val 00 00 00
    static std::array<uint8_t, 8> SdoWrite1(uint16_t index, uint8_t sub, uint8_t val);
    /// SDO expedited 2 字节写：2B idx_lo idx_hi sub v_lo v_hi 00 00
    static std::array<uint8_t, 8> SdoWrite2(uint16_t index, uint8_t sub, uint16_t val);
    /// SDO expedited 4 字节写：23 idx_lo idx_hi sub v0 v1 v2 v3
    static std::array<uint8_t, 8> SdoWrite4(uint16_t index, uint8_t sub, uint32_t val);

    /// 发一条广播帧（0x0636F000，eff=true，brs=true）
    bool SendBroadcast(const std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> &subs);
    /// 发 NMT 命令帧（0x000，标准帧，无 BRS，2 字节：命令 + 节点 ID）
    bool SendNmt(uint8_t cmd, uint8_t node);
    /// 发 0x080 触发帧（标准帧，无 BRS，1 字节 0x00）
    bool SendTrigger();

    /**
     * @brief 发一条广播帧并等待该步所有 SDO 应答（文档 §4.1/§7）
     * @param subs 本步发出的 (节点, SDO) 列表，期望收到 subs.size() 条应答
     * @param step_name 步骤名（失败日志用）
     * @param timeout_ms 应答超时（文档 §7 为 3000ms）
     * @return true=全部节点回 0x60（成功）；false=任一节点回 0x80 Abort 或超时
     * @note 发帧前清空应答缓存，避免上一步残留应答被误算；NMT 帧无 SDO 应答不走此函数。
     */
    bool SendBroadcastAndWait(
        const std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> &subs,
        const char *step_name, int timeout_ms = 3000);

    /**
     * @brief 等待 expected 条 SDO 应答到达（由 OnRawFrame 收集并唤醒）
     * @return true=收齐 expected 条且无 Abort；false=超时或收到 0x80 Abort
     */
    bool WaitSdoResponses(size_t expected, int timeout_ms);

    // ---- 握手各步骤（Init 按序调用，方法名即步骤）----

    /// 步骤 1：NMT 预操作（000#80NN，逐节点）
    bool StepNmtPreOperational();
    /// 步骤 2：心跳周期 1000ms（0x1017:00，4 节点一帧）
    bool StepHeartbeat();
    /// 步骤 3：4 路 TPDO 映射（4 路 × 4 节点 = 16 条广播帧）
    bool StepTpdoMapping();
    /// 步骤 4：NMT 操作（000#01NN，逐节点）
    bool StepNmtOperational();
    /// 步骤 5：PV 模式（0x6060=3，4 节点一帧）
    bool StepSetPvMode();
    /// 步骤 6：PV 使能序列（0x6040 = 0x06 → 0x07 → 0x0F，每步间隔 ≥150ms）
    bool StepEnableSequence();

    /**
     * @brief 生成某一路 TPDO 的 6 条 SDO 子帧（文档 §4.1/§4.2）
     * @param node 设备 ID（1~4）
     * @param pdo 路序号 0..3 → TxPDO1..4；通信对象 0x1800+pdo、映射对象 0x1A00+pdo、
     *            COB-ID = (0x180+pdo*0x100)+node、映射条目见 cpp 表
     * @return 6 个 (node, SDO) 子帧，供 SendBroadcastAndWait 等应答或 EncodeBroadcast 打包
     */
    static std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>>
    BuildTpdoMapSubs(uint8_t node, int pdo);
    /// 将 BuildTpdoMapSubs 打包成 64 字节广播帧（离线单测用）
    static std::array<uint8_t, 64> BuildTpdoMapFrame(uint8_t node, int pdo);

    // ---- 运行期 ----

    /// CanInterface 原始帧回调：解析 4 路 TPDO，更新 NodeSlots
    void OnRawFrame(uint32_t can_id, const uint8_t *data, size_t len);

    /// 速度单位换算：rad/s → int32 plus/s（先钳位再换算）
    int32_t VelocityRadToPlus(float rad_s) const;
    /// 速度单位换算：int32 plus/s → rad/s
    static float PlusToVelocityRad(int32_t plus);

    CanInterface *can_;
    std::array<uint8_t, 4> node_ids_{1, 2, 3, 4};  ///< 设备 ID（下标 i → FL/FR/HL/HR）
    float v_max_;                                   ///< 速度钳位上限（rad/s）

    /// 每节点 TPDO 缓存（下标 = 设备 ID 1~4；由接收线程写、主线程读，各自加锁）
    std::array<NodeSlots, 5> slots_{};
    mutable std::array<std::mutex, 5> slot_mtx_{};

    /// SDO 应答缓存（仅握手期由 OnRawFrame 收集；运行期不收集，避免每周期 0x60FF
    /// 的应答无限堆积导致 OOM）。由 SendBroadcastAndWait 在每步发帧前置 true、等完置 false。
    std::vector<SdoResponse> sdo_responses_;
    std::atomic<bool> collecting_sdo_{false};  ///< 是否处于握手应答收集窗口
    std::mutex sdo_resp_mtx_;
    std::condition_variable sdo_resp_cv_;
};

}  // namespace ancn_w1

#endif  // ANCNW1_CANOPEN_WHEEL_DRIVER_HPP
