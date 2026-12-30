/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 意优轮毂电机驱动实现（CanOpenWheelDriver）
 * 协议：EYou-RP 轮毂模组 CANopen 终端指令集（CANopen CiA301 + DS402 PV + 意优广播封装）
 * 流程顺序与字节布局见配套 hpp 文件头，下面按"编解码 → 握手 → 运行期"分节实现。
 */

#include "wheels/ancnW1_canopen_wheel_driver.hpp"
#include "diag/ancnW1_log.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <thread>
#include <utility>
#include <condition_variable>

namespace ancn_w1
{

// ============================================================================
// 构造 / 单位换算
// ============================================================================

CanOpenWheelDriver::CanOpenWheelDriver(CanInterface *can,
                                       const std::vector<int> &node_ids,
                                       float v_max)
    : can_(can), v_max_(v_max)
{
    for (size_t i = 0; i < kNumNodes && i < node_ids.size(); ++i)
    {
        node_ids_[i] = static_cast<uint8_t>(node_ids[i]);
    }
}

CanOpenWheelDriver::~CanOpenWheelDriver()
{
    // 注销原始帧回调：接收线程可能仍持有本对象的 lambda，先清空再让对象销毁
    if (can_ != nullptr)
    {
        can_->SetRawFrameCallback(nullptr);
    }
}

int32_t CanOpenWheelDriver::VelocityRadToPlus(float rad_s) const
{
    // 先钳位到 ±v_max（安全线：错倍率时挡住全速飞转），再换算 plus/s
    // plus/s = rad/s × 524288 / 2π ≈ rad/s × 83434.3
    const float clamped = std::max(-v_max_, std::min(v_max_, rad_s));
    const double plus = static_cast<double>(clamped) * kPlusPerRev / (2.0 * M_PI);
    return static_cast<int32_t>(std::lround(plus));
}

float CanOpenWheelDriver::PlusToVelocityRad(int32_t plus)
{
    // rad/s = plus/s × 2π / 524288（文档 §8：417333 plus/s ≈ 5.00 rad/s）
    return static_cast<float>(static_cast<double>(plus) * 2.0 * M_PI / kPlusPerRev);
}

// ============================================================================
// 广播帧与 SDO 编解码（文档附录 A / B）
// ============================================================================

uint16_t CanOpenWheelDriver::Crc16Ccitt(const uint8_t *data, size_t len)
{
    // CRC16-CCITT：初值 0xFFFF，多项式 0x1021，无反射、无最终异或
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < len; ++i)
    {
        c ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b)
        {
            c = (c & 0x8000) ? static_cast<uint16_t>((c << 1) ^ 0x1021)
                             : static_cast<uint16_t>(c << 1);
        }
    }
    return c;
}

void CanOpenWheelDriver::EncodeBroadcast(
    const std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> &subs,
    uint8_t out[64])
{
    // 帧布局（64B）：
    //   [0..1]   A5 5A                       帧头
    //   [2..61]  6 子帧 × 10B                每子帧 = 2B 子头 + 8B SDO
    //            子头 = ((8<<12)|(0x600+node)) 大端；len=8, cobId=0x600+node → 0x860N
    //   [62..63] CRC16-CCITT(out[2..61])     大端
    std::memset(out, 0, 64);
    out[0] = 0xA5;
    out[1] = 0x5A;

    const size_t n = std::min(subs.size(), kMaxSubFrames);
    for (size_t i = 0; i < n; ++i)
    {
        const uint8_t node = subs[i].first;
        const size_t base = 2 + i * 10;
        const uint16_t sub_header = static_cast<uint16_t>((8u << 12) | (0x600u + node));
        out[base + 0] = static_cast<uint8_t>(sub_header >> 8);   // 大端高字节 = 0x86
        out[base + 1] = static_cast<uint8_t>(sub_header & 0xFF); // 大端低字节 = 0x0N
        std::memcpy(out + base + 2, subs[i].second.data(), 8);
    }

    const uint16_t crc = Crc16Ccitt(out + 2, 60);
    out[62] = static_cast<uint8_t>(crc >> 8);
    out[63] = static_cast<uint8_t>(crc & 0xFF);
}

std::array<uint8_t, 8> CanOpenWheelDriver::SdoWrite1(uint16_t index, uint8_t sub, uint8_t val)
{
    // 2F = expedited 1 字节写；Index/Sub 小端
    return {0x2F, static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>(index >> 8),
            sub, val, 0x00, 0x00, 0x00};
}

std::array<uint8_t, 8> CanOpenWheelDriver::SdoWrite2(uint16_t index, uint8_t sub, uint16_t val)
{
    // 2B = expedited 2 字节写；val 小端
    return {0x2B, static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>(index >> 8),
            sub, static_cast<uint8_t>(val & 0xFF), static_cast<uint8_t>(val >> 8), 0x00, 0x00};
}

std::array<uint8_t, 8> CanOpenWheelDriver::SdoWrite4(uint16_t index, uint8_t sub, uint32_t val)
{
    // 23 = expedited 4 字节写；val 小端
    return {0x23, static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>(index >> 8),
            sub, static_cast<uint8_t>(val & 0xFF), static_cast<uint8_t>((val >> 8) & 0xFF),
            static_cast<uint8_t>((val >> 16) & 0xFF), static_cast<uint8_t>((val >> 24) & 0xFF)};
}

bool CanOpenWheelDriver::SendBroadcast(
    const std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> &subs)
{
    if (can_ == nullptr || !can_->IsOpen() || subs.empty())
    {
        return false;
    }
    uint8_t out[64];
    EncodeBroadcast(subs, out);
    // 扩展帧 0x0636F000，BRS=1（##1）
    return can_->Send(kBroadcastCanId, out, 64, /*eff=*/true, /*brs=*/true);
}

bool CanOpenWheelDriver::SendNmt(uint8_t cmd, uint8_t node)
{
    if (can_ == nullptr || !can_->IsOpen())
    {
        return false;
    }
    // 标准帧 0x000，无 BRS，2 字节 [命令, 节点ID]（文档 §2: 000#8001 / §5: 000#0101）
    const uint8_t data[2] = {cmd, node};
    return can_->Send(kNmtCanId, data, 2, /*eff=*/false, /*brs=*/false);
}

bool CanOpenWheelDriver::SendTrigger()
{
    if (can_ == nullptr || !can_->IsOpen())
    {
        return false;
    }
    // 标准帧 0x080，无 BRS，1 字节 0x00（文档 §9: 080##000）
    const uint8_t data[1] = {0x00};
    return can_->Send(kTriggerCanId, data, 1, /*eff=*/false, /*brs=*/false);
}

bool CanOpenWheelDriver::WaitSdoResponses(size_t expected, int timeout_ms)
{
    // 在接收线程收集应答（OnRawFrame 处理 0x580+N），主线程在此等待收齐且无 Abort
    std::unique_lock<std::mutex> lock(sdo_resp_mtx_);
    const bool done = sdo_resp_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
        [&]
        {
            for (const auto &r : sdo_responses_)
            {
                if (r.abort) return true;  // 有 Abort 立即唤醒返回失败
            }
            return sdo_responses_.size() >= expected;
        });
    if (!done)
    {
        ANCN_WARN("WHEEL") << "CANopen SDO 应答超时：期望 " << expected
                           << " 条，实收 " << sdo_responses_.size() << " 条" << std::endl;
        return false;
    }
    for (const auto &r : sdo_responses_)
    {
        if (r.abort)
        {
            ANCN_WARN("WHEEL") << "CANopen SDO Abort：节点 " << static_cast<int>(r.node)
                               << " index=0x" << std::hex << r.index << std::dec
                               << " sub=" << static_cast<int>(r.sub) << std::endl;
            return false;
        }
    }
    return true;
}

bool CanOpenWheelDriver::SendBroadcastAndWait(
    const std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> &subs,
    const char *step_name, int timeout_ms)
{
    // 发帧前清空应答缓存并打开收集窗口，避免上一步残留应答被误算成本步成功；
    // 仅握手期打开窗口，运行期 SendVelocity 的 0x60FF 应答不会被收集（防 OOM）
    {
        std::lock_guard<std::mutex> lock(sdo_resp_mtx_);
        sdo_responses_.clear();
    }
    collecting_sdo_.store(true);
    if (!SendBroadcast(subs))
    {
        collecting_sdo_.store(false);
        ANCN_WARN("WHEEL") << "CANopen " << step_name << " 广播帧发送失败" << std::endl;
        return false;
    }
    // 每条 SDO 期望对应一个 0x580+N 应答（文档 §4.1/§7）
    const bool ok = WaitSdoResponses(subs.size(), timeout_ms);
    collecting_sdo_.store(false);
    if (!ok)
    {
        ANCN_WARN("WHEEL") << "CANopen " << step_name << " 应答校验失败" << std::endl;
    }
    return ok;
}

// ============================================================================
// 上电 7 步握手（Init 严格按序调用，顺序不可颠倒）
// ============================================================================

std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>>
CanOpenWheelDriver::BuildTpdoMapSubs(uint8_t node, int pdo)
{
    // 4 路 TPDO 通信/映射对象与 COB-ID（文档 §4.1 表 2-12）：
    //   pdo=0 TxPDO1: 通信 0x1800 映射 0x1A00 COB 0x180+N 实际速度 0x606C:00 32bit 条目 20 00 6C 60
    //   pdo=1 TxPDO2: 通信 0x1801 映射 0x1A01 COB 0x280+N 状态字   0x6041:00 16bit 条目 10 00 41 60
    //   pdo=2 TxPDO3: 通信 0x1802 映射 0x1A02 COB 0x380+N 故障码   0x603F:00 16bit 条目 10 00 3F 60
    //   pdo=3 TxPDO4: 通信 0x1803 映射 0x1A03 COB 0x480+N 电机温度 0x2779:00 32bit 条目 20 00 79 27
    static const uint16_t kCommIdx[4] = {0x1800, 0x1801, 0x1802, 0x1803};
    static const uint16_t kMapIdx[4]  = {0x1A00, 0x1A01, 0x1A02, 0x1A03};
    static const uint32_t kCobBase[4] = {0x180, 0x280, 0x380, 0x480};
    static const uint32_t kMapEntry[4] = {0x606C0020u, 0x60410010u, 0x603F0010u, 0x27790020u};

    const uint16_t comm = kCommIdx[pdo];
    const uint16_t map = kMapIdx[pdo];
    const uint32_t cob = kCobBase[pdo] + node;

    // 每路 6 步（文档 §4.1），6 条 SDO 各占一个子帧，cobId 全填该节点：
    //   1) 禁用 PDO     : 23 comm 01 <COB_ID|0x80000000>   bit31=1 禁用
    //   2) 传输类型=1   : 2F comm 02 01 01000000           同步周期，每收到 1 个 SYNC 上报
    //   3) 清映射       : 2F map  00 00 000000
    //   4) 写映射条目1  : 23 map  01 <kMapEntry[pdo] 小端>
    //   5) 映射个数=1   : 2F map  00 01 000000
    //   6) 启用 PDO     : 23 comm 01 <COB_ID>              bit31=0 启用
    std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> subs;
    subs.reserve(6);
    subs.emplace_back(node, SdoWrite4(comm, 0x01, cob | 0x80000000u));
    subs.emplace_back(node, SdoWrite1(comm, 0x02, 0x01));
    subs.emplace_back(node, SdoWrite1(map, 0x00, 0x00));
    subs.emplace_back(node, SdoWrite4(map, 0x01, kMapEntry[pdo]));
    subs.emplace_back(node, SdoWrite1(map, 0x00, 0x01));
    subs.emplace_back(node, SdoWrite4(comm, 0x01, cob));
    return subs;
}

std::array<uint8_t, 64> CanOpenWheelDriver::BuildTpdoMapFrame(uint8_t node, int pdo)
{
    auto subs = BuildTpdoMapSubs(node, pdo);
    std::array<uint8_t, 64> out{};
    EncodeBroadcast(subs, out.data());
    return out;
}

bool CanOpenWheelDriver::StepNmtPreOperational()
{
    // 步骤 1：逐节点发 NMT 进入 Pre-Operational（0x000#80NN）
    bool ok = true;
    for (size_t i = 0; i < kNumNodes; ++i)
    {
        ok &= SendNmt(0x80, node_ids_[i]);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    return ok;
}

bool CanOpenWheelDriver::StepHeartbeat()
{
    // 步骤 2：写 0x1017:00 = 1000ms（E8 03），4 节点打包一条广播帧，等 4 条应答
    std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> subs;
    for (size_t i = 0; i < kNumNodes; ++i)
    {
        subs.emplace_back(node_ids_[i], SdoWrite2(0x1017, 0x00, 0x03E8));
    }
    return SendBroadcastAndWait(subs, "心跳配置");
}

bool CanOpenWheelDriver::StepTpdoMapping()
{
    // 步骤 3：4 路 × 4 节点 = 16 条广播帧，每路 6 步合成一条（文档 §4.2）
    //         每帧 6 条 SDO 期望该节点回 6 条 0x580+N（文档 §4.1 "6 步全回 60"）
    bool ok = true;
    for (size_t i = 0; i < kNumNodes && ok; ++i)
    {
        for (int pdo = 0; pdo < 4 && ok; ++pdo)
        {
            auto subs = BuildTpdoMapSubs(node_ids_[i], pdo);
            ok = SendBroadcastAndWait(subs, "TPDO映射");
        }
    }
    return ok;
}

bool CanOpenWheelDriver::StepNmtOperational()
{
    // 步骤 4：逐节点发 NMT 进入 Operational（0x000#01NN）
    bool ok = true;
    for (size_t i = 0; i < kNumNodes; ++i)
    {
        ok &= SendNmt(0x01, node_ids_[i]);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    return ok;
}

bool CanOpenWheelDriver::StepSetPvMode()
{
    // 步骤 5：0x6060=3（Profile Velocity 模式），4 节点一帧，等 4 条应答
    std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> subs;
    for (size_t i = 0; i < kNumNodes; ++i)
    {
        subs.emplace_back(node_ids_[i], SdoWrite1(0x6060, 0x00, 0x03));
    }
    return SendBroadcastAndWait(subs, "PV模式");
}

bool CanOpenWheelDriver::StepEnableSequence()
{
    // 步骤 6：DS402 使能状态机 0x6040 = 0x06(Shutdown) → 0x07(Switch On) → 0x0F(Enable Operation)
    //         每步等 4 节点应答（文档 §7），再间隔 300ms（≥150ms）；
    //         任一步失败立即中止，不继续发后续状态（与 Init "失败即停"一致）
    static const uint8_t kSteps[3] = {0x06, 0x07, 0x0F};
    for (uint8_t ctrl : kSteps)
    {
        std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> subs;
        for (size_t i = 0; i < kNumNodes; ++i)
        {
            subs.emplace_back(node_ids_[i], SdoWrite1(0x6040, 0x00, ctrl));
        }
        if (!SendBroadcastAndWait(subs, "PV使能"))
        {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
    return true;
}

bool CanOpenWheelDriver::Init()
{
    if (can_ == nullptr || !can_->IsOpen())
    {
        return false;
    }
    // 注册原始帧回调：在 StartReceiveThread 之前调用，由 CanInterface::ReceiveLoop
    // 把每帧交给 OnRawFrame 解析 4 路 TPDO
    can_->SetRawFrameCallback(
        [this](uint32_t id, const uint8_t *data, size_t len)
        {
            this->OnRawFrame(id, data, len);
        });

    // 严格按 1~6 步顺序握手，任一步应答失败立即中止（不带着故障进运行），
    // 第 7 步之后进入 200Hz SendVelocity/SendTrigger 循环
    if (!StepNmtPreOperational())  return false;  // 1. NMT 预操作（无 SDO 应答）
    if (!StepHeartbeat())          return false;  // 2. 心跳 0x1017
    if (!StepTpdoMapping())        return false;  // 3. TPDO 映射（16 帧）
    if (!StepNmtOperational())     return false;  // 4. NMT 操作（无 SDO 应答）
    if (!StepSetPvMode())          return false;  // 5. PV 模式 0x6060=3
    if (!StepEnableSequence())     return false;  // 6. 使能 0x6040=06→07→0F
    return true;
}

bool CanOpenWheelDriver::Enable()
{
    // Init 第 6 步已完成 0x6040=0x0F 使能，此处幂等返回总线就绪状态
    return can_ != nullptr && can_->IsOpen();
}

bool CanOpenWheelDriver::Disable()
{
    // 文档 §10：0x6040=0x00 广播失能
    std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> subs;
    for (size_t i = 0; i < kNumNodes; ++i)
    {
        subs.emplace_back(node_ids_[i], SdoWrite1(0x6040, 0x00, 0x00));
    }
    return SendBroadcast(subs);
}

bool CanOpenWheelDriver::SendVelocity(const std::array<float, 4> &wheel_rad_s)
{
    if (can_ == nullptr || !can_->IsOpen())
    {
        return false;
    }
    // 步骤 7a：4 节点目标速度 0x60FF = int32 plus/s，打包一条广播帧
    std::vector<std::pair<uint8_t, std::array<uint8_t, 8>>> subs;
    subs.reserve(kNumNodes);
    for (size_t i = 0; i < kNumNodes; ++i)
    {
        const int32_t plus = VelocityRadToPlus(wheel_rad_s[i]);
        subs.emplace_back(node_ids_[i],
                          SdoWrite4(0x60FF, 0x00, static_cast<uint32_t>(plus)));
    }
    const bool ok = SendBroadcast(subs);
    // 步骤 7b：发 0x080##000 触发 4 路 TPDO 上报（文档 §9）
    SendTrigger();
    return ok;
}

// ============================================================================
// 反馈解析（CanInterface 原始帧回调）
// ============================================================================

void CanOpenWheelDriver::OnRawFrame(uint32_t can_id, const uint8_t *data, size_t len)
{
    // SDO 应答帧 0x580+N（文档 §4.1/§7）：
    //   数据 [0] = 0x60 写入成功 / 0x80 Abort，[1..2] = index 小端，[3] = sub
    //   仅握手期（collecting_sdo_=true）收集；运行期 0x60FF 每周期都有应答，
    //   若照收会以 800 条/秒无限堆积 → OOM，故运行期直接丢弃
    if ((can_id & 0x07F0u) == 0x0580u)
    {
        if (collecting_sdo_.load() && len >= 4)
        {
            SdoResponse r;
            r.node = static_cast<uint8_t>(can_id & 0x0Fu);
            r.cmd = data[0];
            r.index = static_cast<uint16_t>(data[1] | (static_cast<uint16_t>(data[2]) << 8));
            r.sub = data[3];
            r.abort = (r.cmd == 0x80u);
            {
                std::lock_guard<std::mutex> lock(sdo_resp_mtx_);
                sdo_responses_.push_back(r);
            }
            sdo_resp_cv_.notify_all();
        }
        return;  // 无论是否收集，SDO 应答都不进入下方 TPDO 解析
    }

    // 4 路 TPDO 按 (id & 0x00F0)==0x80 解析（文档 §9）：
    //   channel = (id>>8)-1，node = id & 0x0F
    //   0x180+N 4B 速度 int32 plus/s；0x280+N 2B 状态字 0x6041；
    //   0x380+N 2B 故障码 0x603F；0x480+N 4B 温度 ℃
    if ((can_id & 0x00F0u) != 0x0080u)
    {
        return;
    }
    const int channel = static_cast<int>((can_id >> 8) & 0x0Fu) - 1;
    const uint8_t node = static_cast<uint8_t>(can_id & 0x0Fu);
    if (channel < 0 || channel > 3 || node < 1 || node >= slots_.size())
    {
        return;
    }

    std::lock_guard<std::mutex> lock(slot_mtx_[node]);
    NodeSlots &s = slots_[node];
    const auto now = std::chrono::steady_clock::now();
    switch (channel)
    {
    case 0:  // TxPDO1：实际速度 int32 小端 plus/s
        if (len >= 4)
        {
            int32_t plus = 0;
            std::memcpy(&plus, data, 4);  // 小端（ARM/x86）
            s.dq = PlusToVelocityRad(plus);
            s.ts_vel = now;
            s.has_vel = true;
        }
        break;
    case 1:  // TxPDO2：状态字 u16 小端
        if (len >= 2)
        {
            s.status = static_cast<uint16_t>(data[0] | (static_cast<uint16_t>(data[1]) << 8));
        }
        break;
    case 2:  // TxPDO3：故障码 u16 小端（0=无故障）
        if (len >= 2)
        {
            s.fault = static_cast<uint16_t>(data[0] | (static_cast<uint16_t>(data[1]) << 8));
        }
        break;
    case 3:  // TxPDO4：电机温度 ℃（u16 小端，实测 0x001B=27℃）
        if (len >= 2)
        {
            s.temp_c = static_cast<float>(static_cast<uint16_t>(data[0] |
                       (static_cast<uint16_t>(data[1]) << 8)));
        }
        break;
    default:
        break;
    }
}

bool CanOpenWheelDriver::GetFeedback(uint8_t node, WheelFeedback *fb,
                                     std::chrono::milliseconds max_age,
                                     std::chrono::milliseconds *age_out)
{
    if (fb == nullptr || node < 1 || node >= slots_.size())
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(slot_mtx_[node]);
    const NodeSlots &s = slots_[node];
    const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - s.ts_vel);
    if (age_out != nullptr)
    {
        *age_out = s.has_vel ? age : std::chrono::milliseconds::max();
    }
    // 新鲜度以速度路（0x180+N）为准：控制环主要用 dq，速度路没来就判不可信
    if (!s.has_vel || age > max_age)
    {
        return false;
    }

    fb->q = 0.0f;        // 新协议不报位置
    fb->dq = s.dq;       // 0x606C 实际速度 rad/s
    fb->tau = 0.0f;      // 新协议不报力矩
    fb->temp_c = s.temp_c;
    fb->status = s.status;
    fb->fault = s.fault;

    // DS402 状态字 0x6041 按 0x006F 掩码判定（含 bit5 Quick stop；
    //   0x004F 会漏掉 bit5，导致 Operation enabled 0x0027 被掩成 0x0007 永远判不出使能）：
    //   0x0027 = Operation enabled；0x000F = Fault；0x0231 & 0x006F = 0x0021 = 就绪/未使能/无故障
    const uint16_t sw = s.status & 0x006Fu;
    fb->enabled = (sw == 0x0027u);
    fb->any_fault = (sw == 0x000Fu) || (s.fault != 0);
    return true;
}

}  // namespace ancn_w1
