/*
 * Copyright (c) 2024-2025 ancn
 * SPDX-License-Identifier: Apache-2.0
 *
 * ancnW1 真机节点实现
 * ----------------------------------------
 * 启动流程详见 include/rl_real_ancnW1.hpp 注释。
 *
 * 本文件是 motor_driver + motor_fsm + RL 的"装配层"：
 *   - 构造时建立 3 个模块的依赖关系
 *   - SetCommand() 把 RobotCommand 转换为 3 帧 CAN-FD
 *   - GetState() 把电机反馈填回 RobotState
 *
 * 关键设计决策：
 *   1. 电机 Kp/Kd 字段强制置 0（避免与 tau 里的 PD 项重复 → 等效刚度从 3*rl_kp 变回 2*rl_kp）
 *   2. 轮子电机用纯速度模式（dq 有值，q=0x8000 编码的 0）
 *   3. CAN ID 始终用 0x00（手册 §3.2.1 主站 CANID）
 *   4. msgid 单调递增，便于上层定位丢失/乱序的帧
 */

#include "rl_real_ancnW1.hpp"

#include <algorithm>  // std::min / std::max（黑匣子尺寸防御、统计取值）
#include <chrono>
#include <csignal>    // signal() / sig_atomic_t（主线程退出等待）
#include <cstring>    // std::memcpy（IMU 缓存拷贝）
#include <iomanip>    // std::fixed / std::setprecision（统计输出对齐）
#include <iostream>
#include <thread>

#include <unistd.h>  // sleep()（主线程退出等待）

#include "logger.hpp"

namespace ancn_w1
{

// ============================================================================
// 构造 / 析构
// ============================================================================

RL_Real_AncnW1::RL_Real_AncnW1(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    // 1. 读 yaml 配置
    this->robot_name = "ancnW1";
    this->ReadYaml(this->robot_name, "base.yaml");

    // 1.1 日志：尽早初始化，之后所有输出都带时间戳并落盘
    //     log_dir 可在 base.yaml 覆盖（默认 logs/），便于把日志指到大容量分区
    Logger::Instance().Init(this->params.Get<std::string>("log_dir", "logs"),
                            LogLevel::Info, true, true);
    ANCN_INFO("ROBOT") << "========== ancnW1 startup ==========";
    ANCN_INFO("ROBOT") << "log file: " << Logger::Instance().FilePath();

    // 1.5 缓存接线映射（热路径上不允许解析 YAML）
    //     leg_motor_map: 12 项，policy 顺序 → [CAN 总线索引, 电机 ID]
    leg_motor_map_ = this->params.Get<std::vector<std::vector<int>>>(
        "leg_motor_map", std::vector<std::vector<int>>{});
    wheel_node_ids_ = this->params.Get<std::vector<int>>(
        "wheel_node_ids", std::vector<int>{1, 2, 3, 4});
    if (leg_motor_map_.size() < static_cast<size_t>(kNumLegJoints))
    {
        // 缺省映射：policy 0~5 → can0 电机 1~6，policy 6~11 → can1 电机 1~6
        leg_motor_map_.clear();
        for (int i = 0; i < kNumLegJoints; ++i)
        {
            leg_motor_map_.push_back({i / kJointsPerBus, i % kJointsPerBus + 1});
        }
        ANCN_WARN("ROBOT") << "leg_motor_map not configured, using default "
                  << "(can0: 1-6, can1: 1-6)" << std::endl;
    }

    // 2. 加载状态机（fsm_ancnW1 已在 fsm_robot/fsm_ancnW1.hpp 通过 FSMManager 注册）
    if (FSMManager::GetInstance().IsTypeSupported(this->robot_name))
    {
        auto fsm_ptr = FSMManager::GetInstance().CreateFSM(this->robot_name, this);
        if (fsm_ptr)
        {
            this->fsm = *fsm_ptr;
        }
    }
    else
    {
        ANCN_ERROR("ROBOT") << "FSM not registered for "
                  << this->robot_name << std::endl;
    }

    // 3. 关节数 / 输出 / 控制的基本初始化（数据源是 base.yaml 的 num_of_dofs）
    //
    // ⚠ 这里**刻意不调用 InitRL()**，这是修掉的一个致命 bug：
    //
    //   InitRL(robot_config_path) 的参数是"机器人/配置"形式的路径，
    //   例如 "ancnW1/robot_lab"，**不是 robot_name**。
    //   早期版本写的是 InitRL(this->robot_name) 即 "ancnW1"，于是：
    //     读 policy/ancnW1/config.yaml（不存在，真正的文件在 robot_lab/ 下）
    //     → ReadYaml 捕获 BadFile 后静默 return，params 里没有 model_name
    //     → model_name 取到空串，model_path 变成 ".../ancnW1/"
    //     → load_model() 抛 "Unknown model file extension: ."
    //     → 构造函数里没人接，std::terminate 直接核心转储。
    //   表现为：**真机一上电就 abort，连 Passive 都进不去**（exit code 134）。
    //
    //   模型与观测的真正初始化交给 FSMManager 按需完成：
    //   进入 RLFSMStateRLLocomotion 时，该状态的 Enter() 会调用
    //   InitRL("ancnW1/robot_lab")，并且带 try/catch 兜底
    //   （见 fsm_robot/fsm_ancnW1.hpp 的 RLLocomotion::Enter）。
    //   RunModel() 有 rl_init_done 前置判断，未进入行走态时不会碰 obs，
    //   因此构造阶段不做 RL 初始化是安全的。
    //
    //   顺带的好处：不必在启动时白白加载一次模型，等真正要用时再加载。
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));
    this->InitOutputs();
    this->InitControl();

    // 缓存热路径常量：UpdateObservability/BuildBlackboxFrame 每 5ms 都要用，
    // 不能每次都去 YAML map 里查（200Hz × 多次 = 无谓开销）
    num_dofs_ = this->params.Get<int>("num_of_dofs");
    control_dt_ms_ = static_cast<double>(this->params.Get<float>("dt")) * 1000.0;

    // 4. 配置电机类型表（BOM 确认后填具体型号阈值）
    ConfigureMotorTypes();

    // 5. 打开 2 条 CAN-FD 关节总线（默认 can0 / can1，base.yaml 的 joint_can_ifs 可覆盖）
    //    每条总线 6 个电机，恰好填满单帧 6 槽位 —— 架构上解决 Q2
    auto joint_ifs = this->params.Get<std::vector<std::string>>(
        "joint_can_ifs", std::vector<std::string>{"can0", "can1"});
    can_opened_ = true;
    for (int bus = 0; bus < kJointBusCount; ++bus)
    {
        const std::string ifname = (bus < static_cast<int>(joint_ifs.size()))
                                       ? joint_ifs[bus]
                                       : (bus == 0 ? "can0" : "can1");
        can_fd_[bus] = std::make_unique<CanInterface>();
        if (!can_fd_[bus]->Open(ifname))
        {
            ANCN_ERROR("ROBOT") << "failed to open joint CAN-FD bus " << bus
                      << " ('" << ifname << "'), check `ip link` and root permission"
                      << std::endl;
            can_opened_ = false;
            continue;
        }
        can_fd_[bus]->StartReceiveThread();
    }
    if (can_opened_)
    {
        // 等待 100ms 让首批反馈填充
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // 6. 初始化 IMU（Hipnuc RS-485，HI91/HI92 帧，见 ancnW1_imu_hipnuc.hpp）
    imu_initialized_ = InitImu();
    if (!imu_initialized_)
    {
        ANCN_WARN("ROBOT") << "IMU not initialized, using stub "
                  << "(q=identity, gyro=0, accel=0). OBSERVATIONS WILL BE WRONG."
                  << std::endl;
    }

    // 7. 每条总线一套 MotorFsm，各自使能自己的 6 个电机
    //    （MotorFsm 内部按 6 个/帧切分，6 个 ID 刚好一帧）
    if (can_opened_)
    {
        for (int bus = 0; bus < kJointBusCount; ++bus)
        {
            motor_fsm_[bus] = std::make_unique<MotorFsm>(can_fd_[bus].get(), &driver_);
            std::array<uint8_t, CanInterface::kMaxMotorId> ids{};
            for (int i = 0; i < kJointsPerBus; ++i)
            {
                ids[i] = static_cast<uint8_t>(i + 1);  // 每条总线 ID 1~6
            }
            motor_fsm_[bus]->SetMotorIds(ids);  // 其余 10 个槽位填 0 = 空位
            motor_fsm_[bus]->Enable();
        }
    }

    // 8. 可观测性：黑匣子（只分配内存，运行期无磁盘 IO）+ 启动配置快照
    blackbox_.Init(this->params.Get<std::string>("log_dir", "logs"));
    stats_window_start_ms_ = SteadyMs();
    last_control_us_ = SteadyUs();
    LogStartupSummary();

    // 9. 创建控制循环
    this->loop_keyboard_ = std::make_shared<LoopFunc>(
        "loop_keyboard", 0.05, std::bind(&RL_Real_AncnW1::KeyboardInterface, this));
    this->loop_control_ = std::make_shared<LoopFunc>(
        "loop_control", this->params.Get<float>("dt"),
        std::bind(&RL_Real_AncnW1::RobotControl, this));
    this->loop_rl_ = std::make_shared<LoopFunc>(
        "loop_rl", this->params.Get<float>("dt") * this->params.Get<int>("decimation"),
        std::bind(&RL_Real_AncnW1::RunModel, this));
}

RL_Real_AncnW1::~RL_Real_AncnW1()
{
    // 1. 停止循环
    //
    // ⚠ shutdown() 只把 _running 置 false 并通知，**并不会 join**：
    //   LoopFunc::start() 已经把线程 detach 了，joinable() 恒为 false，
    //   所以那个 `if (_thread.joinable()) _thread.join();` 永远不执行。
    //   线程要等自己下一轮循环才会检查 _running 并退出，
    //   最长的是 keyboard 线程（周期 50ms）。
    //   下面紧接着就要销毁成员（motor_fsm_ / can_ / loop_*），
    //   若不等待，仍可能有线程正访问这些对象 —— 概率性 use-after-free。
    //   留 60ms 余量（> 50ms 最长周期）。
    if (loop_keyboard_) loop_keyboard_->shutdown();
    if (loop_control_) loop_control_->shutdown();
    if (loop_rl_) loop_rl_->shutdown();
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    // 停止 IMU 接收线程（先于 CAN 关闭，避免析构顺序问题）
    if (imu_)
    {
        imu_->Close();
    }

    // 2. 失能所有电机（安全收尾）—— 两条总线各自失能自己的 6 个
    if (can_opened_)
    {
        bool any_disabled = false;
        for (auto &fsm : motor_fsm_)
        {
            if (fsm && fsm->State() == MotorFsmState::Enabled)
            {
                fsm->Disable();
                any_disabled = true;
            }
        }
        if (any_disabled)
        {
            // 等待 100ms 让失能指令发出
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // 3. 关闭 CAN 接口（自动停止接收线程）
    for (auto &can : can_fd_)
    {
        if (can)
        {
            can->Close();
        }
    }

    ANCN_INFO("ROBOT") << "shutdown complete";

    // 4. 导出黑匣子：即使本次运行没触发过故障，也保留最后 15s，
    //    便于复盘"为什么急停""为什么抖"这类没有明确故障码的问题。
    //    ⚠ 顺序不能反：Flush 自己也要写日志，必须早于 Logger::Close()。
    blackbox_.Flush("shutdown");
    Logger::Instance().Close();
}

void RL_Real_AncnW1::Run()
{
    if (!loop_keyboard_ || !loop_control_ || !loop_rl_)
    {
        ANCN_ERROR("ROBOT") << "loops not initialized" << std::endl;
        return;
    }
    loop_keyboard_->start();
    loop_control_->start();
    loop_rl_->start();
    float dt = this->params.Get<float>("dt");
    int dec = this->params.Get<int>("decimation");
    ANCN_INFO("ROBOT") << "running (keyboard=20Hz, control="
              << static_cast<int>(1.0f / dt) << "Hz, rl="
              << static_cast<int>(1.0f / (dt * dec)) << "Hz)" << std::endl;
}

// ============================================================================
// 配置电机类型表
// ============================================================================

void RL_Real_AncnW1::ConfigureMotorTypes()
{
    // ========================================================================
    // 12 个腿关节：P100MAX-S（BOM 已确认，2026-11-10）
    // 手册 §3.3.4：T_MAX = ±650 N·m，KD_MAX = 50，V_MAX = ±65 rad/s
    //             KP_MAX = 500（全型号统一），P_MIN/P_MAX = ±12.5（全型号统一）
    //
    // 注意这是**电机能力**，不是机构限幅：
    //   · 这里决定 16 位原始值 ↔ 物理量的映射区间，以及下发前的 clamp 上限
    //   · 策略/机构层限幅仍是 policy/ancnW1/base.yaml 的 torque_limits = 113 N·m
    //     （URDF effort 值，比电机能力小得多，先由 RL 输出侧 clamp 生效）
    //   → 两者不要混为一谈：把 torque_limits 也改成 650 会让策略输出放大 5.7 倍，
    //     等于把训练时的 effort 限制放开，直接失去平衡。
    // ========================================================================

    MotorTypeConfig default_cfg;          // 兜底：仍按 P 系列通用值
    default_cfg.p_min = -12.5f;
    default_cfg.p_max = 12.5f;
    default_cfg.v_min = -65.0f;
    default_cfg.v_max = 65.0f;
    default_cfg.kp_max = 500.0f;
    default_cfg.kd_max = 5.0f;
    default_cfg.t_min = -30.0f;
    default_cfg.t_max = 30.0f;
    driver_.SetAllMotorTypes(default_cfg);

    // 腿关节 = P100MAX-S
    MotorTypeConfig leg_cfg;
    leg_cfg.p_min = -12.5f;
    leg_cfg.p_max = 12.5f;
    leg_cfg.v_min = -65.0f;
    leg_cfg.v_max = 65.0f;
    leg_cfg.kp_max = 500.0f;
    leg_cfg.kd_max = 50.0f;               // ← 与 P55/P65 的 5 差 10 倍
    leg_cfg.t_min = -650.0f;
    leg_cfg.t_max = 650.0f;
    // 编号范围只到 6：base.yaml 的 leg_motor_map 是
    //   [[0,1],[0,2],[0,3],[0,4],[0,5],[0,6],   ← can0 电机 1~6
    //    [1,1],[1,2],[1,3],[1,4],[1,5],[1,6]]   ← can1 电机 1~6
    // 两条总线各自从 1 开始编号，types_ 表按 motor_id 索引、不区分总线，
    // 两边型号相同所以设 1~6 即可。7~16 保持兜底默认值，当前无电机占用。
    for (uint8_t id = 1; id <= 6; ++id)
    {
        driver_.SetMotorType(id, leg_cfg);
    }

    // ========================================================================
    // 4 个轮毂电机：走独立总线 can2 的 CANopen（CiA402），节点号 1~4，
    // 不经本私有协议，故不参与本表。型号仍未确认，将来若确认：
    //   W110-S / W150-S → V ±300, T ±30, KD_MAX 5
    //   W190-S          → V ±200, T ±50, KD_MAX 5
    // ========================================================================

    ANCN_INFO("ROBOT") << "motor types: legs (can0/can1 id 1-6) = P100MAX-S "
                          "(T ±650 N·m, KD_MAX 50, V ±65 rad/s)" << std::endl;
}

// ============================================================================
// IMU：Hipnuc 超核电子 CH0X0/HI 系列（串口 UART，HI91/HI92 帧）
// 协议依据《指令与编程手册 imu_cum_cn Rev 1.2》，驱动实现见 ancnW1_imu_hipnuc.cpp
// ============================================================================

bool RL_Real_AncnW1::InitImu()
{
    // 参数来自 base.yaml（平铺键）：
    //   imu_port          串口设备（RK3588 上如 /dev/ttyS7，USB 转串口为 /dev/ttyUSB0）
    //   imu_baud          波特率，须与模块 SERIALCONFIG 一致；500Hz 输出需 ≥460800
    //   imu_mount_rpy_deg 模块相对机体的安装角（roll/pitch/yaw，度），默认 [0,0,0]
    AncnW1HipnucImu::Config cfg;
    cfg.port = this->params.Get<std::string>("imu_port", "/dev/ttyUSB0");
    cfg.baud = this->params.Get<int>("imu_baud", 460800);
    auto rpy = this->params.Get<std::vector<float>>("imu_mount_rpy_deg",
                                                    std::vector<float>{0.0f, 0.0f, 0.0f});
    for (int i = 0; i < 3 && i < static_cast<int>(rpy.size()); ++i)
    {
        cfg.mount_rpy_deg[i] = static_cast<double>(rpy[i]);
    }

    imu_ = std::make_unique<AncnW1HipnucImu>();
    if (!imu_->Open(cfg))
    {
        imu_.reset();
        return false;
    }

    // 给接收线程一点时间，确认真的有帧进来（串口开着≠模块在发数据）
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    if (imu_->FrameCount() == 0)
    {
        ANCN_WARN("ROBOT") << "IMU port open but no frame received in 300ms: "
                  << "check module power / baud rate (" << cfg.baud
                  << "?) / wiring. frame_count=0" << std::endl;
    }
    return true;
}

void RL_Real_AncnW1::UpdateImuData()
{
    if (!imu_)
    {
        return; // 桩模式：保持初始值（identity 四元数 + 零角速度）
    }

    float quat[4], gyro[3], accel[3];
    if (!imu_->GetData(quat, gyro, accel))
    {
        return; // 还没收到首帧，保留上一周期值
    }

    {
        std::lock_guard<std::mutex> lock(imu_mtx_);
        std::memcpy(imu_quat_, quat, sizeof(imu_quat_));
        std::memcpy(imu_gyro_, gyro, sizeof(imu_gyro_));
        std::memcpy(imu_accel_, accel, sizeof(imu_accel_));
    }

    // 数据新鲜度告警：驱动线程掉线 / 串口断线时观测会冻结在旧值，
    // 策略对"恒定姿态"尚可容忍，但持续 >200ms 无更新必须提示（阈值 2 倍帧周期 @500Hz）
    // 注意必须限流：UpdateImuData 由 200Hz 控制环调用，一旦串口断线，
    // 不限流就是每秒 200 行日志，写盘开销反而会加剧控制周期抖动
    const long since_ms = imu_->MsSinceLastFrame();
    if (since_ms > 200)
    {
        ANCN_WARN_EVERY("IMU", "stale", 1000)
            << "data stale " << since_ms << "ms, frames=" << imu_->FrameCount()
            << " bad=" << imu_->BadFrameCount();
    }
}

// ============================================================================
// RL 接口实现
// ============================================================================

std::vector<float> RL_Real_AncnW1::Forward()
{
    // 与 go2 实现对齐（rl_real_go2.cpp:260）：
    //   1. model_mutex 保护模型热加载（try_to_lock 避免阻塞控制循环）
    //   2. 支持 history buffer（base.yaml 的 observations_history，ancnW1 为空 → 走 else 分支）
    //   3. clip_actions 裁剪（base.yaml 的 clip_actions_lower/upper）
    //
    // 注意：不要在这里直接 ComputeObservation() 后无条件 forward，
    //       否则模型重载时会与 Forward() 竞争导致崩溃。

    std::unique_lock<std::mutex> lock(this->model_mutex, std::try_to_lock);

    // 模型正在重新初始化 → 返回上一周期的动作，避免阻塞控制循环
    if (!lock.owns_lock())
    {
        ANCN_WARN("ROBOT") << "Model is being reinitialized, using previous actions" << std::endl;
        return this->obs.actions;
    }

    std::vector<float> clamped_obs = this->ComputeObservation();

    std::vector<float> actions;
    if (!this->params.Get<std::vector<int>>("observations_history").empty())
    {
        this->history_obs_buf.insert(clamped_obs);
        this->history_obs = this->history_obs_buf.get_obs_vec(this->params.Get<std::vector<int>>("observations_history"));
        actions = this->model->forward({this->history_obs});
    }
    else
    {
        actions = this->model->forward({clamped_obs});
    }

    if (!this->params.Get<std::vector<float>>("clip_actions_upper").empty() &&
        !this->params.Get<std::vector<float>>("clip_actions_lower").empty())
    {
        return clamp(actions,
                     this->params.Get<std::vector<float>>("clip_actions_lower"),
                     this->params.Get<std::vector<float>>("clip_actions_upper"));
    }
    else
    {
        return actions;
    }
}

/**
 * @brief 【RL 框架回调】把硬件状态填成策略期望的形式
 *
 * 由 RobotControl() 每个控制周期调用一次（dt=0.005s → 200Hz）。
 * 这是 rl_sdk 基类的纯虚函数，真机必须实现。
 *
 * 本函数只做两件事：
 *   ① 取 IMU 数据（姿态 + 角速度 + 加速度）
 *   ② 取 16 个电机的 CAN 反馈，并把"硬件物理顺序"重排成"策略顺序"
 *
 * ================== 索引换算（全模块最容易出错的地方）==================
 *
 * 系统里同时存在三种顺序，弄混会让机器人"换了另一条腿在动"：
 *
 *   ① policy 顺序 —— 策略/模型输入顺序，由 joint_names 定义，索引 0~15
 *        [fl_hip, fl_thigh, fl_calf, fr_hip, fr_thigh, fr_calf,
 *         hl_hip, hl_thigh, hl_calf, hr_hip, hr_thigh, hr_calf,  ← 先 12 个腿关节
 *         fl_wheel, fr_wheel, hl_wheel, hr_wheel]                ← 再 4 个轮子
 *
 *   ② physical 顺序 —— 硬件 / URDF / MJCF 顺序，按"每条腿"连续排列
 *        每条腿 4 个关节 (hip, thigh, calf, wheel)，所以轮子落在 3/7/11/15
 *
 *   ③ motor_id —— CAN 总线上电机的编号 = physical 索引 + 1，取值 1~16
 *
 *   换算关系（查表，base.yaml 提供）：
 *        physical_idx = joint_mapping[policy_idx]
 *        motor_id     = physical_idx + 1
 *
 *   实例（务必核对，轮子并不在最后）：
 *        policy 0  (fl_hip)   → physical 0  → motor 1
 *        policy 3  (fr_hip)   → physical 4  → motor 5
 *        policy 12 (fl_wheel) → physical 3  → motor 4     ← 注意不是 13
 *        policy 15 (hr_wheel) → physical 15 → motor 16
 *
 * @param[out] state 输出状态结构，各字段含义与单位：
 *        state->imu.quaternion[4]        姿态四元数 [w, x, y, z]，单位四元数（模长=1）
 *        state->imu.gyroscope[3]         机体系角速度 rad/s
 *        state->imu.accelerometer[3]     机体系加速度 m/s^2
 *        state->motor_state.q[16]        关节位置 rad       （下标为 policy 顺序）
 *        state->motor_state.dq[16]       关节速度 rad/s
 *        state->motor_state.tau_est[16]  关节力矩估计 N·m  （电机回传，非估算）
 *        注：motor_state.ddq / cur 反馈帧未提供，保持 0
 *
 * @note 某个电机本周期没取到反馈时，**保留上一次的值**而不是填 0。
 *       理由：16 个电机各自独立回帧，偶发丢一帧属正常；若填 0 会
 *       制造"关节瞬间跳到 0"的伪跳变，而策略观测包含 dof_pos/dof_vel，
 *       这种假跳变会让策略输出一个很大的纠错动作，真机可能直接弹起来。
 */
void RL_Real_AncnW1::GetState(RobotState<float> *state)
{
    if (state == nullptr)
    {
        return;
    }

    // ------------------------------------------------------------------
    // 步骤 1：IMU
    // imu_quat_/imu_gyro_/imu_accel_ 可能被 IMU 后台线程异步更新，
    // 因此用 imu_mtx_ 保护，避免读到"半更新"的数据（例如新的四元数配旧的角速度）。
    // ------------------------------------------------------------------
    {
        std::lock_guard<std::mutex> lock(imu_mtx_);
        // 注意顺序：rl_sdk 约定 quaternion 为 [w, x, y, z]（w 在前）
        state->imu.quaternion[0] = imu_quat_[0];   // w（实部）
        state->imu.quaternion[1] = imu_quat_[1];   // x
        state->imu.quaternion[2] = imu_quat_[2];   // y
        state->imu.quaternion[3] = imu_quat_[3];   // z
        for (int i = 0; i < 3; ++i)
        {
            state->imu.gyroscope[i]     = imu_gyro_[i];    // rad/s
            state->imu.accelerometer[i] = imu_accel_[i];   // m/s^2
        }
    }

    // ------------------------------------------------------------------
    // 步骤 2：12 个腿关节反馈（2 条 CAN-FD），policy 顺序 → (总线, 电机 ID)
    //         轮毂走 CANopen，驱动未实现前保留上一次值（不写 0，避免观测跳变）
    // ------------------------------------------------------------------
    int num_dofs = this->params.Get<int>("num_of_dofs");   // ancnW1 = 16

    for (int policy_idx = 0; policy_idx < num_dofs; ++policy_idx)
    {
        if (policy_idx >= kNumLegJoints)
        {
            continue;  // policy 12~15 = 轮毂，等 CANopen 驱动（见 WheelCommandStub）
        }

        int bus = 0;
        uint8_t motor_id = 0;
        PolicyLegToBusMotor(policy_idx, &bus, &motor_id);
        if (bus < 0 || bus >= kJointBusCount || !can_fd_[bus])
        {
            continue;
        }

        std::array<uint8_t, CanInterface::kFeedbackLen> raw{};
        MotorFeedback fb;

        // 两步：先取"新鲜"的原始 12 字节（超过 20ms 未更新的直接丢弃），
        // 再按该电机型号阈值解析成物理量。
        //
        // 为何不用 GetLatestFeedback：掉线后缓存里保留的仍是最后一帧，
        // 照旧喂给策略就等于用陈旧姿态闭环。这里丢掉过期帧，
        // 由下面的 else 分支保留上一拍的值（宁可冻住，也不能给假数据）。
        // 真正的停机决策在 MotorFsm::Tick()，此处只是不污染观测。
        std::chrono::milliseconds age{0};
        const bool fresh = can_fd_[bus]->GetLatestFeedbackFresh(
            motor_id, &raw, MotorFsm::kFeedbackTimeout, &age);

        // 反馈年龄供黑匣子记录：65535 表示"从未收到"，故障复盘时一眼能看出
        // 是"某个电机从开机就没通"还是"跑到一半掉了"
        motor_age_ms_[policy_idx] =
            (age == std::chrono::milliseconds::max())
                ? 0xFFFFu
                : static_cast<uint16_t>(std::min<int64_t>(age.count(), 0xFFFE));

        if (fresh && driver_.ParseFeedback(motor_id, raw.data(), raw.size(), &fb))
        {
            state->motor_state.q[policy_idx]       = fb.q;     // rad
            state->motor_state.dq[policy_idx]      = fb.dq;    // rad/s
            state->motor_state.tau_est[policy_idx] = fb.tau;   // N·m
            motor_status_[policy_idx] = fb.status;             // 状态位（供黑匣子记录）
            // ddq / cur 留 0（反馈帧无此字段；如需角加速度可另行差分外推）
        }
        // else：取不到反馈 → 不写，保留 state 里上一次的值（见 @note）
    }
}

/**
 * @brief 【RL 框架回调】把策略算出的关节指令下发给电机
 *
 * 由 RobotControl() 每个控制周期调用一次（200Hz），是 rl_sdk 的纯虚函数。
 *
 * 处理流程：
 *   ① 安全检查（空指针 / CAN 未开 / 电机状态机处于 Fault）
 *   ② 调 AssembleRunFrames() 把 16 个关节的指令拆成 3 帧 64 字节
 *   ③ 以主站 CANID=0x00 依次发出
 *
 * @param[in] command 策略输出的关节命令，字段含义（下标为 policy 顺序）：
 *        command->motor_command.q[16]     目标位置 rad
 *        command->motor_command.dq[16]    目标速度 rad/s
 *        command->motor_command.kp[16]    刚度（rl_kp，腿 40 / 轮 0）
 *        command->motor_command.kd[16]    阻尼（rl_kd，腿 1.0 / 轮 0.6）
 *        command->motor_command.tau[16]   前馈力矩 N·m（已含 rl_kp 的 PD 项）
 *
 * @note 为何 Fault 时直接 return 而不是发"零位零力矩"？
 *       故障可能源于通信异常，此时继续发帧只会加剧总线负担且无法保证送达；
 *       真正的断电保护由 MotorFsm 负责（它会把状态推向失能）。
 */
void RL_Real_AncnW1::SetCommand(const RobotCommand<float> *command)
{
    if (command == nullptr || !can_opened_)
    {
        return;
    }

    // 故障状态：不下发任何运行指令，由 MotorFsm 负责把电机导向失能
    // 两条总线任一 Fault 就整体停发（避免"一半腿动、一半腿不动"的拧麻花）
    for (auto &fsm : motor_fsm_)
    {
        if (fsm && fsm->State() == MotorFsmState::Fault)
        {
            return;
        }
    }

    // 1. 12 个腿关节 → 2 帧（每条总线一帧 6 槽位）
    //    msgid_counter_ 递增：下发的 MSGID 会被电机原样回显（手册 §3.2.2 注3）
    std::array<std::array<uint8_t, CanInterface::kMaxFrameLen>, kJointBusCount> frames;
    AssembleRunFrames(command, &frames, msgid_counter_++);

    // 2. 每帧发到对应总线。主站 CANID = 0x00（手册 §3.2.1）
    for (int bus = 0; bus < kJointBusCount; ++bus)
    {
        if (!can_fd_[bus])
        {
            continue;
        }
        if (!can_fd_[bus]->Send(0x00, frames[bus].data(), frames[bus].size()))
        {
            ++stats_send_fail_;
            // 必须限流：总线断掉后每周期都会失败，不限流会以 200 行/秒刷屏写盘
            ANCN_WARN_EVERY("CAN", "send_fail_" + std::to_string(bus), 1000)
                << "bus" << bus << " (" << can_fd_[bus]->Ifname()
                << ") send failed, err_count=" << can_fd_[bus]->ErrorCount();
        }
    }

    // 3. 轮毂命令（CANopen 驱动待实现）
    WheelCommandStub(command);
}

// ============================================================================
// policy 腿关节索引 → (总线, 电机 ID)
// ============================================================================

void RL_Real_AncnW1::PolicyLegToBusMotor(int policy_idx, int *bus, uint8_t *motor_id) const
{
    if (policy_idx >= 0 && policy_idx < static_cast<int>(leg_motor_map_.size()) &&
        leg_motor_map_[policy_idx].size() >= 2)
    {
        *bus = leg_motor_map_[policy_idx][0];
        *motor_id = static_cast<uint8_t>(leg_motor_map_[policy_idx][1]);
        return;
    }

    // 兜底：policy 0~5 → can0 电机 1~6；policy 6~11 → can1 电机 1~6
    *bus = policy_idx / kJointsPerBus;
    *motor_id = static_cast<uint8_t>(policy_idx % kJointsPerBus + 1);
}

// ============================================================================
// 轮毂 CANopen 占位
// ============================================================================

void RL_Real_AncnW1::WheelCommandStub(const RobotCommand<float> *command)
{
    (void)command;
    // 轮毂走 CANopen（CiA402 速度模式），驱动尚未实现（等厂商 EDS / 确认 PDO 映射）。
    // 在此之前**不发送任何半实现的 CANopen 帧** —— 宁可轮子自由，也不发错帧。
    // 影响：轮子不参与驱动，机器人只能靠 12 个腿关节站立，不能行走。
    if (!wheel_cmd_warned_)
    {
        wheel_cmd_warned_ = true;
        ANCN_WARN("ROBOT") << "wheel CANopen driver not implemented — "
                  << "wheel commands are dropped (nodes " << wheel_node_ids_.size()
                  << "). Robot cannot drive until this is done." << std::endl;
    }
}

// ============================================================================
// 控制循环
// ============================================================================

void RL_Real_AncnW1::RobotControl()
{
    // 0. 可观测性：必须放在最前面 —— 下面任何一条 return（Fault/安全态）
    //    都会跳过后续代码，若采样放在末尾，恰恰在最需要证据时不执行
    UpdateObservability(SteadyUs());

    // 1. 更新 IMU 数据（IMU 未初始化时桩函数直接返回，原值保持）
    UpdateImuData();

    // 2. 推进两条总线的电机状态机（检查反馈、超时、故障）
    //    Tick() 内部会读所有电机反馈，检测到故障会进 Fault
    for (auto &fsm : motor_fsm_)
    {
        if (fsm)
        {
            fsm->Tick();
        }
    }

    // 3. 读电机反馈 → 填 robot_state（按 joint_mapping 重排）
    this->GetState(&this->robot_state);

    // 4. FSM 决策（GetUp/GetDown/RL/Jitter/StepInPlace/StepTurn 等）
    //    把目标指令写入 this->robot_command
    this->StateController(&this->robot_state, &this->robot_command);

    // 5. 清输入
    this->control.ClearInput();

    // 6. 故障保护：任一总线 Fault 就不发运行指令（两半都停，避免拧麻花）
    for (int bus = 0; bus < kJointBusCount; ++bus)
    {
        if (motor_fsm_[bus] && motor_fsm_[bus]->State() == MotorFsmState::Fault)
        {
            MotorFaultRecord rec = motor_fsm_[bus]->LastFault();
            ANCN_WARN("ROBOT") << "motor fault on bus " << bus
                      << ", motor_id=" << static_cast<int>(rec.motor_id) << ", type="
                      << static_cast<int>(rec.type) << " — ClearFault() to retry" << std::endl;
            return;
        }
    }

    // 7. 兜底安全看门狗：策略/传感器崩溃时把指令覆盖为"阻尼缓降"。
    //    绝不能用"直接失能"兜底 —— 失能=关节零力矩，机身自由落体砸地，
    //    对自身和地面都是硬冲击。阻尼缓降 = tau = -kd·dq，机器人柔性瘫下。
    this->CheckSafety();
    if (this->safety_engaged_)
    {
        this->OverwriteToDampingCommand();
    }

    // 8. 发送指令到电机（按 leg/wheel 分流后打包 3 帧 CAN-FD）
    this->SetCommand(&this->robot_command);
}

// ============================================================================
// 可观测性：黑匣子采样 / 周期统计 / 启动快照（README_ancnW1.md §14）
//
// 为什么放在控制环最前面：下面的 RobotControl 有多条 return
// （电机 Fault、安全态），把采样放在末尾会导致"出问题时不记录"。
// ============================================================================

void RL_Real_AncnW1::UpdateObservability(int64_t now_us)
{
    const int64_t now_ms = now_us / 1000;

    // ---- 1. 控制周期统计 ----
    // 统计的是"相邻两次进入本函数的间隔"，即控制环**真实周期**，
    // 而不是 LoopFunc 配置的 dt —— 真机上两者经常对不上（调度延迟 / SD 卡抖动），
    // 只信配置值会漏掉"实际只跑到 120Hz"这类致命问题。
    if (last_control_us_ > 0 && now_us > last_control_us_)
    {
        const double period_ms = static_cast<double>(now_us - last_control_us_) / 1000.0;
        stats_period_sum_ms_ += period_ms;
        if (period_ms > stats_period_max_ms_)
        {
            stats_period_max_ms_ = period_ms;
        }
        ++stats_control_count_;

        if (control_dt_ms_ > 0.0 && period_ms > control_dt_ms_ * 1.5)
        {
            ++stats_overrun_;
        }
    }
    last_control_us_ = now_us;

    // ---- 2. 黑匣子采样（内部按 100Hz 降采样，这里 200Hz 调用不会超采样）----
    BlackboxFrame frame;
    BuildBlackboxFrame(&frame);
    blackbox_.Push(frame);
    blackbox_.Tick(now_ms);

    // ---- 3. 故障触发：只记一次首因 ----
    if (!blackbox_triggered_)
    {
        for (int bus = 0; bus < kJointBusCount; ++bus)
        {
            if (motor_fsm_[bus] && motor_fsm_[bus]->State() == MotorFsmState::Fault)
            {
                const MotorFaultRecord rec = motor_fsm_[bus]->LastFault();
                blackbox_triggered_ = true;
                // 文件名带总线/电机/故障类型，事后不用翻日志就知道大概是哪类问题
                blackbox_.Trigger("fsm_fault_b" + std::to_string(bus) + "_m" +
                                  std::to_string(static_cast<int>(rec.motor_id)) + "_t" +
                                  std::to_string(static_cast<int>(rec.type)));
                break;
            }
        }
        if (!blackbox_triggered_ && safety_engaged_)
        {
            blackbox_triggered_ = true;
            blackbox_.Trigger("safety_" + safety_reason_);
        }
    }

    // ---- 4. 每 5s 一条运行摘要 ----
    if (now_ms - stats_window_start_ms_ >= 5000)
    {
        LogPeriodicStats(now_ms);
    }
}

void RL_Real_AncnW1::BuildBlackboxFrame(BlackboxFrame *f)
{
    if (f == nullptr)
    {
        return;
    }

    f->t_ms = SteadyMs();
    f->wall_ms = WallMs();

    const int n = std::min(num_dofs_, static_cast<int>(BlackboxFrame::kMaxJoints));

    // 尺寸防御：万一 InitOutputs 还没跑，min 保证不会越界读
    const size_t sz = std::min(
        {static_cast<size_t>(n),
         this->robot_state.motor_state.q.size(),
         this->robot_state.motor_state.dq.size(),
         this->robot_state.motor_state.tau_est.size(),
         this->robot_command.motor_command.q.size(),
         this->robot_command.motor_command.dq.size(),
         this->robot_command.motor_command.kp.size(),
         this->robot_command.motor_command.tau.size()});

    f->num_joints = static_cast<uint8_t>(sz);

    for (size_t i = 0; i < sz; ++i)
    {
        f->q[i]        = this->robot_state.motor_state.q[i];
        f->dq[i]       = this->robot_state.motor_state.dq[i];
        f->tau_est[i]  = this->robot_state.motor_state.tau_est[i];
        f->q_cmd[i]    = this->robot_command.motor_command.q[i];
        f->dq_cmd[i]   = this->robot_command.motor_command.dq[i];
        f->kp[i]       = this->robot_command.motor_command.kp[i];
        f->tau_cmd[i]  = this->robot_command.motor_command.tau[i];
        f->status[i]   = (i < motor_status_.size()) ? motor_status_[i] : 0;
        f->age_ms[i]   = (i < motor_age_ms_.size()) ? motor_age_ms_[i] : 0xFFFF;
    }

    // IMU 缓存可能被接收线程异步更新，必须持锁拷贝
    {
        std::lock_guard<std::mutex> lock(imu_mtx_);
        for (int i = 0; i < 4; ++i) f->quat[i] = imu_quat_[i];
        for (int i = 0; i < 3; ++i)
        {
            f->gyro[i] = imu_gyro_[i];
            f->accel[i] = imu_accel_[i];
        }
    }

    f->safety = safety_engaged_ ? 1 : 0;
    for (int bus = 0; bus < kJointBusCount && bus < 2; ++bus)
    {
        f->fsm_state[bus] = motor_fsm_[bus]
                                ? static_cast<int8_t>(motor_fsm_[bus]->State())
                                : static_cast<int8_t>(-1);
    }
}

void RL_Real_AncnW1::LogStartupSummary()
{
    ANCN_INFO("ROBOT") << "joints=" << num_dofs_ << " (legs=" << kNumLegJoints
                       << ", wheels=" << (num_dofs_ - kNumLegJoints) << ")";

    for (int bus = 0; bus < kJointBusCount; ++bus)
    {
        if (can_fd_[bus])
        {
            ANCN_INFO("ROBOT") << "bus" << bus << " if=" << can_fd_[bus]->Ifname()
                               << (can_fd_[bus]->IsOpen() ? " open (CAN-FD 1M/5M)"
                                                         : " CLOSED");
        }
        else
        {
            ANCN_ERROR("ROBOT") << "bus" << bus << " not created";
        }
    }

    // 接线映射：这一组是"换了另一条腿在动"类问题的第一手证据
    for (int i = 0; i < kNumLegJoints; ++i)
    {
        int bus = 0;
        uint8_t mid = 0;
        PolicyLegToBusMotor(i, &bus, &mid);
        ANCN_INFO("ROBOT") << "map policy[" << i << "] -> can" << bus << " motor "
                           << static_cast<int>(mid);
    }

    if (!wheel_node_ids_.empty())
    {
        ANCN_WARN("ROBOT") << "wheel CANopen not implemented: " << wheel_node_ids_.size()
                           << " nodes, commands dropped (robot cannot drive)";
    }

    ANCN_INFO("ROBOT") << "feedback timeout: run=" << MotorFsm::kFeedbackTimeout.count()
                       << "ms startup=" << MotorFsm::kStartupFeedbackTimeout.count() << "ms";
    ANCN_INFO("ROBOT") << "motor thresholds: p=+-12.5 v=+-65 kp_max=500 kd_max=5 t=+-30 "
                       << "(BOM pending, README Q1)";
    ANCN_INFO("ROBOT") << "imu: " << (imu_initialized_ ? "ready" : "STUB (observations wrong)")
                       << ", port=" << this->params.Get<std::string>("imu_port", "/dev/ttyUSB0")
                       << ", baud=" << this->params.Get<int>("imu_baud", 460800);
}

void RL_Real_AncnW1::LogPeriodicStats(int64_t now_ms)
{
    const double window_s =
        (now_ms > stats_window_start_ms_) ? (now_ms - stats_window_start_ms_) / 1000.0 : 1.0;
    const uint64_t n = stats_control_count_;
    const double avg_ms = (n > 0) ? (stats_period_sum_ms_ / static_cast<double>(n)) : 0.0;

    // 每条总线一行：计数、反馈年龄、状态机
    for (int bus = 0; bus < kJointBusCount; ++bus)
    {
        if (!can_fd_[bus])
        {
            continue;
        }

        uint32_t age_max = 0;
        for (int slot = 1; slot <= kJointsPerBus; ++slot)
        {
            const auto age = can_fd_[bus]->FeedbackAge(static_cast<uint8_t>(slot));
            if (age == std::chrono::milliseconds::max())
            {
                age_max = 65535;  // 有电机从未收到，直接标出来
                break;
            }
            age_max = std::max(age_max, static_cast<uint32_t>(age.count()));
        }

        const MotorFsmState st = motor_fsm_[bus] ? motor_fsm_[bus]->State()
                                                 : MotorFsmState::Disabled;

        ANCN_INFO("STATS") << "bus" << bus << "(" << can_fd_[bus]->Ifname() << ")"
                           << " tx=" << can_fd_[bus]->TxCount()
                           << " rx=" << can_fd_[bus]->RxCount()
                           << " err=" << can_fd_[bus]->ErrorCount()
                           << " age_max=" << age_max << "ms"
                           << " fsm=" << MotorFsm::StateName(st);
    }

    // 一行汇总：真实控制频率、周期抖动、IMU、安全态、黑匣子
    ANCN_INFO("STATS") << std::fixed << std::setprecision(2)
                       << "ctrl " << (static_cast<double>(n) / window_s) << "Hz"
                       << " period avg=" << avg_ms << "ms max=" << stats_period_max_ms_ << "ms"
                       << " overrun=" << stats_overrun_ << "/" << n
                       << " | send_fail=" << stats_send_fail_
                       << " | imu frames=" << (imu_ ? imu_->FrameCount() : 0)
                       << " bad=" << (imu_ ? imu_->BadFrameCount() : 0)
                       << " stale=" << (imu_ ? imu_->MsSinceLastFrame() : -1) << "ms"
                       << " | safety=" << (safety_engaged_ ? 1 : 0)
                       << " bb=" << blackbox_.Size()
                       << (blackbox_.Pending() ? " (pending)" : "");

    stats_window_start_ms_ = now_ms;
    stats_control_count_ = 0;
    stats_period_sum_ms_ = 0.0;
    stats_period_max_ms_ = 0.0;
    stats_overrun_ = 0;
}

// ============================================================================
// 兜底安全看门狗（README_ancnW1.md §13）
//
// 分层兜底，本函数负责策略层以上的崩溃检测（电机层故障由 MotorFsm::Tick 负责）：
//   ① NaN/Inf：观测或指令含非有限值 —— 策略输出炸了/传感器坏帧
//   ② IMU 失联：300ms 无新帧 —— 观测里的 ang_vel/gravity 冻结在旧值，策略盲飞
//   ③ 机身翻倒：机体系重力 z 分量 |gz|<0.5（倾角>60°）持续 200ms —— 跌倒前兆
//   ④ RL 心跳丢失：RunModel 50Hz，300ms 无推理结果 —— 推理线程卡死
//
// 触发后进入阻尼缓降（tau = -kd·dq），按 Num5 复位。
// 设计原则：宁可误触发缓降，不可漏触发砸地。
// ============================================================================

void RL_Real_AncnW1::CheckSafety()
{
    const int num_dofs = this->params.Get<int>("num_of_dofs");

    // ---- 已在安全态：只处理复位（Num5 空闲键位，不与 0/1/2/3/4/9 状态键冲突）----
    if (safety_engaged_)
    {
        if (this->control.current_keyboard == Input::Keyboard::Num5 &&
            this->control.last_keyboard != Input::Keyboard::Num5)
        {
            safety_engaged_ = false;
            tilt_counter_ = 0;
            ANCN_INFO("ROBOT") << "SAFETY released (was: " << safety_reason_
                      << ") — FSM will take over on next state key" << std::endl;
        }
        else
        {
            // 节流日志：每 2s 提示一次仍处于安全态
            const int64_t now = SteadyMs();
            if (now - safety_last_log_ms_ > 2000)
            {
                safety_last_log_ms_ = now;
                ANCN_WARN("ROBOT") << "SAFETY damping descent active ("
                          << safety_reason_ << ") — press 5 to release" << std::endl;
            }
        }
        return;
    }

    // ---- ① NaN / Inf 检测（状态 + 指令）----
    auto has_nan = [](const std::vector<float> &v) {
        for (float x : v)
        {
            if (!std::isfinite(x))
            {
                return true;
            }
        }
        return false;
    };
    if (has_nan(this->robot_state.motor_state.q) || has_nan(this->robot_state.motor_state.dq) ||
        has_nan(this->robot_command.motor_command.q) ||
        has_nan(this->robot_command.motor_command.dq) ||
        has_nan(this->robot_command.motor_command.tau))
    {
        EngageSafety("NaN/Inf in state or command");
        return;
    }

    // ---- ② IMU 失联 ----
    if (imu_initialized_ && imu_)
    {
        const long stale_ms = imu_->MsSinceLastFrame();
        if (stale_ms > 300)
        {
            EngageSafety("IMU stale " + std::to_string(stale_ms) + "ms");
            return;
        }
    }

    // ---- ③ 机身翻倒（倾角 > 60° 持续 200ms）----
    if (rl_init_done)
    {
        // 机体系重力方向 z 分量：直立时 |gz|≈1，倾角 θ 时 |gz|=cosθ
        const std::vector<float> g_body =
            QuatRotateInverse(this->obs.base_quat, std::vector<float>{0.0f, 0.0f, -1.0f});
        if (std::fabs(g_body[2]) < 0.5f)
        {
            if (++tilt_counter_ > 40) // 200Hz × 40 = 200ms
            {
                EngageSafety("body tilt > 60 deg for 200ms (|gz|=" +
                             std::to_string(g_body[2]) + ")");
                return;
            }
        }
        else
        {
            tilt_counter_ = 0;
        }

        // ---- ④ RL 推理心跳丢失 ----
        if (last_rl_update_ms_ >= 0)
        {
            const long since_rl = static_cast<long>(SteadyMs() - last_rl_update_ms_);
            if (since_rl > 300) // 正常 20ms/次，300ms = 丢 15 个周期
            {
                EngageSafety("RL inference heartbeat lost " + std::to_string(since_rl) + "ms");
                return;
            }
        }
    }
}

void RL_Real_AncnW1::EngageSafety(const std::string &reason)
{
    safety_engaged_ = true;
    safety_reason_ = reason;
    tilt_counter_ = 0;
    safety_last_log_ms_ = SteadyMs();
    ANCN_ERROR("ROBOT") << "⚠ SAFETY ENGAGED: " << reason
              << " → switching to damping descent (press 5 to release)" << std::endl;
}

void RL_Real_AncnW1::OverwriteToDampingCommand()
{
    // 阻尼缓降指令（policy 顺序）：
    //   腿关节：kp=0、kd 字段发 0（AssembleRunFrames 强制 Kp/Kd=0，防双 PD），
    //           阻尼力矩由本函数直接算进前馈 tau：tau = -kd·dq —— 柔性瘫下
    //   轮关节：速度指令归零（电机内部速度环刹车），tau=0
    auto fixed_kd = this->params.Get<std::vector<float>>("fixed_kd");
    auto wheel_idx = this->params.Get<std::vector<int>>("wheel_indices");
    const int num_dofs = this->params.Get<int>("num_of_dofs");

    auto &cmd = this->robot_command.motor_command;
    for (int i = 0; i < num_dofs && i < static_cast<int>(fixed_kd.size()); ++i)
    {
        bool is_wheel = false;
        for (int w : wheel_idx)
        {
            if (w == i)
            {
                is_wheel = true;
                break;
            }
        }
        cmd.kp[i] = 0.0f;
        cmd.kd[i] = 0.0f;
        cmd.q[i] = this->robot_state.motor_state.q[i];
        if (is_wheel)
        {
            cmd.dq[i] = 0.0f; // 轮子刹停
            cmd.tau[i] = 0.0f;
        }
        else
        {
            cmd.dq[i] = 0.0f;
            // 阻尼力矩 = -kd·dq，方向恒对抗当前速度 —— 这是"软着陆"的关键
            cmd.tau[i] = -fixed_kd[i] * this->robot_state.motor_state.dq[i];
        }
    }
}

// ============================================================================
// 电机命令组装
// ============================================================================

void RL_Real_AncnW1::AssembleRunFrames(
    const RobotCommand<float> *command,
    std::array<std::array<uint8_t, CanInterface::kMaxFrameLen>, kJointBusCount> *frames,
    uint16_t msgid)
{
    // 算法（2 条 CAN-FD × 6 槽位）：
    //   1. 12 个腿关节（policy 0~11）按 leg_motor_map 落到 (总线, 槽位)
    //      槽位 = motor_id - 1（手册 §3.2.2：Byte2-11 第1槽 … Byte52-61 第6槽）
    //   2. Kp/Kd **原样透传**，不要清零（推导见下）
    //   3. 每条总线组一帧 64B，6 槽位恰好占满 —— 不存在跨帧寻址问题

    int num_dofs = this->params.Get<int>("num_of_dofs");

    std::array<std::array<MotorRunCommand, kJointsPerBus>, kJointBusCount> bus_cmds{};
    std::array<std::array<uint8_t, kJointsPerBus>, kJointBusCount> bus_ids{};
    for (int bus = 0; bus < kJointBusCount; ++bus)
    {
        for (int slot = 0; slot < kJointsPerBus; ++slot)
        {
            bus_ids[bus][slot] = static_cast<uint8_t>(slot + 1);  // 每条总线 ID 1~6
        }
    }

    // 1) policy → (总线, 槽位)
    for (int policy_idx = 0; policy_idx < num_dofs && policy_idx < kNumLegJoints; ++policy_idx)
    {
        int bus = 0;
        uint8_t motor_id = 0;
        PolicyLegToBusMotor(policy_idx, &bus, &motor_id);
        if (bus < 0 || bus >= kJointBusCount || motor_id < 1 || motor_id > kJointsPerBus)
        {
            continue;
        }

        MotorRunCommand cmd;
        cmd.q = command->motor_command.q[policy_idx];
        cmd.dq = command->motor_command.dq[policy_idx];
        cmd.kp = command->motor_command.kp[policy_idx];   // 原值透传（见下）
        cmd.kd = command->motor_command.kd[policy_idx];
        cmd.tau = command->motor_command.tau[policy_idx];
        bus_cmds[bus][motor_id - 1] = cmd;
    }

    // 2) Kp/Kd **原样透传**，不要清零！
    //
    //    依据 config.yaml 注释："position term twice (output_dof_tau +
    //    SetCommand's kp*(cmd_q - q)), so effective stiffness/damping = 2x，
    //    legs 40/1.0 == Isaac stiffness 80 / damping 2.0"
    //
    //    推导（手册 §3.1 阻抗模型）：
    //      电机力矩 = Kp*(q_cmd - q_fb) + Kd*(dq_cmd - dq_fb) + tau_ff
    //    透传时 Kp=rl_kp=40、tau_ff=output_dof_tau=40*(target-pos)-1.0*vel：
    //      = 80*(target-pos) - 2.0*vel   ← 正好等于 Isaac stiffness 80 / damping 2.0 ✓
    //    若清零，等效只剩 40 —— 机器人刚度腰斩、站不起来。
    //
    //    轮毂无此问题：轮毂走 CANopen，不经过本函数。

    // 3) 每条总线一帧
    for (int bus = 0; bus < kJointBusCount; ++bus)
    {
        driver_.BuildRunFrame(bus_ids[bus], bus_cmds[bus], msgid, &(*frames)[bus]);
    }
}

// ============================================================================
// 模型推理 + 决策循环
// ============================================================================

void RL_Real_AncnW1::RunModel()
{
    // 参照 go2 RunModel（rl_real_go2.cpp:212）
    // 注意：ancnW1 不观测 lin_vel（base.yaml observations 没有该项）

    if (this->rl_init_done)
    {
        this->episode_length_buf += 1;

        // 1. 填充观测（FSM 推入的指令已在上一周期写入 robot_command，
        //    RL 框架会在 ComputeOutput 时用 obs.actions = 历史 actions 做延迟输入）
        this->obs.ang_vel = this->robot_state.imu.gyroscope;
        this->obs.commands[0] = this->control.x;
        this->obs.commands[1] = this->control.y;
        this->obs.commands[2] = this->control.yaw;
        this->obs.base_quat = this->robot_state.imu.quaternion;
        this->obs.dof_pos = this->robot_state.motor_state.q;
        this->obs.dof_vel = this->robot_state.motor_state.dq;

        // 2. 模型推理（带 mutex 保护，模型热加载时不阻塞）
        this->obs.actions = this->Forward();

        // 2.5 RL 心跳打点：看门狗据此判断推理线程是否卡死（README §13）
        this->last_rl_update_ms_ = std::chrono::duration_cast<std::chrono::milliseconds>(
                                       std::chrono::steady_clock::now().time_since_epoch())
                                       .count();

        // 3. ComputeOutput：把 actions 转成 (pos, vel, tau) 目标
        this->ComputeOutput(this->obs.actions, this->output_dof_pos, this->output_dof_vel, this->output_dof_tau);

        // 4. 推入命令队列（基类 StateController 在 control loop 里消费）
        if (!this->output_dof_pos.empty())
        {
            this->output_dof_pos_queue.push(this->output_dof_pos);
        }
        if (!this->output_dof_vel.empty())
        {
            this->output_dof_vel_queue.push(this->output_dof_vel);
        }
        if (!this->output_dof_tau.empty())
        {
            this->output_dof_tau_queue.push(this->output_dof_tau);
        }
    }
}

}  // namespace ancn_w1

// ============================================================================
// main
// ============================================================================

// ============================================================================
// 信号处理与主循环
// ============================================================================

// 退出请求标志。
//   sig_atomic_t 是标准保证"信号处理函数可安全读写"的整型；
//   volatile 防止编译器把它缓存进寄存器，导致 while 循环看不到变化。
static volatile sig_atomic_t g_shutdown_requested = 0;

static void SignalHandler(int signum)
{
    // ⚠ 信号处理函数里**不能**调用 printf / std::cout / 日志器：
    //   它们内部有锁，若信号恰好打断正在写日志的线程，会永久死锁
    //   （表现为 Ctrl+C 按下去没反应）。write() 是 async-signal-safe 的，
    //   这里只用它输出一个固定字符串。
    const char msg[] = "\n[MAIN] signal received, shutting down...\n";
    (void)signum;
    const ssize_t ignored = ::write(STDOUT_FILENO, msg, sizeof(msg) - 1);
    (void)ignored;
    g_shutdown_requested = 1;
}

int main(int argc, char **argv)
{
    // 同时接管 SIGINT(Ctrl+C) 与 SIGTERM(kill / systemd stop)。
    // 两者都必须走"先失能电机、再关 CAN"的析构流程，不能被直接杀掉，
    // 否则电机可能停在使能状态。
    signal(SIGINT, SignalHandler);
    signal(SIGTERM, SignalHandler);

    ancn_w1::RL_Real_AncnW1 node(argc, argv);
    node.Run();

    // 阻塞主线程，直到收到退出信号。
    //
    // ⚠ 这一段**绝对不能省**，否则真机启动约 300ms 后必定 SIGSEGV：
    //
    //   LoopFunc::start() 内部把工作线程 detach() 掉了；
    //   于是 shutdown() 里的 `if (_thread.joinable()) _thread.join();`
    //   恒为 false —— 它只把 _running 置 false 就返回，**从未等待线程真正退出**。
    //   若 main 在 Run() 之后直接 return 0，node 立刻析构，
    //   而 keyboard / control / rl 三个分离线程仍在运行、仍在访问
    //   已销毁的 LoopFunc 与电机状态机成员 —— 典型的 use-after-free。
    //
    //   这正是回归测试中"启动 319ms 后段错误(退出码 139)"的根因。
    //   项目里其他真机（go2 / a1 / d1 / l4w4 / lite3）都有同样的等待兜住。
    //
    //   用 sleep(1) 而非忙等：CPU 占用可忽略，且它会被信号打断(EINTR)，
    //   使退出请求能在约 1 秒内得到响应。
    while (!g_shutdown_requested)
    {
        sleep(1);
    }

    ANCN_INFO("MAIN") << "exiting...";
    return 0;  // 返回后 node 析构 → 停循环 → 失能电机 → 关闭 CAN
}
