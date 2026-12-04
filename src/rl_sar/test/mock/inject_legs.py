#!/usr/bin/env python3
# ============================================================================
# inject_legs.py —— 腿关节反馈注入器（智身奇点协议，vcan0/vcan1）
# 《静态联调测试规范》用例 1/3/4/7/8 的模拟"电机"侧
#
# 反馈帧布局（与 MotorDriver::ParseFeedback 互为镜像，motor_driver.cpp:277）：
#   Byte0-1  MSGID（小端，本注入器用递增计数）
#   Byte2-3  位置   16bit 对称映射（P ±12.5 rad，零位 = 0x8000 → 字节序 00 80）
#   Byte4-5  速度   16bit 对称映射（P 系列 ±65 rad/s）
#   Byte6-7  力矩   16bit 对称映射（P100MAX-S ±650 N·m）
#   Byte8    温度原始值   Byte9 状态码   Byte10 电压   Byte11 预留
#   CAN ID = 电机 ID（1~6），CAN-FD 帧
#
# 用法示例：
#   python3 inject_legs.py --interface vcan0 --scenario normal
#   python3 inject_legs.py --interface vcan1 --scenario zero
#   python3 inject_legs.py --interface vcan0 --scenario freeze          # 用例 8
#   python3 inject_legs.py --interface vcan0 --scenario fault --status-bit 3
# ============================================================================
import argparse, math, struct, sys, time

# 打包区间（必须与 base_mock.yaml / 电机 Pn3 一致；手册 §3.3.4 位置全型号 ±12.5）
P_MIN, P_MAX = -12.5, 12.5
V_MIN, V_MAX = -65.0, 65.0
T_MIN, T_MAX = -650.0, 650.0

# 状态码 bit 定义（与 ancnW1_motor_fsm.cpp 读取口径一致，上电核对）
STATUS_BITS = {1: "过压", 2: "过流", 3: "过温", 4: "过速", 5: "编码器", 6: "欠压"}


def to_u16_symmetric(x, x_min, x_max):
    """物理量 → 16bit 对称原始值；0 → 0x8000（字节序 00 80，规范 3.3.1(4)）"""
    if x <= x_min:
        return 0
    if x >= x_max:
        return 0xFFFF
    return round((x - x_min) / (x_max - x_min) * 65535.0)


def build_feedback(msgid, q, dq, tau, temp_c, status, voltage):
    p_raw = to_u16_symmetric(q, P_MIN, P_MAX)
    v_raw = to_u16_symmetric(dq, V_MIN, V_MAX)
    t_raw = to_u16_symmetric(tau, T_MIN, T_MAX)
    return struct.pack("<HHHHBBBBB", msgid & 0xFFFF, p_raw, v_raw, t_raw,
                       int(temp_c) & 0xFF, status & 0xFF, voltage & 0xFF, 0, 0)[:12]


def main():
    ap = argparse.ArgumentParser(description="腿关节反馈注入器（智身奇点协议）")
    ap.add_argument("--interface", default="vcan0", help="虚拟 CAN 接口名")
    ap.add_argument("--rate", type=float, default=500.0, help="注入周期 Hz")
    ap.add_argument("--scenario", default="normal",
                    choices=["normal", "zero", "out_of_range", "fault", "freeze"])
    ap.add_argument("--status-bit", type=int, default=3, help="fault 场景置位的状态 bit（3=过温）")
    ap.add_argument("--amplitude", type=float, default=0.5, help="normal 场景摆幅 rad")
    ap.add_argument("--period", type=float, default=4.0, help="normal 场景摆动周期 s")
    args = ap.parse_args()

    if args.scenario == "freeze":
        print(f"[legs {args.interface}] freeze 场景：立即退出，模拟总线断线")
        return

    try:
        import can
    except ImportError:
        sys.exit("需要 python-can：pip install python-can")

    bus = can.Bus(interface="socketcan", channel=args.interface, fd=True)
    print(f"[legs {args.interface}] 场景={args.scenario} @{args.rate}Hz，"
          f"6 电机 ID=1~6；Ctrl+C 停止")

    period_s = 1.0 / args.rate
    msgid = 0
    enabled = False   # 模拟电机使能状态：随主控广播指令变化，反映到状态码 bit0
    t0 = time.monotonic()
    try:
        while True:
            now = time.monotonic() - t0
            msgid = (msgid + 1) & 0xFFFF

            # 监听主控广播指令（手册 §3.2.1：主站 CANID=0x00，64B 帧，每槽位
            # 第 10 字节填指令码：使能 0xFC / 失能 0xFD / 设零 0xEF，其余 0xFF）。
            # 电机 FSM 靠反馈状态码 bit0 确认使能成功（单向广播无从站应答帧），
            # 所以注入器收到使能帧后要把后续反馈的 bit0 置 1——这才是真实电机行为。
            msg = bus.recv(timeout=0)
            if msg is not None and msg.arbitration_id == 0 and msg.is_fd \
                    and len(msg.data) >= 12 and all(b == 0xFF for b in msg.data[2:11]):
                if msg.data[11] == 0xFC and not enabled:
                    enabled = True
                    print(f"[legs {args.interface}] 收到使能广播(0xFC) → 状态码 bit0=1", flush=True)
                elif msg.data[11] == 0xFD and enabled:
                    enabled = False
                    print(f"[legs {args.interface}] 收到失能广播(0xFD) → 状态码 bit0=0", flush=True)

            for motor_id in range(1, 7):
                if args.scenario == "zero":
                    q, dq, tau, status = 0.0, 0.0, 0.0, 0x00
                elif args.scenario == "out_of_range":
                    # 越界角度（如 3.0 rad > ±2.5 限位）——反馈侧超限，观测应如实跟随
                    q, dq, tau, status = 3.0, 0.0, 0.0, 0x00
                elif args.scenario == "fault":
                    q = args.amplitude * math.sin(2 * math.pi * now / args.period)
                    dq, tau = 0.0, 0.0
                    status = 1 << args.status_bit
                else:  # normal：六电机正弦慢摆，dq/tau 同步给非零值
                    q = args.amplitude * math.sin(2 * math.pi * now / args.period
                                                  + 0.5 * motor_id)
                    dq = args.amplitude * (2 * math.pi / args.period) * \
                        math.cos(2 * math.pi * now / args.period + 0.5 * motor_id)
                    tau = 5.0 * math.sin(2 * math.pi * now / args.period)
                    status = 0x00
                if enabled:
                    status |= 0x01   # bit0=已使能（主控 MotorFsm::Tick 以此确认 Enabling→Enabled）
                frame = build_feedback(msgid, q, dq, tau, 40, status, 60)
                bus.send(can.Message(arbitration_id=motor_id, data=frame,
                                     is_fd=True, is_extended_id=False))
            # 简单节拍：整周期睡一次（500Hz×6 帧发送耗时即为背景噪声，用例 1 记录）
            time.sleep(period_s)
    except KeyboardInterrupt:
        print("\n停止注入")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
