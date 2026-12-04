#!/usr/bin/env python3
# ============================================================================
# inject_wheels.py —— 轮毂反馈注入器（意优协议，vcan2）
# 《静态联调测试规范》用例 1/5/7/8 的模拟"轮毂"侧
#
# 12 字节应答帧布局（与 YiyouWheelDriver::ParseFeedback 互为镜像，
# wheel_driver.cpp:170，协议 §4.1.4 上行）：
#   Byte0-1   位置 16bit（高字节在前：data[0]<<8 | data[1]）
#   Byte2-3   速度 12bit（Byte2 整字节 + Byte3 高 4 位）
#   Byte3低4+Byte4  扭矩 12bit
#   Byte5     MOS 温度（raw = ℃ + 40）
#   Byte6-7   状态字 16bit 小端（data[6]=低字节, data[7]=高字节）
#   Byte8     电压   Byte9 线圈温度（raw = ℃ + 40）  Byte10-11 预留
#   CAN ID = 设备 ID（1~4），CAN-FD 帧
#
# ⚠ 位域宽度与腿协议不同（12/16 混合、位置大端），不得复用 inject_legs 偏移表
#
# 用法示例：
#   python3 inject_wheels.py --interface vcan2 --scenario normal
#   python3 inject_wheels.py --interface vcan2 --scenario freeze   # 用例 8
#   python3 inject_wheels.py --interface vcan2 --scenario over_speed
# ============================================================================
import argparse, math, struct, sys, time

# 打包区间 = 意优 Pn3 出厂值（与 base_mock.yaml wheel_* 一致；上电读回后如有偏差两边同步改）
P_MIN, P_MAX = -10.0, 10.0
V_MIN, V_MAX = -60.0, 60.0
T_MIN, T_MAX = -60.0, 60.0


def to_fixed(x, x_min, x_max, bits):
    """MIT 线性映射：物理量 → bits 位定点（与协议 §4.1.4 / YiyouWheelDriver 同型）"""
    span = (1 << bits) - 1
    if x <= x_min:
        return 0
    if x >= x_max:
        return span
    return round((x - x_min) / (x_max - x_min) * span)


def build_feedback(pos, vel, tor, mos_c, coil_c, status, voltage):
    pos16 = to_fixed(pos, P_MIN, P_MAX, 16)
    vel12 = to_fixed(vel, V_MIN, V_MAX, 12)
    tor12 = to_fixed(tor, T_MIN, T_MAX, 12)
    return bytes([
        (pos16 >> 8) & 0xFF, pos16 & 0xFF,          # Byte0-1 位置 16bit
        (vel12 >> 4) & 0xFF,                        # Byte2    速度高 8 位
        ((vel12 & 0xF) << 4) | ((tor12 >> 8) & 0xF),# Byte3    速度低 4 位 + 扭矩高 4 位
        tor12 & 0xFF,                               # Byte4    扭矩低 8 位
        (int(mos_c) + 40) & 0xFF,                   # Byte5    MOS 温度
        status & 0xFF, (status >> 8) & 0xFF,        # Byte6-7  状态字小端
        voltage & 0xFF,                             # Byte8    电压
        (int(coil_c) + 40) & 0xFF,                  # Byte9    线圈温度
        0, 0,                                       # Byte10-11 预留
    ])


def main():
    ap = argparse.ArgumentParser(description="轮毂反馈注入器（意优协议）")
    ap.add_argument("--interface", default="vcan2")
    ap.add_argument("--rate", type=float, default=500.0)
    ap.add_argument("--scenario", default="normal",
                    choices=["normal", "over_speed", "fault", "freeze"])
    ap.add_argument("--status-word", type=lambda s: int(s, 0), default=0x0000,
                    help="fault 场景状态字（16bit，如 0x0002）")
    args = ap.parse_args()

    if args.scenario == "freeze":
        print(f"[wheels {args.interface}] freeze 场景：立即退出，模拟总线断线")
        return

    try:
        import can
    except ImportError:
        sys.exit("需要 python-can：pip install python-can")

    bus = can.Bus(interface="socketcan", channel=args.interface, fd=True)
    print(f"[wheels {args.interface}] 场景={args.scenario} @{args.rate}Hz，"
          f"4 轮毂 ID=1~4；Ctrl+C 停止")

    period_s = 1.0 / args.rate
    enabled = False   # 模拟轮毂使能状态：随主控广播帧变化，反映到状态字 bit0
    t0 = time.monotonic()
    try:
        while True:
            now = time.monotonic() - t0

            # 监听主控使能/失能广播（协议 §4.1.1：CAN ID 0x00，DLC=8，
            # Byte0=0x01 使能 / 0x00 失能，全轮统一动作）。
            # 状态字 bit0 置 1 表示已使能——意优状态字使能位定义待 Q6-2 上电
            # 实测确认，暂按与腿协议同口径（bit0=使能），确认后两边同步改。
            msg = bus.recv(timeout=0)
            if msg is not None and msg.arbitration_id == 0 and len(msg.data) >= 1:
                if msg.data[0] == 0x01 and not enabled:
                    enabled = True
                    print(f"[wheels {args.interface}] 收到使能广播 → 状态字 bit0=1", flush=True)
                elif msg.data[0] == 0x00 and enabled:
                    enabled = False
                    print(f"[wheels {args.interface}] 收到失能广播 → 状态字 bit0=0", flush=True)

            for dev_id in range(1, 5):
                if args.scenario == "normal":
                    pos = 0.0
                    vel = 2.0 * math.sin(2 * math.pi * now / 4.0)  # 慢速正反滚
                    tor, status = 1.0, 0x0000
                elif args.scenario == "over_speed":
                    pos = 0.0
                    vel = 60.0  # 映射上限 → 编码满值 0xFFF
                    tor, status = 0.0, 0x0000
                else:  # fault
                    pos, vel, tor, status = 0.0, 0.0, 0.0, args.status_word
                if enabled:
                    status |= 0x0001  # bit0=已使能（定义待 Q6-2 确认，暂与腿协议同口径）
                frame = build_feedback(pos, vel, tor, 35, 40, status, 48)
                bus.send(can.Message(arbitration_id=dev_id, data=frame,
                                     is_fd=True, is_extended_id=False))
            time.sleep(period_s)
    except KeyboardInterrupt:
        print("\n停止注入")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
