#!/usr/bin/env python3
# ============================================================================
# inject_imu.py —— IMU 注入器（超核 HI91 串口协议，写 pty 主端 /tmp/imu_master）
# 《静态联调测试规范》用例 1/2/6/7/8/9 的模拟"IMU"侧
#
# 帧结构（与 AncnW1HipnucImu::TryParseFrame 互为镜像，imu_hipnuc.cpp:209）：
#   5A A5 | len(2B 小端) | CRC(2B 小端) | 数据域(len B)
#   数据域 = HI91 子包 76B（tag 0x91 打头，手册 §3.3.1）：
#     0 tag | 1 pps(2) | 3 temp(1) | 4 pressure(4) | 8 time(4) |
#     12 acc[3](float, G) | 24 gyr[3](float, deg/s) | 36 mag[3](float) |
#     48/52/56 rpy(float) | 60 quat[4](float, WXYZ)
#   CRC16-CCITT：poly 0x1021 无反射初值 0，覆盖帧头 4B + 数据域（跳过中间 CRC 2B）
#
# 用法示例：
#   python3 inject_imu.py --scenario normal
#   python3 inject_imu.py --scenario tilt --pitch 60        # 用例 9（>60° 触发现行代码）
#   python3 inject_imu.py --scenario crc_bad                # 用例 6
#   python3 inject_imu.py --scenario freeze                 # 用例 8（IMU 失联）
# ============================================================================
import argparse, math, struct, sys, time


def crc16_ccitt(data, crc=0):
    """与主控 AncnW1HipnucImu::Crc16 同型：poly 0x1021，无反射，初值 0"""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def rpy_to_quat_wxyz(roll_d, pitch_d, yaw_d):
    """ZYX 欧拉角 → 四元数 WXYZ（与主控安装角补偿同约定）。
    ⚠ 必须用半角（θ/2）：四元数定义 w=cos(θ/2)。2026-12-04 Mock 用例 9 抓出
    原实现误用全角（pitch 70° 被编成 140°），导致倾角保护 |gz|>0.5 永不触发。"""
    r, p, y = map(math.radians, (roll_d, pitch_d, yaw_d))
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (cy * cp * cr + sy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            sy * cp * sr + cy * sp * cr,
            sy * sp * cr - cy * cp * sr)


def build_hi91_frame(roll_d, pitch_d, yaw_d, corrupt_crc=False):
    quat = rpy_to_quat_wxyz(roll_d, pitch_d, yaw_d)
    acc_g = (0.0, 0.0, 1.0)                      # 静止：重力 1G 竖直向下
    gyr_dps = (0.0, 0.0, 0.0)
    hi91 = struct.pack("<B", 0x91)               # tag
    hi91 += struct.pack("<H", 0)                 # pps
    hi91 += struct.pack("<B", 25)                # temp ℃
    hi91 += struct.pack("<I", 1013)              # pressure
    hi91 += struct.pack("<I", int(time.time()))  # time
    hi91 += struct.pack("<3f", *acc_g)           # 12
    hi91 += struct.pack("<3f", *gyr_dps)         # 24
    hi91 += struct.pack("<3f", 0.0, 0.0, 0.0)    # 36 mag
    hi91 += struct.pack("<3f", roll_d, pitch_d, yaw_d)  # 48 rpy
    hi91 += struct.pack("<4f", *quat)            # 60 quat WXYZ
    assert len(hi91) == 76, f"HI91 长度异常: {len(hi91)}"

    header = b"\x5A\xA5" + struct.pack("<H", len(hi91))
    crc = crc16_ccitt(header) ^ 0  # 先算头 4B，再续算数据域（与主控两段式一致）
    crc = crc16_ccitt(hi91, crc)
    if corrupt_crc:
        crc ^= 0xFFFF
    return header + struct.pack("<H", crc) + hi91


def main():
    ap = argparse.ArgumentParser(description="IMU 注入器（HI91 @ pty）")
    ap.add_argument("--port", default="/tmp/imu_master", help="pty 主端（注入端）")
    ap.add_argument("--rate", type=float, default=100.0, help="注入频率 Hz（真机配 500Hz，先 100Hz）")
    ap.add_argument("--scenario", default="normal",
                    choices=["normal", "tilt", "crc_bad", "freeze"])
    ap.add_argument("--roll", type=float, default=0.0, help="tilt 场景横滚角 deg")
    ap.add_argument("--pitch", type=float, default=0.0, help="tilt 场景俯仰角 deg")
    ap.add_argument("--wobble", type=float, default=1.0, help="normal 场景晃动幅度 deg")
    args = ap.parse_args()

    if args.scenario == "freeze":
        print("[imu] freeze 场景：立即退出，模拟 IMU 失联")
        return

    try:
        import serial
    except ImportError:
        sys.exit("需要 pyserial：pip install pyserial")

    ser = serial.Serial(args.port, 460800, timeout=0.1)
    print(f"[imu] {args.port} 场景={args.scenario} @{args.rate}Hz；Ctrl+C 停止")

    period_s = 1.0 / args.rate
    t0 = time.monotonic()
    try:
        while True:
            now = time.monotonic() - t0
            if args.scenario == "normal":
                roll = args.wobble * math.sin(2 * math.pi * now / 8.0)
                pitch = args.wobble * math.sin(2 * math.pi * now / 11.0)
                frame = build_hi91_frame(roll, pitch, 0.0)
            elif args.scenario == "tilt":
                frame = build_hi91_frame(args.roll, args.pitch, 0.0)
            else:  # crc_bad：姿态正常但 CRC 恒坏
                frame = build_hi91_frame(0.0, 0.0, 0.0, corrupt_crc=True)
            ser.write(frame)
            time.sleep(period_s)
    except KeyboardInterrupt:
        print("\n停止注入")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
