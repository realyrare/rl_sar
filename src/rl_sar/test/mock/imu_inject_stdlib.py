#!/usr/bin/env python3
# ============================================================================
# imu_inject_stdlib.py —— IMU 注入器的免 pyserial 版本（HI91 @ pty）
#
# 与 inject_imu.py 的帧构造逻辑完全一致（HI91 82B，CRC16-CCITT），区别仅在
# 串口打开方式：pyserial 缺失时用标准库 os.open 直写 pty 主端即可。
# 2026-12-04 CAN 侧 Mock 执行时创建——执行机上 python-can 装在 conda 环境、
# pyserial 两边都没有，此版本让 IMU 注入零第三方依赖。
#
# 用法：
#   python3 imu_inject_stdlib.py                          # normal @100Hz
#   python3 imu_inject_stdlib.py --pitch 70               # tilt 用例（>60° 触发）
#   python3 imu_inject_stdlib.py --port /tmp/imu_master --rate 100
# ============================================================================
import argparse, math, os, struct, time


def crc16_ccitt(data, crc=0):
    """与主控 AncnW1HipnucImu::Crc16 同型：poly 0x1021，无反射，初值 0"""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def rpy_to_quat_wxyz(roll_d, pitch_d, yaw_d):
    """ZYX 欧拉角 → 四元数 WXYZ。⚠ 必须用半角（θ/2）：
    2026-12-04 Mock 用例曾抓出全角 Bug（pitch 70° 被编成 140°），
    导致倾角保护 |gz|>0.5 永不触发——改场景时务必保持半角。"""
    r, p, y = map(math.radians, (roll_d, pitch_d, yaw_d))
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (cy * cp * cr + sy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            sy * cp * sr + cy * sp * cr,
            sy * sp * cr - cy * cp * sr)


def build_hi91_frame(roll_d=0.0, pitch_d=0.0, yaw_d=0.0):
    quat = rpy_to_quat_wxyz(roll_d, pitch_d, yaw_d)
    hi91 = struct.pack("<B", 0x91)               # tag
    hi91 += struct.pack("<H", 0)                 # pps
    hi91 += struct.pack("<B", 25)                # temp ℃
    hi91 += struct.pack("<I", 1013)              # pressure
    hi91 += struct.pack("<I", int(time.time()))  # time
    hi91 += struct.pack("<3f", 0.0, 0.0, 1.0)    # acc G（静止重力 1G）
    hi91 += struct.pack("<3f", 0.0, 0.0, 0.0)    # gyr deg/s
    hi91 += struct.pack("<3f", 0.0, 0.0, 0.0)    # mag
    hi91 += struct.pack("<3f", roll_d, pitch_d, yaw_d)  # rpy
    hi91 += struct.pack("<4f", *quat)            # quat WXYZ
    assert len(hi91) == 76, f"HI91 长度异常: {len(hi91)}"
    header = b"\x5A\xA5" + struct.pack("<H", len(hi91))
    crc = crc16_ccitt(header)      # 先算头 4B
    crc = crc16_ccitt(hi91, crc)   # 续算数据域（与主控两段式一致）
    return header + struct.pack("<H", crc) + hi91


def main():
    ap = argparse.ArgumentParser(description="IMU 注入器（HI91 @ pty，免 pyserial）")
    ap.add_argument("--port", default="/tmp/imu_master", help="pty 主端（注入端）")
    ap.add_argument("--rate", type=float, default=100.0, help="注入频率 Hz（真机配 500Hz，先 100Hz）")
    ap.add_argument("--roll", type=float, default=0.0, help="横滚角 deg")
    ap.add_argument("--pitch", type=float, default=0.0, help="俯仰角 deg（>60° 触发倾角保护）")
    ap.add_argument("--yaw", type=float, default=0.0, help="偏航角 deg")
    args = ap.parse_args()

    fd = os.open(args.port, os.O_WRONLY)
    frame = build_hi91_frame(args.roll, args.pitch, args.yaw)
    interval = 1.0 / args.rate
    print(f"[imu] {args.port} @{args.rate}Hz rpy=({args.roll},{args.pitch},{args.yaw})° "
          f"帧长 {len(frame)}B，Ctrl+C 停止", flush=True)
    n = 0
    t0 = time.perf_counter()
    try:
        while True:
            os.write(fd, frame)
            n += 1
            deadline = t0 + (n + 1) * interval
            delay = deadline - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
    except KeyboardInterrupt:
        print(f"\n[imu] 共发送 {n} 帧", flush=True)


if __name__ == "__main__":
    main()
