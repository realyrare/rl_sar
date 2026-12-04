#!/bin/bash
# ============================================================================
# 静态联调 Mock 环境搭建（对应《静态联调测试规范》V1.0 表 2）
#   三路虚拟 CAN（vcan0/1/2）+ 一对虚拟串口（替代 RS-485 IMU 链路）
# 用法：sudo bash mock_env_setup.sh          # 搭建
#       sudo bash mock_env_setup.sh clean    # 拆除
# ============================================================================
set -e

if [ "$1" = "clean" ]; then
    for i in 0 1 2; do ip link del vcan$i 2>/dev/null && echo "已删除 vcan$i"; done
    pkill -f "pty,raw,echo=0,link=/tmp/imu_master" 2>/dev/null && echo "已关闭虚拟串口对"
    exit 0
fi

# ---- 三路虚拟 CAN（内核 vcan 支持 CAN-FD 64 字节帧，无需 bitrate）----
modprobe vcan
for i in 0 1 2; do
    ip link show vcan$i >/dev/null 2>&1 || ip link add vcan$i type vcan
    ip link set vcan$i up
    echo "vcan$i 已就绪"
done

# ---- 虚拟串口对：注入器写 /tmp/imu_master，主控程序打开 /tmp/imu_slave ----
# pty 上 termios 波特率设置无实际效果，但主控按 460800 打开不会报错
#
# ⚠ 两个实测踩过的坑（2026-12-04 Mock 执行记录，见执行报告 §5）：
#   ① sudo 运行时 pty 设备归 root，主控/注入器（普通用户）读写会 Permission denied
#      → 创建后必须 chown 给真实用户
#   ② socat 默认在任一端 EOF 时整体退出（注入器 Ctrl+C/退出 → 串口对死透，
#      主控 IMU 永久超时）→ 加 retry 保证断写后自动重开
if ! pgrep -f "link=/tmp/imu_master" >/dev/null; then
    nohup socat -d -d pty,raw,echo=0,link=/tmp/imu_master \
                pty,raw,echo=0,link=/tmp/imu_slave,retry,forever > /tmp/socat_imu.log 2>&1 &
    sleep 0.5
fi
# 修复 pty 归属：sudo 下 socat 建的 pts 归 root，普通用户跑主控/注入器读写不了
if [ -n "$SUDO_USER" ] && [ "$SUDO_USER" != "root" ]; then
    MASTER_PTS=$(readlink -f /tmp/imu_master 2>/dev/null)
    SLAVE_PTS=$(readlink -f /tmp/imu_slave 2>/dev/null)
    [ -n "$MASTER_PTS" ] && chown "$SUDO_USER" "$MASTER_PTS"
    [ -n "$SLAVE_PTS" ] && chown "$SUDO_USER" "$SLAVE_PTS"
fi
echo "虚拟串口对已就绪：注入端 /tmp/imu_master ↔ 主控端 /tmp/imu_slave（已归属 $SUDO_USER）"

echo
echo "依赖自检：candump=$(command -v candump || echo '缺失(can-utils)')  socat=$(command -v socat || echo '缺失')  python-can=$(python3 -c 'import can; print(can.__version__)' 2>/dev/null || echo '缺失(pip install python-can)')"
echo "抓包示例：candump -L vcan0 > can0.log &   （-L 带时间戳，可回放比对）"
