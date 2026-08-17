#!/usr/bin/env python3
"""
双臂关节角度实时监视器
======================
- 左臂: can0, 右臂: can1
- DaMiao 协议: Recv ID = Send ID + 0x10
- 纯读取, 不使能, 不驱动电机
- 关键: CAN 接口 FD 模式, 发送 CAN 2.0 帧 (is_fd=False)
- 自动兼容 MIT 模式: 先 0xCC 广播查询，失败则用 MIT 零力帧直读

用法:
    python dual_arm_angle_monitor.py              # 双臂实时监视 (左FAST, 右SEQ)
    python dual_arm_angle_monitor.py --hz 20      # 20Hz
    python dual_arm_angle_monitor.py --left-only  # 仅左臂
    python dual_arm_angle_monitor.py --right-only # 仅右臂
    python dual_arm_angle_monitor.py --fast       # 双臂强制批量模式
    python dual_arm_angle_monitor.py --sequential # 双臂强制逐帧模式 (最稳定)
    python dual_arm_angle_monitor.py --no-health-check  # 禁用自动恢复

说明:
    - 默认左臂用 FAST (批量), 右臂用 SEQ (逐帧)
    - 右臂因 J1 离线 + J4/6/7 慢响应, 批量模式容易触发 CanOperationError
    - --fast 强制双臂批量 (高风险, 可能丢失右臂信号)
    - CAN 健康检查默认每 2 秒一次, 检测到 BUS-OFF 自动重置接口
    - MIT 兼容: 电机在 MIT 模式时 0xCC 查询可能无响应, 自动回退 MIT 零力帧直读

依赖:
    conda activate ovr && pip install python-can
"""

import argparse
import math
import signal
import subprocess
import sys
import time

try:
    import can
except ImportError:
    print("请安装 python-can: pip install python-can")
    sys.exit(1)

# ═══════════════════════════════════════════════════════════════
#  电机配置
# ═══════════════════════════════════════════════════════════════

# 左臂: 8 关节 (J1-J7 电机 + J8 夹爪), CAN ID 0x01-0x08
LEFT_JOINT_NAMES  = ["J1", "J2", "J3", "J4", "J5", "J6", "J7", "J8"]
LEFT_SEND_IDS     = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08]
LEFT_RECV_IDS     = [0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18]

# 右臂: 8 关节 (J1-J7 电机 + J8 夹爪), CAN ID 0x01-0x08
RIGHT_JOINT_NAMES = ["J1", "J2", "J3", "J4", "J5", "J6", "J7", "J8"]
RIGHT_SEND_IDS    = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08]
RIGHT_RECV_IDS    = [0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18]

# 兼容旧代码的别名
JOINT_NAMES = LEFT_JOINT_NAMES
SEND_IDS = LEFT_SEND_IDS
RECV_IDS = LEFT_RECV_IDS

# 电机 pMax (位置范围 ±12.5 rad)
PMAX = 12.5

# ═══════════════════════════════════════════════════════════════
#  全局状态
# ═══════════════════════════════════════════════════════════════

g_running = True


def signal_handler(sig, frame):
    global g_running
    g_running = False


signal.signal(signal.SIGINT, signal_handler)
signal.signal(signal.SIGTERM, signal_handler)


# ═══════════════════════════════════════════════════════════════
#  工具函数
# ═══════════════════════════════════════════════════════════════

def deg(rad):
    return rad * 180.0 / math.pi


def q_uint_to_rad(raw):
    """16-bit 无符号整数 → 弧度 (范围 ±PMAX)"""
    return (raw / 65535.0) * (2.0 * PMAX) - PMAX


def flush_bus(bus):
    """排空 CAN 接收缓冲"""
    while bus.recv(timeout=0.0) is not None:
        pass


# ═══════════════════════════════════════════════════════════════
#  CAN 通讯 — 高速并行查询 (60Hz 级别)
# ═══════════════════════════════════════════════════════════════

# 预构造所有可能电机的广播查询帧 (ID 0x01-0x08)，覆盖双臂
_PRECOMPUTED_QUERIES = [
    can.Message(
        arbitration_id=0x7FF,
        data=[sid & 0xFF, (sid >> 8) & 0xFF, 0xCC, 0, 0, 0, 0, 0],
        is_extended_id=False,
        is_fd=False,
    )
    for sid in range(1, 9)  # 0x01 ~ 0x08
]

# 预计算 send_id -> msg 映射 (0-indexed: queries[sid-1])
_QUERY_MAP = {sid: _PRECOMPUTED_QUERIES[sid - 1] for sid in range(1, 9)}

# ═══════════════════════════════════════════════════════════════
#  MIT 零力帧 — 用于 MIT 模式下读取位置 (kp=kd=tau=0, 不施加力矩)
# ═══════════════════════════════════════════════════════════════

# 每关节速度/扭矩范围 (与 bridge 一致)
_JOINT_VMAX = [45.0, 45.0, 8.0, 8.0, 30.0, 30.0, 30.0, 30.0]
_JOINT_TMAX = [54.0, 54.0, 28.0, 28.0, 10.0, 10.0, 10.0, 10.0]


def _double_to_uint(x, lo, hi, bits):
    """浮点数 → 无符号整数 (clamp + 线性映射)"""
    x = max(lo, min(x, hi))
    return int((x - lo) / (hi - lo) * ((1 << bits) - 1))


def _pack_mit_zero(joint_idx):
    """打包 MIT 零力帧 (kp=kd=tau=q=dq=0), 用于纯读取"""
    vmax = _JOINT_VMAX[joint_idx]
    tmax = _JOINT_TMAX[joint_idx]
    qu = _double_to_uint(0.0, -PMAX, PMAX, 16)      # = 32767
    du = _double_to_uint(0.0, -vmax, vmax, 12)       # = 2047
    pu = _double_to_uint(0.0, 0, 500, 12)            # = 0
    ku = _double_to_uint(0.0, 0, 5, 12)              # = 0
    tu = _double_to_uint(0.0, -tmax, tmax, 12)       # = 2047
    return [
        (qu >> 8) & 0xFF, qu & 0xFF,                     # position (2B)
        (du >> 4) & 0xFF,                                 # velocity high 8
        ((du & 0xF) << 4) | ((pu >> 8) & 0xF),           # velocity low 4 + KP high 4
        pu & 0xFF,                                        # KP low 8
        (ku >> 4) & 0xFF,                                 # KD high 8
        ((ku & 0xF) << 4) | ((tu >> 8) & 0xF),           # KD low 4 + torque high 4
        tu & 0xFF,                                        # torque low 8
    ]


# 预构造 MIT 零力帧 (关节索引 0-7 对应 J1-J8)
_MIT_ZERO_FRAMES = [
    can.Message(
        arbitration_id=sid,
        data=_pack_mit_zero(i),
        is_extended_id=False,
        is_fd=False,
    )
    for i, sid in enumerate(range(1, 9))
]

# send_id → MIT 零力帧映射
_MIT_ZERO_MAP = {sid: _MIT_ZERO_FRAMES[i] for i, sid in enumerate(range(1, 9))}


def read_arm_positions_mit(bus, send_ids, recv_ids, timeout=0.025):
    """
    MIT 模式直读: 逐电机发送 MIT 零力帧 (kp=kd=tau=0)，读取状态回复。
    零力帧不施加力矩，仅用于触发电机回复当前状态。

    Args:
        bus: CAN 总线对象
        send_ids: Send ID 列表
        recv_ids: 对应 Recv ID 列表
        timeout: 每帧等待超时 (秒)
    """
    positions = {}
    for sid, rid in zip(send_ids, recv_ids):
        try:
            bus.send(_MIT_ZERO_MAP[sid])
        except (can.CanOperationError, OSError):
            positions[sid] = None
            continue

        deadline = time.monotonic() + timeout
        found = False
        while time.monotonic() < deadline and not found:
            reply = bus.recv(timeout=0.003)
            if reply is None:
                continue
            if reply.arbitration_id == rid and len(reply.data) >= 3:
                pos_raw = (reply.data[1] << 8) | reply.data[2]
                positions[sid] = q_uint_to_rad(pos_raw)
                found = True

        if not found:
            positions[sid] = None

    return positions


def read_arm_positions_fast(bus, send_ids, recv_ids):
    """
    高速查询: 一次性发送全部广播查询，然后并行收集所有回复。
    未响应的电机自动用 MIT 零力帧回退查询。

    - 发送阶段: ~0.7ms (7帧 × ~100μs/帧)
    - 收集阶段: ~20ms (固定窗口)
    - MIT 回退: 仅对未响应电机逐帧查询 (~25ms/电机)

    Args:
        bus: CAN 总线对象
        send_ids: 要查询的 Send ID 列表
        recv_ids: 对应的 Recv ID 列表
    """
    # 1. 一次性发送所有广播查询 (0xCC)
    for sid in send_ids:
        try:
            bus.send(_QUERY_MAP[sid])
        except (can.CanOperationError, OSError):
            pass  # TX buffer full, skip gracefully

    # 2. 在固定时间窗口内收集所有回复
    positions = {}
    deadline = time.monotonic() + 0.020

    while time.monotonic() < deadline:
        reply = bus.recv(timeout=0.001)
        if reply is None:
            continue
        rid = reply.arbitration_id
        if rid in recv_ids and len(reply.data) >= 3:
            idx = recv_ids.index(rid)
            sid = send_ids[idx]
            if sid not in positions:
                pos_raw = (reply.data[1] << 8) | reply.data[2]  # uint16 大端序
                positions[sid] = q_uint_to_rad(pos_raw)

    # 3. 未响应的电机用 MIT 零力帧回退
    missing = [sid for sid in send_ids if sid not in positions]
    if missing:
        missing_recv = [send_ids.index(sid) for sid in missing]
        mit_send = [send_ids[i] for i in missing_recv]
        mit_recv = [recv_ids[i] for i in missing_recv]
        mit_positions = read_arm_positions_mit(bus, mit_send, mit_recv)
        positions.update(mit_positions)

    # 4. 仍未响应的标记为 None
    for sid in send_ids:
        if sid not in positions:
            positions[sid] = None

    return positions


def read_arm_positions_sequential(bus, send_ids, recv_ids, inter_frame_gap=0.005):
    """
    逐个查询 + MIT 自动回退: 每帧发送 0xCC 广播 → 等待回复。
    未响应则自动用 MIT 零力帧回退。

    解决右臂批量查询时因 J1 离线/BUS-OFF 导致的 CanOperationError 静默丢失
    所有查询帧的问题。

    Args:
        bus: CAN 总线对象
        send_ids: 要查询的 Send ID 列表
        recv_ids: 对应的 Recv ID 列表
        inter_frame_gap: 帧间间隔 (秒), 默认 5ms
    """
    positions = {}
    for sid, rid in zip(send_ids, recv_ids):
        # 第一步: 发送 0xCC 广播查询
        try:
            bus.send(_QUERY_MAP[sid])
        except (can.CanOperationError, OSError):
            positions[sid] = None
            time.sleep(0.002)
            continue

        # 等待电机回复 (0xCC)
        time.sleep(inter_frame_gap)

        deadline = time.monotonic() + 0.020
        found = False
        while time.monotonic() < deadline and not found:
            reply = bus.recv(timeout=0.002)
            if reply is None:
                continue
            if reply.arbitration_id == rid and len(reply.data) >= 3:
                pos_raw = (reply.data[1] << 8) | reply.data[2]
                positions[sid] = q_uint_to_rad(pos_raw)
                found = True

        # 第二步: 0xCC 无响应 → MIT 零力帧回退
        if not found:
            try:
                bus.send(_MIT_ZERO_MAP[sid])
            except (can.CanOperationError, OSError):
                positions[sid] = None
                continue

            time.sleep(inter_frame_gap)
            deadline2 = time.monotonic() + 0.025
            while time.monotonic() < deadline2 and not found:
                reply = bus.recv(timeout=0.003)
                if reply is None:
                    continue
                if reply.arbitration_id == rid and len(reply.data) >= 3:
                    pos_raw = (reply.data[1] << 8) | reply.data[2]
                    positions[sid] = q_uint_to_rad(pos_raw)
                    found = True

        if not found:
            positions[sid] = None

    return positions


# ═══════════════════════════════════════════════════════════════
#  CAN 健康检查与自动恢复
# ═══════════════════════════════════════════════════════════════

def check_can_health(iface):
    """
    检查 CAN 接口错误状态。
    返回: (healthy: bool, state: str)

    state 可能是: 'ERROR-ACTIVE', 'ERROR-PASSIVE', 'BUS-OFF', 'UNKNOWN'
    """
    try:
        result = subprocess.run(
            ["ip", "-details", "-statistics", "link", "show", iface],
            capture_output=True, text=True, timeout=3
        )
        output = result.stdout

        if "BUS-OFF" in output:
            return False, "BUS-OFF"
        elif "ERROR-PASSIVE" in output:
            return False, "ERROR-PASSIVE"
        elif "ERROR-ACTIVE" in output:
            return True, "ERROR-ACTIVE"
        elif "state UP" in output:
            return True, "UP"
        else:
            return False, "DOWN/UNKNOWN"
    except Exception:
        return False, "UNKNOWN"


def reset_can_interface(iface):
    """
    强制重置 CAN 接口 (down → 重新配置 → up)。
    清除 BUS-OFF/ERROR-PASSIVE 状态。
    """
    print(f"\n[RECOVER] {iface}: 检测到异常，正在强制重置...")
    subprocess.run(
        f"sudo ip link set {iface} down && "
        f"sudo ip link set {iface} type can bitrate 1000000 dbitrate 5000000 fd on && "
        f"sudo ip link set {iface} txqueuelen 1000 up",
        shell=True, capture_output=True
    )
    time.sleep(0.3)

    healthy, state = check_can_health(iface)
    if healthy:
        print(f"[RECOVER] {iface}: 恢复成功 → {state}")
    else:
        print(f"[RECOVER] {iface}: 恢复失败，当前状态 → {state}")
    return healthy


# ═══════════════════════════════════════════════════════════════
#  显示
# ═══════════════════════════════════════════════════════════════

HEADER = (
    f"{'关节':>4s} | {'左臂(°)':>10s} | {'右臂(°)':>10s} "
    f"| {'左臂(rad)':>12s} | {'右臂(rad)':>12s} | {'状态':>8s}"
)
SEP = "──────┼────────────┼────────────┼──────────────┼──────────────┼──────────"
DISPLAY_ROWS = 8  # 显示 8 行 (左臂最多7, 右臂8含夹爪)
LINES_PER_TABLE = DISPLAY_ROWS + 4  # header + sep + 8 rows + sep + status


def format_angle(rad):
    """格式化角度, 无数据时显示 --"""
    if rad is None:
        return ("--", "--")
    return (f"{deg(rad):>+10.2f}", f"{rad:>+12.6f}")


def status_label(ok):
    return "✓" if ok else "--"


def status_note(left_ok, right_ok):
    """生成状态注释"""
    notes = []
    if not left_ok and not right_ok:
        notes.append("离线")
    elif not left_ok:
        notes.append("左离线")
    elif not right_ok:
        notes.append("右离线")
    else:
        notes.append("正常")
    return " ".join(notes)


# ═══════════════════════════════════════════════════════════════
#  主循环
# ═══════════════════════════════════════════════════════════════

def main():
    global g_running

    parser = argparse.ArgumentParser(
        description="双臂关节角度实时监视器 (纯读取, 不驱动电机)"
    )
    parser.add_argument("--hz", type=int, default=10, help="刷新频率 (默认: 10)")
    parser.add_argument("--left-only", action="store_true", help="仅监视左臂")
    parser.add_argument("--right-only", action="store_true", help="仅监视右臂")
    parser.add_argument("--can0", default="can0", help="左臂 CAN 接口 (默认: can0)")
    parser.add_argument("--can1", default="can1", help="右臂 CAN 接口 (默认: can1)")
    parser.add_argument("--sequential", action="store_true",
                        help="双臂都使用逐个查询模式 (更稳定, 默认右臂自动使用)")
    parser.add_argument("--fast", action="store_true",
                        help="双臂强制使用高速批量模式 (可能不稳定)")
    parser.add_argument("--no-health-check", action="store_true",
                        help="禁用 CAN 健康检查与自动恢复")
    args = parser.parse_args()

    # 决定各臂的查询策略
    # 右臂默认 sequential (因为 J1 离线, J4/6/7 慢响应)
    # 左臂默认 fast (6/7 在线稳定)
    if args.fast:
        left_mode = "fast"
        right_mode = "fast"
    elif args.sequential:
        left_mode = "sequential"
        right_mode = "sequential"
    else:
        left_mode = "fast"
        right_mode = "fast"

    period = 1.0 / args.hz

    # ── 打开 CAN 总线（注入底层强制重置与大缓存配置） ─────────────────────
    arms = []
    if not args.right_only:
        arms.append(("左臂", args.can0))
        # 强制冷启动左臂接口
        subprocess.run(f'sudo ip link set {args.can0} down && sudo ip link set {args.can0} type can bitrate 1000000 dbitrate 5000000 fd on && sudo ip link set {args.can0} txqueuelen 1000 up', shell=True)
    if not args.left_only:
        arms.append(("右臂", args.can1))
        # 强制冷启动右臂接口，彻底解决硬件假死与 BUS-OFF
        subprocess.run(f'sudo ip link set {args.can1} down && sudo ip link set {args.can1} type can bitrate 1000000 dbitrate 5000000 fd on && sudo ip link set {args.can1} txqueuelen 1000 up', shell=True)
    time.sleep(0.3)

    buses = {}
    for name, iface in arms:
        try:
            bus = can.interface.Bus(
                channel=iface, interface="socketcan", fd=True  # FD socket
            )
            buses[name] = bus
        except Exception as e:
            print(f"[ERROR] {name} ({iface}) 打开失败: {e}")

    if not buses:
        print("[FATAL] 没有可用的 CAN 接口")
        sys.exit(1)

    # 排空缓冲
    for bus in buses.values():
        flush_bus(bus)

    left_bus = buses.get("左臂")
    right_bus = buses.get("右臂")

    # ── 打印标题 ──────────────────────────────────────────
    left_label = f"{'FAST' if left_mode == 'fast' else 'SEQ'}"
    right_label = f"{'FAST' if right_mode == 'fast' else 'SEQ'}"
    print(f"\n{'═' * 70}")
    print(f"  双臂关节角度实时监视  |  CAN FD + CAN 2.0 帧  |  {args.hz} Hz  |  Ctrl+C 退出")
    print(f"{'═' * 70}")
    print(f"  左臂: {args.can0} [{left_label}]  |  右臂: {args.can1} [{right_label}]  |  DaMiao + MIT 兼容")
    if not args.no_health_check:
        print(f"  CAN 健康检查: 启用 (每 {max(1, args.hz * 2)} 次检查一次)")
    print()

    iteration = 0
    left_online_history = [0] * len(LEFT_JOINT_NAMES)
    right_online_history = [0] * len(RIGHT_JOINT_NAMES)

    while g_running:
        t_start = time.monotonic()
        iteration += 1

        # ── CAN 健康检查 (每 2 秒检查一次) ────────────────
        if not args.no_health_check and iteration % max(1, args.hz * 2) == 0:
            for name, iface in [("左臂", args.can0), ("右臂", args.can1)]:
                bus = buses.get(name)
                if bus is None:
                    continue
                healthy, state = check_can_health(iface)
                if not healthy:
                    print(f"\n[WARN] {name} ({iface}): {state}！正在尝试恢复...")
                    try:
                        bus.shutdown()
                    except Exception:
                        pass
                    if reset_can_interface(iface):
                        try:
                            new_bus = can.interface.Bus(
                                channel=iface, interface="socketcan", fd=True
                            )
                            flush_bus(new_bus)
                            buses[name] = new_bus
                            if name == "左臂":
                                left_bus = new_bus
                            else:
                                right_bus = new_bus
                            print(f"[RECOVER] {name} ({iface}): 总线已重新打开")
                        except Exception as e:
                            print(f"[FATAL] {name} ({iface}): 重新打开失败: {e}")
                            del buses[name]
                            if name == "左臂":
                                left_bus = None
                            else:
                                right_bus = None

        # ── 查询 ──────────────────────────────────────────
        left_pos = {}
        right_pos = {}

        if left_bus:
            if left_mode == "fast":
                left_pos = read_arm_positions_fast(left_bus, LEFT_SEND_IDS, LEFT_RECV_IDS)
            else:
                left_pos = read_arm_positions_sequential(left_bus, LEFT_SEND_IDS, LEFT_RECV_IDS)

        if right_bus:
            if right_mode == "fast":
                right_pos = read_arm_positions_fast(right_bus, RIGHT_SEND_IDS, RIGHT_RECV_IDS)
            else:
                right_pos = read_arm_positions_sequential(right_bus, RIGHT_SEND_IDS, RIGHT_RECV_IDS)

        # ── 统计 ──────────────────────────────────────────
        left_online = 0
        right_online = 0

        # ── 刷新显示 ──────────────────────────────────────
        if iteration > 1:
            # 光标回到表格顶部
            print(f"\033[{LINES_PER_TABLE}A\033[J", end="")

        print(HEADER)
        print(SEP)

        # 逐行显示：双臂各 8 关节 (J1-J7 电机 + J8 夹爪)
        for i in range(DISPLAY_ROWS):
            lname = LEFT_JOINT_NAMES[i]
            lsid = LEFT_SEND_IDS[i]
            lr = left_pos.get(lsid)

            rname = RIGHT_JOINT_NAMES[i]
            rsid = RIGHT_SEND_IDS[i]
            rr = right_pos.get(rsid)

            l_deg, l_rad = format_angle(lr)
            r_deg, r_rad = format_angle(rr)

            l_ok = lr is not None
            r_ok = rr is not None

            if l_ok:
                left_online += 1
                left_online_history[i] = min(left_online_history[i] + 1, 99)
            else:
                left_online_history[i] = max(left_online_history[i] - 1, 0)

            if r_ok:
                right_online += 1
                right_online_history[i] = min(right_online_history[i] + 1, 99)
            else:
                right_online_history[i] = max(right_online_history[i] - 1, 0)

            # 状态指示: 连续在线 >3 次显示 ✓, 否则显示 --
            l_status = "✓" if left_online_history[i] > 3 else "--"
            r_status = "✓" if right_online_history[i] > 3 else "--"
            status = f"{l_status} {r_status}"

            print(
                f"  {lname:>3s} | {l_deg:>10s} | {r_deg:>10s} "
                f"| {l_rad:>12s} | {r_rad:>12s} | {status:>8s}  ({rname})"
            )

        print(SEP)

        timestamp = time.strftime("%H:%M:%S")
        left_total = len(LEFT_JOINT_NAMES) if left_bus else 0
        right_total = len(RIGHT_JOINT_NAMES) if right_bus else 0
        total = left_total + right_total
        online = left_online + right_online
        print(
            f"  刷新 #{iteration:>5d}  |  左:{left_online}/{left_total}  "
            f"右:{right_online}/{right_total}  "
            f"|  响应:{online}/{total}  |  {timestamp}"
        )

        # ── 等待下一周期 ──────────────────────────────────
        elapsed = time.monotonic() - t_start
        if elapsed < period:
            time.sleep(period - elapsed)

    # ── 清理 ──────────────────────────────────────────────
    for bus in buses.values():
        bus.shutdown()
    print("\n[OK] 已退出")


if __name__ == "__main__":
    main()
