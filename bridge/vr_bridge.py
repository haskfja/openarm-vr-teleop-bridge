#!/usr/bin/env python3
"""
vr_to_new_openarm_bridge_ros2pd.py — VR 遥操作直驱新 OpenArm (ROS2 标准 PD 版)
================================================================================
从 teleop_xr IK JSON 读取 VR 关节目标，通过 python-can 直接发送
DaMiao MIT 控制帧到双臂电机。

与 highKP 版的区别:
  - 采用与 ROS2 openarmx_teleop_vr 完全一致的 PD 参数 (control_gains.yaml)
  - KP 对标 ROS2 标准路径: J1-J3=70, J4=60, J5-J7=10
  - KD 对标 ROS2 标准路径: 大幅度提高阻尼 (2.0-2.75 vs highKP 的 1.0)
  - 预期: 超调/震荡风险显著降低，跟踪精度略低于 highKP 版但安全性更高
  - 优势: 与 ROS2 控制器行为一致，方便仿真-真机对比

- 左臂: can0，右臂: can1
- DaMiao 协议: MIT 控制帧直接发到电机 Send ID
- PT2 二阶滤波 + Rate Limiter 平滑跟踪
- 无需 openarm_can SDK，纯 python-can

用法:
  sudo python vr_to_new_openarm_bridge_ros2pd.py --yes

依赖:
  conda activate Jazzy && pip install python-can numpy
"""

import argparse
import atexit
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np

try:
    import can
except ImportError:
    print("请安装 python-can: pip install python-can")
    sys.exit(1)

# ═══════════════════════════════════════════════════════════════
#  全局配置
# ═══════════════════════════════════════════════════════════════

STATE_FILE = "/tmp/teleop_xr_joints.json"
CONTROL_HZ = 100

# MIT 控制参数 (双臂共用) — ROS2 标准 PD 版
# 参数来源: openarm_description/assets/robot/openarm_v2.0/config/arm/control/control_gains.yaml
# J1,J2=DM8009(大电机), J3,J4=DM4340(中电机), J5-J7=DM4310(小电机)
BRIDGE_KPS = [70.0, 70.0, 70.0, 70.0, 10.0, 10.0, 10.0]
BRIDGE_KDS = [2.75, 2.5, 2.0, 2.0, 0.7, 0.6, 0.5]

# 对齐阶段参数 — 比运行 KP 略高, 确保对齐快速到位
ALIGN_KPS = [80.0, 80.0, 80.0, 70.0, 10.0, 10.0, 10.0]
ALIGN_KDS = [2.75, 2.5, 2.0, 2.0, 0.7, 0.6, 0.5]
ALIGN_DURATION = 3.0
ALIGN_THRESHOLD = math.radians(5)

# 安全监控
MAX_TRACKING_ERROR = math.radians(300)
MAX_CONSECUTIVE_ERRORS = 3
CHECK_INTERVAL = 2.0

# PT2 滤波器参数
MAX_SPEED_DEG = np.array([180.0, 180.0, 180.0, 180.0, 180.0, 180.0, 180.0])
FILTER_KPS = np.array([200.0, 180.0, 160.0, 220.0, 200.0, 200.0, 200.0])
FILTER_KDS = np.array([25.0, 20.0, 25.0, 25.0, 28.0, 28.0, 28.0])

# IK 跳变丢弃阈值
MAX_JUMP_RAD = math.radians(300.0)

# ── CAN 电机配置 ────────────────────────────────────────────────
# 双臂 CAN ID 完全一致，走独立总线 (can0 / can1)
SEND_IDS = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08]
RECV_IDS = [0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18]

# DaMiao 协议常量
PMAX = 12.5   # 位置范围 ±12.5 rad

# 每关节速度/扭矩编码范围 (按电机硬件参数设置，最大化编码精度)
# J1,J2=DM8009, J3,J4=DM4340, J5,J6,J7=DM4310, J8(夹爪)=DM4310
JOINT_VMAX = [45.0, 45.0, 8.0, 8.0, 30.0, 30.0, 30.0, 30.0]   # rad/s
JOINT_TMAX = [54.0, 54.0, 28.0, 28.0, 10.0, 10.0, 10.0, 10.0]   # Nm

# ── 夹爪配置 ────────────────────────────────────────────────────
# VR trigger 按下 → 闭合(-10°), 松开 → 张开(-60°)
GRIPPER_OPEN_DEG = -60.0
GRIPPER_CLOSE_DEG = -10.0
GRIPPER_OPEN_RAD = math.radians(GRIPPER_OPEN_DEG)
GRIPPER_CLOSE_RAD = math.radians(GRIPPER_CLOSE_DEG)
TRIGGER_THRESHOLD = 0.5      # trigger > 0.5 视为按下

# ── 关节名映射 ──────────────────────────────────────────────────
LEFT_JOINT_NAMES = [
    "openarm_left_joint1", "openarm_left_joint2", "openarm_left_joint3",
    "openarm_left_joint4", "openarm_left_joint5", "openarm_left_joint6",
    "openarm_left_joint7",
]
LEFT_FINGER_NAME = "openarm_left_finger_joint1"

RIGHT_JOINT_NAMES = [
    "openarm_right_joint1", "openarm_right_joint2", "openarm_right_joint3",
    "openarm_right_joint4", "openarm_right_joint5", "openarm_right_joint6",
    "openarm_right_joint7",
]
RIGHT_FINGER_NAME = "openarm_right_finger_joint1"


# ═══════════════════════════════════════════════════════════════
#  全局状态
# ═══════════════════════════════════════════════════════════════

_g_running = True


def signal_handler(sig, frame):
    global _g_running
    _g_running = False
    print("\n\n[EMERGENCY] 双臂紧急停止!")


signal.signal(signal.SIGINT, signal_handler)
signal.signal(signal.SIGTERM, signal_handler)


# ═══════════════════════════════════════════════════════════════
#  DaMiao MIT CAN 帧协议函数
# ═══════════════════════════════════════════════════════════════

def double_to_uint(x, lo, hi, bits):
    """浮点数 → 无符号整数 (clamp + 线性映射)"""
    x = max(lo, min(x, hi))
    return int((x - lo) / (hi - lo) * ((1 << bits) - 1))


def pack_mit(q, dq, kp, kd, tau, joint_idx=0):
    """
    打包 MIT 控制帧 (8 字节 DaMiao 协议)

    Data Layout:
      byte0-1: 位置 uint16, range ±12.5 rad
      byte2 + byte3[3:0]: 速度 uint12, range 按关节 (J1,J2=±45, J3,J4=±8, J5~J8=±30 rad/s)
      byte3[7:4] + byte4: KP uint12, range 0-500
      byte5 + byte6[3:0]: KD uint12, range 0-5
      byte6[7:4] + byte7: 扭矩 uint12, range 按关节 (J1,J2=±54, J3,J4=±28, J5~J8=±10 Nm)
    """
    vmax = JOINT_VMAX[joint_idx]
    tmax = JOINT_TMAX[joint_idx]
    qu = double_to_uint(q, -PMAX, PMAX, 16)
    du = double_to_uint(dq, -vmax, vmax, 12)
    pu = double_to_uint(kp, 0, 500, 12)
    ku = double_to_uint(kd, 0, 5, 12)
    tu = double_to_uint(tau, -tmax, tmax, 12)
    return [
        (qu >> 8) & 0xFF, qu & 0xFF,                     # position
        (du >> 4) & 0xFF,                                 # velocity high 8
        ((du & 0xF) << 4) | ((pu >> 8) & 0xF),           # velocity low 4 + KP high 4
        pu & 0xFF,                                        # KP low 8
        (ku >> 4) & 0xFF,                                 # KD high 8
        ((ku & 0xF) << 4) | ((tu >> 8) & 0xF),           # KD low 4 + torque high 4
        tu & 0xFF,                                        # torque low 8
    ]


def send_mit_frame(bus, send_id, q, dq, kp, kd, tau=0.0, joint_idx=0):
    """
    发送单帧 MIT 控制命令到指定电机。
    返回 True=成功, False=TX缓冲满
    """
    try:
        bus.send(can.Message(
            arbitration_id=send_id,
            data=pack_mit(q, dq, kp, kd, tau, joint_idx),
            is_extended_id=False, is_fd=False,
        ))
        return True
    except (can.CanOperationError, OSError):
        return False


def set_mit_mode(bus, send_id):
    """通过广播帧设置电机为 MIT 控制模式"""
    bus.send(can.Message(
        arbitration_id=0x7FF,
        data=[send_id & 0xFF, (send_id >> 8) & 0xFF, 0x55, 0x0A, 0x01, 0, 0, 0],
        is_extended_id=False, is_fd=False,
    ))


def enable_motor(bus, send_id):
    """使能电机"""
    bus.send(can.Message(
        arbitration_id=send_id,
        data=[0xFF] * 7 + [0xFC],
        is_extended_id=False, is_fd=False,
    ))


def disable_motor(bus, send_id):
    """失能电机"""
    bus.send(can.Message(
        arbitration_id=send_id,
        data=[0xFF] * 7 + [0xFD],
        is_extended_id=False, is_fd=False,
    ))


def read_position_brd(bus, send_id, recv_id, timeout=0.05):
    """广播查询读取单个电机位置"""
    # 排空缓冲
    while bus.recv(timeout=0.0) is not None:
        pass
    try:
        bus.send(can.Message(
            arbitration_id=0x7FF,
            data=[send_id & 0xFF, (send_id >> 8) & 0xFF, 0xCC, 0, 0, 0, 0, 0],
            is_extended_id=False, is_fd=False,
        ))
    except Exception:
        return None
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        reply = bus.recv(timeout=0.005)
        if reply and reply.arbitration_id == recv_id and len(reply.data) >= 3:
            raw = (reply.data[1] << 8) | reply.data[2]
            return (raw / 65535.0) * (2.0 * PMAX) - PMAX
    return None


def read_all_positions(bus, send_ids, recv_ids):
    """读取所有电机位置 (返回 list, None=无响应)"""
    positions = []
    for sid, rid in zip(send_ids, recv_ids):
        pos = None
        for _ in range(3):
            pos = read_position_brd(bus, sid, rid)
            if pos is not None:
                break
            time.sleep(0.05)
        positions.append(pos)
    return positions


def flush_bus(bus):
    """排空 CAN 接收缓冲"""
    while bus.recv(timeout=0.0) is not None:
        pass


# ═══════════════════════════════════════════════════════════════
#  CAN 接口管理
# ═══════════════════════════════════════════════════════════════

def reset_can_interface(iface):
    """重置 CAN 接口 (FD 模式, 1M/5M)"""
    subprocess.run(
        f"sudo ip link set {iface} down && "
        f"sudo ip link set {iface} type can bitrate 1000000 dbitrate 5000000 fd on && "
        f"sudo ip link set {iface} txqueuelen 1000 up",
        shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    time.sleep(0.3)


def open_can_bus(iface):
    """打开 CAN 总线 (FD socket)"""
    bus = can.interface.Bus(channel=iface, interface="socketcan", fd=True)
    flush_bus(bus)
    return bus


# ═══════════════════════════════════════════════════════════════
#  VR IK 数据读取
# ═══════════════════════════════════════════════════════════════

def read_ik_state() -> dict | None:
    """读取 IK 输出的 JSON 状态文件"""
    if not os.path.exists(STATE_FILE):
        return None
    try:
        with open(STATE_FILE) as f:
            return json.load(f)
    except (json.JSONDecodeError, IOError):
        return None


def wait_for_ik_target(timeout: float = 10.0) -> dict | None:
    """等待 teleop_xr 输出第一帧 IK 数据"""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        data = read_ik_state()
        if data is not None:
            return data
        time.sleep(0.1)
    return None


def extract_ik_targets(ik_data: dict, joint_names: list, label: str) -> np.ndarray | None:
    """从 IK JSON 提取指定臂的关节目标，返回 rad numpy array 或 None"""
    try:
        return np.array([ik_data[name] for name in joint_names])
    except KeyError as e:
        print(f"[{label}] ❌ IK 数据缺少关节: {e}")
        return None


# ═══════════════════════════════════════════════════════════════
#  PT2 滤波状态
# ═══════════════════════════════════════════════════════════════

class ArmFilterState:
    """单个臂的 PT2 滤波器状态"""
    def __init__(self, q_init: np.ndarray):
        self.q_planned = q_init.copy()       # 平滑轨迹位置 (rad)
        self.dq_planned = np.zeros(7)         # 平滑轨迹速度 (rad/s)
        self.raw_ik_target = q_init.copy()    # 最新原始 IK 目标
        self.clamped_target = q_init.copy()   # 经 Rate Limiter 限制后的目标


def update_arm_filter(state: ArmFilterState, raw_target: np.ndarray,
                      max_step: np.ndarray, filter_kps: np.ndarray,
                      filter_kds: np.ndarray, dt_val: float):
    """PT2 滤波更新单臂状态 (原地修改 state)"""
    # Rate Limiter
    delta_target = raw_target - state.clamped_target
    clamped_delta = np.clip(delta_target, -max_step, max_step)
    state.clamped_target += clamped_delta

    # PT2 二阶滤波
    error = state.clamped_target - state.q_planned
    ddq = filter_kps * error - filter_kds * state.dq_planned
    state.dq_planned += ddq * dt_val
    state.q_planned += state.dq_planned * dt_val


# ═══════════════════════════════════════════════════════════════
#  对齐轨迹生成
# ═══════════════════════════════════════════════════════════════

def gen_minjerk_7d(start: list, end: list, duration: float, steps: int):
    """7 维最小加加速度轨迹"""
    n_joints = len(start)
    q_wp = [[] for _ in range(steps)]
    dq_wp = [[] for _ in range(steps)]
    for j in range(n_joints):
        q0, qf = start[j], end[j]
        D = qf - q0
        if abs(D) < 1e-6:
            for i in range(steps):
                q_wp[i].append(q0)
                dq_wp[i].append(0.0)
            continue
        T = duration
        for i in range(steps):
            t = (i + 1) * T / steps
            s = t / T
            s2, s3, s4, s5 = s * s, s * s * s, s * s * s * s, s * s * s * s * s
            q = q0 + D * (10 * s3 - 15 * s4 + 6 * s5)
            dq = D * (30 * s2 / T - 60 * s3 / T + 30 * s4 / T)
            q_wp[i].append(q)
            dq_wp[i].append(dq)
    return q_wp, dq_wp


def do_alignment(bus, ik_target_rad: np.ndarray, real_start_rad: list,
                 kps: list, kds: list, duration: float, label: str):
    """单臂对齐：用 Minjerk 安全过渡到 IK 目标"""
    steps = int(duration * CONTROL_HZ)
    start_rad = list(real_start_rad[:7])
    end_rad = list(ik_target_rad[:7])
    max_diff = max(abs(math.degrees(end_rad[i]) - math.degrees(start_rad[i])) for i in range(7))

    kp_str = " ".join(f"J{i+1}={kps[i]}" for i in range(7))
    print(f"\n{'=' * 55}")
    print(f"  [{label}] 🔧 对齐: 差异 {max_diff:.1f}° (> {math.degrees(ALIGN_THRESHOLD):.1f}°)")
    print(f"    时长: {duration}s  KP: {kp_str}")
    print(f"{'=' * 55}")

    q_wp, dq_wp = gen_minjerk_7d(start_rad, end_rad, duration, steps)
    period = 1.0 / CONTROL_HZ

    print(f"  [{label}] 对齐中... (共 {steps} 步)")
    for i in range(steps):
        if not _g_running:
            return False
        loop_start = time.monotonic()

        # 发送 7 关节 MIT 帧
        for j in range(7):
            send_mit_frame(bus, SEND_IDS[j], q_wp[i][j], dq_wp[i][j], kps[j], kds[j], joint_idx=j)
        # 夹爪保持张开 (-60°)
        send_mit_frame(bus, 0x08, GRIPPER_OPEN_RAD, 0.0, 5.0, 0.5, joint_idx=7)

        elapsed = time.monotonic() - loop_start
        if elapsed < period:
            time.sleep(period - elapsed)

    # 读取对齐后位置
    real_end = read_all_positions(bus, SEND_IDS[:7], RECV_IDS[:7])
    end_str = " ".join(
        f"{math.degrees(real_end[i]):+.1f}°" if real_end[i] is not None else "--"
        for i in range(7)
    )
    print(f"  [{label}] ✅ 对齐完成! 最终: {end_str}")
    print()
    return True


# ═══════════════════════════════════════════════════════════════
#  主流程
# ═══════════════════════════════════════════════════════════════

def main():
    global _g_running
    global STATE_FILE

    parser = argparse.ArgumentParser(
        description="VR 遥操作直驱新 OpenArm (DaMiao MIT CAN 帧)"
    )
    parser.add_argument("--left-can", default="can0", help="左臂 CAN 接口 (默认: can0)")
    parser.add_argument("--right-can", default="can1", help="右臂 CAN 接口 (默认: can1)")
    parser.add_argument("--hz", type=int, default=CONTROL_HZ, help=f"控制频率 (默认: {CONTROL_HZ})")
    parser.add_argument("--yes", action="store_true", help="跳过确认提示")
    parser.add_argument("--state-file", default=STATE_FILE,
                        help="teleop_xr state JSON path")
    parser.add_argument("--enable", action="store_true",
                        help="explicitly allow motor commands")
    parser.add_argument("--no-align", action="store_true", help="跳过对齐阶段")
    parser.add_argument("--left-only", action="store_true", help="仅控制左臂")
    parser.add_argument("--right-only", action="store_true", help="仅控制右臂")
    parser.add_argument("--dry-run", action="store_true", help="仅打印，不发送 CAN")
    args = parser.parse_args()

    STATE_FILE = args.state_file
    if not args.dry_run and not args.enable:
        print("Refusing to drive motors: pass --enable explicitly, or use --dry-run.")
        return 2

    use_left = not args.right_only
    use_right = not args.left_only

    # ── 确认 ──────────────────────────────────────────────────
    if not args.yes:
        print("=" * 60)
        print("  🎯 VR → 新OpenArm 直驱桥接 (ROS2 标准 PD 版)")
        print("=" * 60)
        if use_left:
            print(f"  左臂 CAN:     {args.left_can}")
        if use_right:
            print(f"  右臂 CAN:     {args.right_can}")
        print(f"  控制频率:     {args.hz} Hz")
        print(f"  协议:         DaMiao MIT CAN 2.0 帧")
        print(f"  PD 参数来源:  control_gains.yaml (ROS2 标准)")
        for i in range(7):
            print(f"  桥接 J{i+1}: KP={BRIDGE_KPS[i]}, KD={BRIDGE_KDS[i]}")
        if args.dry_run:
            print("  模式:         DRY RUN (不发送 CAN)")
        if args.left_only:
            print("  模式:         仅左臂")
        if args.right_only:
            print("  模式:         仅右臂")
        print()
        ans = input("  确认启动? [y/N]: ").strip().lower()
        if ans != 'y':
            return

    # ── Phase 0: 初始化 CAN 接口 ──────────────────────────────
    print("\n[INIT] 重置 CAN 接口...")
    if use_left and not args.dry_run:
        reset_can_interface(args.left_can)
    if use_right and not args.dry_run:
        reset_can_interface(args.right_can)

    print("[INIT] 打开 CAN 总线...")
    left_bus = None
    right_bus = None
    if use_left and not args.dry_run:
        left_bus = open_can_bus(args.left_can)
        print(f"  [左臂] {args.left_can} 已打开")
    if use_right and not args.dry_run:
        right_bus = open_can_bus(args.right_can)
        print(f"  [右臂] {args.right_can} 已打开")

    # ── Phase 1: 等待 IK 数据 ─────────────────────────────────
    print(f"\n[Dual] 等待 teleop_xr IK 数据...")
    ik_data = wait_for_ik_target()
    if ik_data is None:
        print("[Dual] ❌ 超时: 未收到 teleop_xr 数据")
        return

    # ── 提取双臂 IK 目标 ──────────────────────────────────────
    left_ik_target = None
    right_ik_target = None
    if use_left:
        left_ik_target = extract_ik_targets(ik_data, LEFT_JOINT_NAMES, "左臂")
        if left_ik_target is None:
            return
    if use_right:
        right_ik_target = extract_ik_targets(ik_data, RIGHT_JOINT_NAMES, "右臂")
        if right_ik_target is None:
            return

    # ── Phase 2: 设 MIT 模式 + 使能 ───────────────────────────
    def init_arm_motors(bus, label):
        """初始化单臂所有电机: 设 MIT 模式 → 使能"""
        if bus is None:
            return
        print(f"\n  [{label}] 设置 MIT 模式 (8 电机)...")
        for sid in SEND_IDS:
            set_mit_mode(bus, sid)
            time.sleep(0.01)
        time.sleep(0.2)

        print(f"  [{label}] 使能电机...")
        for sid in SEND_IDS:
            enable_motor(bus, sid)
            time.sleep(0.01)
        time.sleep(0.3)

        # 读初始位置
        positions = read_all_positions(bus, SEND_IDS, RECV_IDS)
        online_count = sum(1 for p in positions if p is not None)
        print(f"  [{label}] 使能完成: {online_count}/8 在线")
        for i, (name, pos) in enumerate(zip(
            ["J1", "J2", "J3", "J4", "J5", "J6", "J7", "J8"], positions
        )):
            if pos is not None:
                print(f"    {name}: {math.degrees(pos):+.2f}°")
            else:
                print(f"    {name}: ⚠ 无响应!")
        return positions

    left_real = None
    right_real = None
    if use_left:
        left_real = init_arm_motors(left_bus, "左臂")
    if use_right:
        right_real = init_arm_motors(right_bus, "右臂")

    # ── Phase 3: 开机对齐 ─────────────────────────────────────
    for arm_bus, ik_target, real_pos, label in [
        (left_bus, left_ik_target, left_real, "左臂"),
        (right_bus, right_ik_target, right_real, "右臂"),
    ]:
        if arm_bus is None or ik_target is None or real_pos is None:
            continue

        ik_target_deg = [math.degrees(r) for r in ik_target]
        real_deg = [math.degrees(p) if p is not None else 0.0 for p in real_pos[:7]]
        valid_real = [p for p in real_pos[:7] if p is not None]
        if len(valid_real) < 4:
            print(f"[{label}] ⚠ 在线电机不足 ({len(valid_real)}/7), 跳过对齐")
            continue

        diffs = [abs(ik_target_deg[i] - real_deg[i]) for i in range(7)]
        max_diff = max(diffs)

        if max_diff > math.degrees(ALIGN_THRESHOLD) and not args.no_align:
            ok = do_alignment(arm_bus, ik_target, valid_real if len(valid_real) == 7
                              else [real_pos[i] if real_pos[i] is not None else ik_target[i]
                                    for i in range(7)],
                              ALIGN_KPS, ALIGN_KDS, ALIGN_DURATION, label)
            if not ok:
                return
        elif max_diff > math.degrees(ALIGN_THRESHOLD) and args.no_align:
            print(f"[{label}] ⚠ 关节差异 {max_diff:.1f}° > "
                  f"{math.degrees(ALIGN_THRESHOLD):.1f}°, 但 --no-align 跳过")
        else:
            print(f"[{label}] ✅ 关节差异 {max_diff:.1f}° ≤ "
                  f"{math.degrees(ALIGN_THRESHOLD):.1f}°, 无需对齐")

    # ── 初始化 PT2 滤波状态 ──────────────────────────────────
    left_state = None
    right_state = None
    if use_left:
        if left_real is not None:
            q_init = np.array([float(r) if r is not None else float(left_ik_target[i])
                               for i, r in enumerate(left_real[:7])])
        else:
            q_init = left_ik_target.copy()
        left_state = ArmFilterState(q_init)
        left_state.raw_ik_target = left_ik_target.copy()
        left_state.clamped_target = left_ik_target.copy()

    if use_right:
        if right_real is not None:
            q_init = np.array([float(r) if r is not None else float(right_ik_target[i])
                               for i, r in enumerate(right_real[:7])])
        else:
            q_init = right_ik_target.copy()
        right_state = ArmFilterState(q_init)
        right_state.raw_ik_target = right_ik_target.copy()
        right_state.clamped_target = right_ik_target.copy()

    # ── Phase 4: 双臂 PT2 主循环 ──────────────────────────────
    print(f"\n{'=' * 55}")
    arms_str = ""
    if use_left:
        arms_str += f"左臂({args.left_can}) "
    if use_right:
        arms_str += f"右臂({args.right_can}) "
    print(f"  🎯 VR → 新OpenArm 桥接 (ROS2 标准 PD): {arms_str.strip()}")
    print(f"    控制频率: {args.hz}Hz | 滤波: PT2 + Rate Limiter")
    print(f"    协议: DaMiao MIT CAN 2.0 帧")
    print(f"    Ctrl+C 退出 (同时急停双臂)")
    print(f"{'=' * 55}\n")

    dt = 1.0 / args.hz
    frame_count = 0
    last_check_time = time.monotonic()
    consecutive_errors = 0
    no_data_count = 0

    max_step_rad = np.radians(MAX_SPEED_DEG) * dt
    left_finger_val = GRIPPER_OPEN_RAD    # 默认张开 (-60°)
    right_finger_val = GRIPPER_OPEN_RAD

    def send_all_mit_frames(bus, state: ArmFilterState, finger: float):
        """发送单臂全部 8 电机 MIT 帧"""
        if bus is None:
            return
        # 关节 1-7
        for i in range(7):
            send_mit_frame(bus, SEND_IDS[i],
                           float(state.q_planned[i]),
                           float(state.dq_planned[i]),
                           BRIDGE_KPS[i], BRIDGE_KDS[i],
                           joint_idx=i)
        # 夹爪 (J8, idx=7)
        send_mit_frame(bus, 0x08, finger, 0.0, 50.0, 1.0, joint_idx=7)

    # ── atexit 安全清理 ──────────────────────────────────────
    def emergency_disable_all():
        """atexit: 失能所有电机"""
        for bus, label in [(left_bus, "左臂"), (right_bus, "右臂")]:
            if bus is None:
                continue
            print(f"\n[ATEXIT] {label} 紧急失能...", end=" ", flush=True)
            for sid in SEND_IDS:
                for _ in range(3):
                    try:
                        disable_motor(bus, sid)
                    except Exception:
                        pass
                    time.sleep(0.002)
            try:
                bus.shutdown()
            except Exception:
                pass
            print("OK")

    atexit.register(emergency_disable_all)

    # ── 主循环 ────────────────────────────────────────────────
    while _g_running:
        loop_start = time.monotonic()

        # ── 1. 读取 IK 数据 & 异常过滤 ─────────────────────────
        ik_data = read_ik_state()
        if ik_data is not None:
            no_data_count = 0

            if use_left:
                try:
                    q_new_left = np.array([ik_data[name] for name in LEFT_JOINT_NAMES])
                    deltas = np.abs(q_new_left - left_state.raw_ik_target)
                    if np.any(deltas > MAX_JUMP_RAD):
                        print(f"[左臂] ⚠ IK 跳变 >{math.degrees(MAX_JUMP_RAD):.0f}°，过滤!")
                    elif np.max(deltas) > 1e-6:
                        left_state.raw_ik_target = q_new_left
                except KeyError:
                    pass

            if use_right:
                try:
                    q_new_right = np.array([ik_data[name] for name in RIGHT_JOINT_NAMES])
                    deltas = np.abs(q_new_right - right_state.raw_ik_target)
                    if np.any(deltas > MAX_JUMP_RAD):
                        print(f"[右臂] ⚠ IK 跳变 >{math.degrees(MAX_JUMP_RAD):.0f}°，过滤!")
                    elif np.max(deltas) > 1e-6:
                        right_state.raw_ik_target = q_new_right
                except KeyError:
                    pass
        else:
            no_data_count += 1
            if no_data_count % (args.hz * 2) == 0:
                print(f"[Dual] ⏸ IK 断流, 双臂平稳保持中... ({no_data_count})")

        # ── 1.5 夹爪控制 (trigger 驱动) ────────────────────────
        # 左/右 trigger 值 > TRIGGER_THRESHOLD → 闭合(-10°), 否则 → 张开(-60°)
        if ik_data is not None:
            if use_left:
                left_trigger = ik_data.get("left_trigger", 0.0)
                left_finger_val = (GRIPPER_CLOSE_RAD if left_trigger > TRIGGER_THRESHOLD
                                   else GRIPPER_OPEN_RAD)

            if use_right:
                right_trigger = ik_data.get("right_trigger", 0.0)
                right_finger_val = (GRIPPER_CLOSE_RAD if right_trigger > TRIGGER_THRESHOLD
                                    else GRIPPER_OPEN_RAD)

            if frame_count % args.hz == 0:
                parts = []
                if use_left:
                    deg_label = f"{GRIPPER_CLOSE_DEG:.0f}°(合)" if left_finger_val == GRIPPER_CLOSE_RAD else f"{GRIPPER_OPEN_DEG:.0f}°(张)"
                    parts.append(f"左夹爪={deg_label}")
                if use_right:
                    deg_label = f"{GRIPPER_CLOSE_DEG:.0f}°(合)" if right_finger_val == GRIPPER_CLOSE_RAD else f"{GRIPPER_OPEN_DEG:.0f}°(张)"
                    parts.append(f"右夹爪={deg_label}")
                print(f"[夹爪] {', '.join(parts)}")

        # ── 2. PT2 滤波更新双臂 ────────────────────────────────
        if use_left:
            update_arm_filter(left_state, left_state.raw_ik_target,
                              max_step_rad, FILTER_KPS, FILTER_KDS, dt)
        if use_right:
            update_arm_filter(right_state, right_state.raw_ik_target,
                              max_step_rad, FILTER_KPS, FILTER_KDS, dt)

        # ── 3. 发送 MIT 命令 ──────────────────────────────────
        if not args.dry_run:
            if use_left:
                send_all_mit_frames(left_bus, left_state, left_finger_val)
            if use_right:
                send_all_mit_frames(right_bus, right_state, right_finger_val)

        frame_count += 1

        # ── 4. 偏差监控 (双臂分别检查) ───────────────────────
        now = time.monotonic()
        if now - last_check_time >= CHECK_INTERVAL:
            last_check_time = now
            any_exceeded = False

            for arm_bus, state, label in [
                (left_bus, left_state, "左臂"),
                (right_bus, right_state, "右臂"),
            ]:
                if arm_bus is None or state is None:
                    continue
                real = read_all_positions(arm_bus, SEND_IDS[:7], RECV_IDS[:7])
                tracking_errs = [
                    abs(math.degrees(state.q_planned[i]) - math.degrees(real[i]))
                    if real[i] is not None else 0.0
                    for i in range(7)
                ]
                max_err = max(tracking_errs) if tracking_errs else 0

                if max_err > math.degrees(MAX_TRACKING_ERROR):
                    any_exceeded = True
                    exceeded_joints = [i for i, err in enumerate(tracking_errs)
                                       if err > math.degrees(MAX_TRACKING_ERROR)]
                    exceeded_str = ", ".join([f"J{i+1}({tracking_errs[i]:.1f}°)"
                                              for i in exceeded_joints])
                    print(f"[{label}] ⚠ 偏差 {max_err:.1f}° > "
                          f"{math.degrees(MAX_TRACKING_ERROR):.0f}°  "
                          f"来源: [{exceeded_str}]")

            if any_exceeded:
                consecutive_errors += 1
                print(f"[监控] 超限计数: {consecutive_errors}/{MAX_CONSECUTIVE_ERRORS}")
                if consecutive_errors >= MAX_CONSECUTIVE_ERRORS:
                    print(f"\n[EMERGENCY] ❌ 连续 {MAX_CONSECUTIVE_ERRORS} 次超限，双臂急停！")
                    break
            else:
                consecutive_errors = 0

        # ── 帧率控制 ──────────────────────────────────────────
        elapsed = time.monotonic() - loop_start
        sleep_time = dt - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)

    # ── 清理 ──────────────────────────────────────────────────
    print("\n[Dual] 正在关闭双臂...")
    for bus, label in [(left_bus, "左臂"), (right_bus, "右臂")]:
        if bus is None:
            continue
        for sid in SEND_IDS:
            for _ in range(5):
                try:
                    disable_motor(bus, sid)
                except Exception:
                    pass
                time.sleep(0.002)
        bus.shutdown()
        print(f"[Dual] {label} 已失能并关闭")
    print("[Dual] 双臂安全退出。")


if __name__ == "__main__":
    main()
