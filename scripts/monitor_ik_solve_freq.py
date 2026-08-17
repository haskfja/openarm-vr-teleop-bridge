#!/usr/bin/env python3
"""实时监控 IK 求解频率。读取 /tmp/teleop_xr_freq.log"""

import time, os, sys

FREQ_LOG = "/tmp/teleop_xr_freq.log"
TIMEOUT = 30.0

print("📡 实时监控 IK 求解频率")
print(f"   数据源: {FREQ_LOG}")
print()

waited = 0.0
while not os.path.exists(FREQ_LOG):
    if waited == 0:
        print("⏳ 等待 IK 服务器写入频率日志...")
        print("   1. 确认 teleop_xr IK 已重启（Ctrl+C 旧进程后重跑）")
        print("   2. Pico 连接并 Enter VR")
        print("   3. 双手按住握把")
        print()
    time.sleep(1.0)
    waited += 1.0
    if waited >= TIMEOUT:
        print(f"❌ 超时 {TIMEOUT}s，日志未出现。请检查 teleop_xr 终端")
        sys.exit(1)

print("✅ 日志已出现")
print(f"{'时间':>8s}  {'solve_hz':>10s}  {'write_hz':>10s}  {'说明'}")
print("-" * 60)

last = ""
while True:
    try:
        with open(FREQ_LOG) as f:
            content = f.read().strip()
        if content and content != last:
            last = content
            parts = {}
            for p in content.split():
                if "=" in p:
                    k, v = p.split("=")
                    try:
                        parts[k] = float(v)
                    except ValueError:
                        pass
            sh = parts.get("solve_hz", 0)
            wh = parts.get("write_hz", 0)
            sn = int(parts.get("solve_count", 0))
            if sh >= 80:
                note = "✅ 正常"
            elif sh >= 30:
                note = "⚠️ 偏低"
            elif sh > 0:
                note = "❌ 很低"
            else:
                note = "⏳ 等待"
            t = time.strftime("%H:%M:%S")
            print(f"{t:>8s}  {sh:>9.1f}Hz  {wh:>9.1f}Hz  {note}  (solves={sn})")
    except Exception as e:
        print(f"错误: {e}")
    time.sleep(1.0)
