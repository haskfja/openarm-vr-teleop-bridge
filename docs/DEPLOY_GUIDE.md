# OpenArm VR Teleoperation Bridge Deployment Guide

This repository owns the bridge and deployment tooling only. It does not redistribute `teleop_xr`, `dora-openarm-vr`, robot descriptions, or vendor SDK source code.

## 1. Hardware

- OpenArm bimanual platform with DaMiao motors
- Two CAN interfaces (`can0` and `can1`)
- Pico headset running the WebXR client used by `teleop_xr`
- Emergency stop and a clear robot workspace

Verify the actual left/right CAN wiring and motor IDs before enabling anything.

## 2. Install third-party IK software

Install [`teleop_xr`](https://github.com/qrafty-ai/teleop_xr) from its upstream repository and follow its Apache-2.0 license. It receives WebXR controller data, solves IK with JAX, and writes the joint-target JSON consumed by this bridge.

Install this repository's dependencies:

```bash
python -m pip install -r requirements.txt
```

Start the upstream OpenArm IK demo according to its documentation. The bridge default is `/tmp/teleop_xr_joints.json`; replace it with `--state-file` when needed.

## 3. Configure CAN

Review the hardware manual, verify wiring and motor IDs, then run:

```bash
sudo bash scripts/setup_can.sh
ip -details link show can0
ip -details link show can1
```

The setup script changes system CAN interfaces and requires administrator privileges.

## 4. Dry-run first

Before connecting or enabling motors:

```bash
python bridge/vr_bridge.py --help
python bridge/vr_bridge.py --dry-run --state-file /tmp/teleop_xr_joints.json
```

Dry-run must be used to validate state parsing and filtering before any motor command is sent.

## 5. Real hardware

Only after the dry-run and wiring checks pass:

```bash
sudo python bridge/vr_bridge.py \
  --left-can can0 \
  --right-can can1 \
  --state-file /tmp/teleop_xr_joints.json \
  --enable
```

Start with one arm if supported, low motion range, and a second person ready to stop power. `--enable` is intentionally required. `--yes` only suppresses the prompt and must not be used to bypass safety checks.

## 6. Monitoring and shutdown

```bash
python bridge/dual_arm_angle_monitor.py --help
python scripts/monitor_ik_solve_freq.py
```

Press `Ctrl+C` to trigger the bridge shutdown path. Independently verify the hardware emergency stop before operation.

## 7. Scope and limitations

This repository only owns the bridge, monitoring, and deployment documentation. Issues in VR tracking, IK, WebXR, robot URDFs, and vendor motor firmware belong to their respective upstream projects. No private datasets, motor logs, robot descriptions, or third-party source trees are included.
