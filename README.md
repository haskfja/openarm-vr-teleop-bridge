# OpenArm VR Teleoperation Bridge

Real-time integration between the third-party `teleop_xr` VR/IK system and a 14-DOF OpenArm platform using DaMiao MIT CAN control frames.

## Demo

[![OpenArm bimanual object-manipulation demo](assets/openarm-bimanual-object-manipulation.gif)](assets/openarm-bimanual-object-manipulation.mp4)

The animated preview and the linked MP4 both show the complete 21-second demonstration.

[Watch the full bimanual object-manipulation MP4](assets/openarm-bimanual-object-manipulation.mp4)

<details>
<summary>View the previous wide-angle VR teleoperation demo</summary>

![Previous OpenArm VR teleoperation demo](assets/openarm-vr-demo.gif)

[Watch the previous full demo](assets/openarm-vr-demo.mp4)

</details>

**My contribution:** the real-time integration layer from third-party IK targets to filtered, rate-limited, safety-monitored motor commands on the physical robot.

## Contribution

This project focuses on the integration layer:

- reads joint targets produced by `teleop_xr`;
- applies filtering, rate limiting, and jump rejection;
- maps targets to left/right OpenArm joints and grippers;
- encodes DaMiao MIT CAN frames;
- monitors motor state and tracking error;
- provides CAN setup and environment verification tools.

The `teleop_xr` source code is not included. It remains a third-party dependency.

## System architecture

```text
Pico WebXR
    |
    v
teleop_xr (third-party VR + JAX IK)
    |
    |  /tmp/teleop_xr_joints.json
    v
state reader -> jump rejection -> PT2 filter -> rate limiter
    |
    v
DaMiao MIT CAN frame encoder
    |
    +--> can0: left OpenArm
    +--> can1: right OpenArm
```

## Safety warning

This software can enable motors and move a real dual-arm robot. It is research software, not a safety-certified controller.

- Keep people and obstacles outside the workspace.
- Verify wiring, motor IDs, CAN mappings, joint limits, and emergency stop behavior.
- Start with `--dry-run` and then one arm at low speed.
- Motor commands require explicit `--enable`.
- Never use `--yes` as a substitute for a safety check.

## Install

Install the third-party IK system separately by following its official documentation:

<https://github.com/qrafty-ai/teleop_xr>

Then install this bridge's Python dependencies:

```bash
python -m pip install -r requirements.txt
```

Configure CAN FD according to the hardware manual and inspect the interfaces:

```bash
sudo bash scripts/setup_can.sh
python bridge/dual_arm_angle_monitor.py --help
```

## Dry run

The dry run never opens CAN buses or sends motor frames:

```bash
python bridge/vr_bridge.py --dry-run --state-file /tmp/teleop_xr_joints.json
```

For a real-hardware run, explicitly opt in:

```bash
sudo python bridge/vr_bridge.py \
  --left-can can0 --right-can can1 \
  --state-file /tmp/teleop_xr_joints.json \
  --enable
```

The default state file can be replaced with `--state-file`. The JSON schema is the joint-name mapping emitted by the selected `teleop_xr` OpenArm robot implementation.

## Monitoring

```bash
python bridge/dual_arm_angle_monitor.py --help
python scripts/monitor_ik_solve_freq.py
```

## Known limitations

- Hardware-specific joint zero positions and CAN IDs must be verified independently.
- The project does not include `teleop_xr`, robot URDFs, motor logs, or private datasets.
- Tested hardware and software versions may differ from another OpenArm installation.

## License and attribution

The integration code in this repository is released under the MIT License. Third-party components are listed in [THIRD_PARTY.md](THIRD_PARTY.md) and retain their original licenses.
