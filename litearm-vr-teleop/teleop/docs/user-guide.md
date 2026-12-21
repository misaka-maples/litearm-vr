English | [简体中文](user-guide.zh-CN.md)

# User guide

## All options live in one file: `config/teleop.yaml`

Every tunable option, including units, valid ranges and descriptions, is in
`config/teleop.yaml`: rates, limits, initial pose, axis-mapping calibration,
IK solver parameters, deadband feel, real-arm addresses, and dexterous-hand and
gripper parameters. Both the launcher and the server read it.

Priority: **command line > configuration file > code defaults**. Therefore:

```bash
cp config/teleop.yaml config/my_arm.yaml   # edit this copy, leave the shipped file alone
./launch/run_teleop_webxr.py --config config/my_arm.yaml
./launch/run_teleop_webxr.py --port 9000   # override one item without editing the file
```

- Boolean entries support `--x` and `--no-x` (for example `--dual` and
  `--no-dual`); a `true` value in the file can still be turned off from the
  command line.
- Sections marked as **calibration values** (`mapping`, gripper travel, and
  per-device `effector.*_tcp_offset` / `tuning.tcp_offset`) were measured
  against the real arm. Do not change them without recalibrating: nothing
  errors, but the hand-to-arm correspondence becomes wrong.
- Removing a key from the configuration file does not error; that key falls
  back to the code default.

## Per-session flow (zenoh controller teleoperation)

1. **Start the bridge** (PC): `litearm-vr-bridge` (receives the headset on 8765
   and forwards to the Zenoh topic `litearm/v4/{arm}/vr_frame`). This repository
   reads frames from that topic by default.
2. **Start the server** (PC):
   ```bash
   ./launch/run_teleop_webxr.py              # bare arm (zenoh + pybullet)
   ./launch/run_teleop_webxr.py --gripper    # + independent effector_node.py & gripper tcp_offset preset
   ./launch/run_teleop_webxr.py --hand       # + independent effector_node.py & hand tcp_offset preset
   ```
   A pybullet 3D window opens (drag to rotate, scroll to zoom) and the arm holds
   its initial pose. The terminal prints
   `数据源: 中间层 zenoh litearm/v4/armA/vr_frame (...)`.
   To let the headset connect directly without the bridge, use `--source ws`
   (the headset then connects to `ws://<PC-IP>:8765/`).

3. **Connect the headset client**:
   - The Quest client connects to `ws://<PC-IP>:8765/` (the bridge's listening
     address, on the same Wi-Fi as the PC).
   - Controller data starts flowing (one JSON frame per update, containing
     `leftController` and `rightController`).
   - When the first frame arrives the terminal prints
     `[诊断] 首帧原始数据: ...`; only then are frames really arriving.

3. **Teleoperate**:
   | Action | Function |
   |---|---|
   | Active controller `gripActive` pressed (`left` for default side mount; `right` for `--upright`/`--no-side`) | Start / anchor (`start`) |
   | Active controller `gripActive` released | Hold / pause (`hold`) |
   | Move / rotate the controller | Track the fixed grip anchor continuously |
   | Active controller `A` button pressed | Explicit smooth cosine homing back to `home` |
   | Both grips released + hold the left menu button (or both thumbstick clicks) for 1.2 s | Recenter: rotate the tracking frame to the direction you face now |
   | Release and press `gripActive` again | Re-anchor in the new frame and resume |
   | Trigger | Independent `effector_node.py` (needs mutually exclusive `--gripper`, `--hand`, or `--effector <kind>`; ignored by arm IK) |

## Recenter after turning to face a new direction

The hand-to-arm mapping is fixed to the tracking space the headset established when
the client started. If you turn to face the monitor after starting, "push forward"
no longer means the same direction in the tracking space, so the arm responds in the
wrong body-relative direction. **Do not restart the client or recalibrate
`mapping.*`.** Recenter instead:

1. Release both grips.
2. Hold the **left menu button** for 1.2 s. If the headset system intercepts the
   menu button, hold **both thumbstick clicks** for 1.2 s instead. Keep the headset
   tracking and do not look straight up or down.
3. The controllers vibrate and the headset panel shows the recenter status. The
   headset rotates the tracking space to your current heading and increments the
   `recenter` counter in the frame stream.
4. Release and press `gripActive` again. The arm holds through the coordinate jump
   and re-anchors on the fresh grip; it never treats the jump as hand motion.

The teleop terminal prints `收到重定位 #N：已丢弃握持锚点，等待重新握持`, and the
bridge/Studio link panel shows a re-grip hint until the next grip press. The existing
single/dual and upright/side mapping sets stay valid.

## Scene visualisation (pybullet window)

- The arm itself (URDF STL rendering)
- A grey visual ground plane (display only, no collision)

## Quick troubleshooting

| Symptom | Action |
|---|---|
| Cannot connect over ws | Check the IP, that the PC and headset are on the same subnet, that the **bridge** is running, and port 8765 (this repository listens only with `--source ws`) |
| The server runs but receives no frames | 1. Is the bridge running (the default source is the middle layer)? 2. Does `--arm-id` match the bridge's `ZENOH_ARM_ID` (a mismatch is silent and simply receives nothing)? 3. Does `--zenoh-connect` point at the bridge's listening endpoint (default `tcp/127.0.0.1:7447`)? 4. Does the terminal print `[诊断] 首帧原始数据`? As a fallback use `--source ws` and connect the headset directly, to confirm the headset is sending |
| The arm does not move | Press the active controller's grip (`gripActive`, default `--side right`) first; the controller must be tracked (keep it in the headset's field of view) |
| The arm is stuck | Release `gripActive` to pause, return the controller to neutral, press `gripActive` again to re-anchor; watch the terminal for IK, tracking, or singularity warnings |
| After turning to face the monitor, forward/left/right feel rotated | Run the recenter gesture (both grips released, hold the left menu or both thumbstick clicks for 1.2 s), then re-press grip. Do not recalibrate `mapping.*` |
| During large hand motions (with `--ik exact`) the arm holds position | Under `--ik exact`, when required joint velocity exceeds `exact_ik.max_joint_vel` or approaches singularity, the solver holds position cleanly instead of applying a partial step. Increase `exact_ik.max_joint_vel` in `config/teleop.yaml` or use the default `--ik pin` solver |
| Motion direction or mirroring is wrong | Adjust the `mapping` section of `config/teleop.yaml` (`axis_remap`, `translation_remap`, `rotation_signs`, `dual_*`) and restart (see `architecture.md`) |
| Changes to `config/teleop.yaml` have no effect | 1. Check that the `[配置] <path>` line at startup points at the file you edited (`--config` selects another file); 2. the same item was also given on the command line, and the **command line wins**; 3. a misspelled key or wrong indentation silently falls back to the default; `make test-config` reports it |
| Cannot connect after changing networks | Re-run `run_teleop_webxr.py` (it refreshes the IP), then reconnect the client |
