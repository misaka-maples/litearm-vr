English | [简体中文](README.zh-CN.md)

# litearm-vr-teleop — Quest 3 VR teleoperation (controller pose -> joint angles)

The current control uses a fixed grip anchor and constrained pose tracking; read
the [drift fix and migration notes](teleop/docs/anchored-tracking.md) before
deployment.

A teleoperation system for the LiteArm based on Quest 3 WebXR controllers. The
controller pose arrives through the **middle-layer Zenoh** (forwarded by
[`litearm-vr-bridge`](https://gitee.com/yudao_hz_1/litearm-vr-bridge) from 8765
to `litearm/v4/{arm}/vr_frame`), goes through the teleoperation semantics (fixed
anchored pose tracking) and inverse kinematics, and outputs joint angles for the
LiteArm V4 seven-axis arm: either drawn in simulation or sent over TCP to the
real-arm follow service. `--source ws` falls back to "this repository listens on
8765 and the headset connects directly".

This repository **stops at joint angles**. Turning joint angles into motor
commands belongs to
[`litearm-vr-follow`](https://gitee.com/yudao_hz_1/litearm-vr-follow) (see the
9001 protocol contract in its README).

---

## Data flow

```
Quest 3 controllers (~72 Hz)
      │ ws 8765
      ▼
litearm-vr-bridge ──zenoh litearm/v4/{arm}/vr_frame──▶ this repository (ws_echo_server.py)
      │  (default data source)                                │
      │                          ├─ teleoperation semantics: fixed grip anchor + adaptive filter + spatial deadband
      │                          ├─ IK: pybullet (default) / pinocchio + pink / exact
      │                          │
      │                          ├──▶ pybullet GUI window or RViz2 (view)
      │                          ├──▶ real_arm_client ──TCP 9001/9002──▶ arm_follow_server (motion)
      │                          ├──▶ HandRemoteClient ──TCP 9004──▶ hand_server (dexterous hand)
      │                          └──▶ GripperRemoteClient ──TCP 9003──▶ gripper_server (gripper)
      │
      └──zenoh .../vr_status──▶ litearm-studio
```

- **Default `--source zenoh`**: subscribes to the frame stream forwarded by the
  bridge (its protocol is in `src/litearm_vr_bridge/protocol.py`). The topic is
  `litearm/v4/{arm_id}/vr_frame`; the session defaults to **peer + connect
  `tcp/127.0.0.1:7447`** (the bridge's listening endpoint). A peer that cannot
  connect only retries in the background, so **starting teleop before the
  bridge still works** (it connects within about 1 s once the bridge is up). The
  arm segment and endpoints are configurable: `--arm-id`, `--zenoh-mode`,
  `--zenoh-connect`, `--zenoh-listen`.
- **`--source ws`**: this repository listens on 8765 and the Quest client
  connects directly, bypassing the bridge. Useful when tuning teleoperation
  without a bridge, or on a machine without Zenoh.

---

## Features

- **Four configurations**: single-arm horizontal side mount (**default**,
  `robot.side: true`, `litearm_side.urdf`, left slot / left controller / `:9001`),
  single-arm upright (`--upright` or `--no-side`, `litearm_description.urdf`,
  right slot / right controller / `:9002`), dual-arm side-mount column
  (`dual_litearm_column_description`, mirrored left/right cooperation), and
  dual-arm upright (`dual_litearm_upright.urdf`, two independent vertical arms
  without a column; home and mapping reuse the single-arm upright baseline).
- **Three IK backends** (factory `--ik pybullet`):
  - `pybullet` (factory) — `calculateInverseKinematics` with shared fixed grip
    anchor, adaptive 2-pole low-pass filtering, spatial hysteresis deadband,
    physical joint velocity/acceleration limits, and non-invasive J4 pullback
    re-seeding near extension singularities (`J4 > -18 deg`).
  - `pin` — pinocchio + pink differential IK (FrameTask + optional manipulability
    task + PostureTask, hard configuration/velocity bounds, bounded damped
    fallback if QP fails). Supports both single and dual arms.
  - `exact` — exact task velocity (`exact_ik.py`) inside the joint velocity box
    with `bounded_task_velocity` damped fallback when infeasible, followed by the
    shared tick velocity/acceleration limits.
- **Real-arm following** (`--real`): solved joint angles are sent per frame over
  TCP/JSON to `arm_follow_server`; `gripActive` edges map to `start` / `hold`
  (without switching control mode), and the `A` button triggers explicit
  smooth cosine homing.
- **Dexterous hand / gripper** (`--hand` / `--gripper`): trigger edges drive the
  remote TCP service; press = fist/close, release = open. The hardware drivers
  live in `litearm-vr-follow`; this repository only sends commands.
- **Two display backends**: pybullet's own 3D window (default, zero
  dependencies) / RViz2 (needs ROS2, can overlay TF), plus `none` (DIRECT).
- **Fixed-anchor pose tracking**: `gripActive` press = start/anchor on current
  measured joints and controller/TCP pose, release = `hold` (clear pursuit);
  targets are tracked continuously at `sim.freq` without drift.

---

## Quick start

### 1. Install the environment (first time)

```bash
bash environments/setup.sh   # rebuild the conda environment metavr-arm
make smoke                   # smoke test (expects SMOKE TEST PASSED)
```

> ROS2 Humble is needed only for RViz display (optional). See
> [Environment setup](teleop/docs/environment-setup.md).

### 2. Start the teleoperation service

```bash
./launch/run_teleop_webxr.py    # one command (default: single-arm side mount + pybullet IK + pybullet window, no real arm)
make stop                        # stop
```

The default data source is the middle-layer Zenoh, so **start the bridge first**
(it receives the headset on `ws://<PC-IP>:8765` and forwards to
`litearm/v4/armA/vr_frame`):

```bash
# Without the bridge, let the headset connect directly to this machine (local WS listener on 8765)
./launch/run_teleop_webxr.py --source ws
```

### 3. Enable the real arm / end effector as needed

Launcher arguments map one-to-one to `--help` and are passed through:

```bash
./launch/run_teleop_webxr.py --real                        # real arm (joint angles to arm_follow_server)
./launch/run_teleop_webxr.py --real --hand --hand-remote 192.168.66.95:9004   # real arm + dexterous hand
./launch/run_teleop_webxr.py --real --gripper --gripper-remote 192.168.66.95:9003  # real arm + gripper
./launch/run_teleop_webxr.py --dual                        # dual-arm side-mount column
./launch/run_teleop_webxr.py --dual --upright               # dual-arm upright (two independent vertical arms)
./launch/run_teleop_webxr.py --upright                     # single-arm upright (right controller / :9002)
./launch/run_teleop_webxr.py --ik exact --deadband-scale 0 # exact task velocity + deadband off
```

`make teleop` behaves the same and passes `ARGS` through:
`make teleop ARGS="--dual --viewer rviz"`.

---

## Configuration

**Every option lives in [`teleop/config/teleop.yaml`](teleop/config/teleop.yaml)**
(units, valid ranges, and why each value was chosen). Both the launcher and the
server read it; use `--config` to select another file:

```bash
cp teleop/config/teleop.yaml teleop/config/my_arm.yaml
./launch/run_teleop_webxr.py --config teleop/config/my_arm.yaml
./launch/run_teleop_webxr.py --port 9000     # the command line only for temporary overrides
```

Priority: **command line > configuration file > factory constants in code**.
Every boolean supports `--x` / `--no-x`, so a `true` in the file can still be
turned off from the command line. Sections: `server` / `vr` (data source: Zenoh
topic and session), `env` / `robot` (single/dual arm, side/upright), `tuning`
(feel and `tracking` limits), `sim` (rates and limits), `mapping` (**calibration
values**: three axis mappings), `pin_ik` / `exact_ik`, `real` / `effector` /
`controller`.

Sections marked as "calibration values" were measured against the real arm; do
not change them without recalibrating. For where to add a new option and the two
"option -> config path" tables, see the
[development guide](teleop/docs/development.md#配置文件configteleopyaml).

---

## Launch details

All arguments are in `./launch/run_teleop_webxr.py --help` (defaults are in the
configuration file above).

### Configurations

| Configuration | Command | Notes |
|---|---|---|
| **Single-arm side mount** (default) | `./launch/run_teleop_webxr.py` (`--side` on by default) | A single **left** arm: occupies the left slot (left controller, real arm on `:9001`); home/mapping use the dual-arm side-mount left arm |
| Single-arm upright | `--upright` or `--no-side` | Right controller drives one vertical arm (real arm on `:9002`) |
| Dual-arm side-mount column | `--dual` | Left/right controllers drive left/right arms (mirrored cooperation) |
| Dual-arm upright (no column) | `--dual --upright` | Two independent vertical arms; home/mapping reuse the single-arm upright baseline, right arm mirrored |

### IK backends

| Backend | Argument | Dependencies | Characteristics |
|---|---|---|---|
| **pybullet** (default) | `--ik pybullet` | pybullet only | `calculateInverseKinematics` driving the shared fixed-anchor TCP target + non-invasive J4 pullback re-seeding + shared physical velocity/accel clamping |
| pinocchio + pink | `--ik pin` | `pin` / `pin-pink` / `qpsolvers` / `quadprog` | Integrated per tick until convergence; bounded damped fallback if QP fails |
| `exact` exact task velocity | `--ik exact` | none (pure NumPy) | Solves exact velocity inside box when feasible, otherwise falls back continuously to `bounded_task_velocity` |

### Speed and step limits

- **`tracking.*` (`teleop/config/teleop.yaml`)**: governs shared Cartesian speed limits (`max_linear_velocity`, `max_angular_velocity`) and joint velocity/acceleration/braking caps (`max_joint_velocity`, `max_joint_acceleration`) applied across all active IK backends.
- **`sim.max_step_rad` (`0.2` rad/frame)** and **`exact_ik.max_joint_vel` (`10.0` rad/s)**: candidate step cap per IK solve and exact-solver velocity box bound (`99.0` effectively disables only the exact-solver speed box bound; STM32 follow runs full-speed under firmware limiting).

### Display backends

| Backend | Argument | Dependencies | Notes |
|---|---|---|---|
| **pybullet GUI** (default) | `--viewer gui` | Python environment only | Own 3D window; drag to rotate, scroll to zoom |
| RViz2 | `--viewer rviz` | + ROS2 Humble | Shows RobotModel + TF and can overlay more visualisations |
| Headless | `--viewer none` | Python environment only | pybullet runs in DIRECT mode; no pybullet window and no RViz2 |

### Real arm / pluggable end-effector node

End-effector trigger control is decoupled from 7-DOF arm IK into a standalone process (`scripts/effector_node.py` / `litearm_teleop.effector_node`) subscribing directly to Zenoh `litearm/v4/{arm_id}/vr_frame` (or `--source ws`). Startup switches are **mutually exclusive** and also select the mounted device's calibrated `tcp_offset` preset once at startup (`--tcp-offset X Y Z`, including `0 0 0`, always overrides device calibration > `tuning.tcp_offset` `[0, 0, 0]`).

| Argument | Default | Notes |
|---|---|---|
| `--real` | off | Enable real-arm bridging (`real_arm_client.py`, joint angles over TCP/JSON) |
| `--real-left` / `--real-right` | `127.0.0.1:9001` / `:9002` | `arm_follow_server` address for the left/right arm |
| `--gripper` / `--no-gripper` | off | Enable/disable gripper preset (trigger edge -> close/open via `effector_node.py`) |
| `--gripper-remote` | `127.0.0.1:9003` | `gripper_server.py` TCP address |
| `--hand` / `--no-hand` | off | Enable/disable dexterous hand preset (trigger edge -> fist/open via `effector_node.py`) |
| `--hand-remote` | `127.0.0.1:9004` | `hand_server.py` TCP address |
| `--effector KIND\|none` / `--no-effector` | unset (`none`) | Unified selector for built-in (`gripper`, `hand`, `command`), custom `effector.profiles.<kind>` entries, or bare arm (`none`) |
| `--effector-driver SPEC` | from preset | Driver plugin spec: `gripper`, `hand`, `command`, or `module_or_path.py:ClassName` subclassing `EffectorDriver` |
| `--effector-remote ADDR` | from preset | Driver endpoint or command template (e.g. `HOST:PORT`, or shell template for `command`) |
| `--spawn-effector` / `--no-spawn-effector` | auto (`on` for Zenoh) | Let `run_teleop_webxr.py` manage `scripts/effector_node.py` as a sibling process (Bridge passes `--no-spawn-effector` and supervises `effector` directly) |

> `gripper_tcp_offset` and `hand_tcp_offset` ship unset (`~`) in `teleop/config/teleop.yaml` — CAD reference distances along flange `+Z` (`~0.1627 m` gripper, `~0.1182 m` hand) must be verified by pure-wrist-rotation calibration on the real arm before enabling them. Runtime trigger/disconnect events never mutate arm IK.
>
> To add a custom end-effector without editing `ws_echo_server.py`, subclass `EffectorDriver` in `litearm_teleop.effector_node` (implementing `send(side, action)` plus optional `check_health()` / `shutdown()`), register a profile under `effector.profiles.<kind>` in `teleop.yaml`, and launch with `--effector <kind> --effector-driver path/to/driver.py:MyDriver`.

### Full command-line reference (`launch/run_teleop_webxr.py`)

The launcher **uses only the standard library**, so the system `python3` can run
it; it finds the metavr-arm environment itself. The complete table is in
`./launch/run_teleop_webxr.py --help`.

| Argument | Default | Notes |
|---|---|---|
| `--metavr-py PATH` | auto | Python of the metavr-arm environment; when omitted, resolved via `CONDA_PREFIX` -> `conda info --base` -> common conda/venv roots |
| `--source` | `zenoh` | Data source: `zenoh` = subscribe to the middle-layer frame stream (bridge forwarding) / `ws` = own WS listener with the headset connecting directly |
| `--arm-id` | `armA` | Arm segment in the Zenoh topic (`litearm/v4/{arm_id}/vr_frame`). Must match the bridge's `ZENOH_ARM_ID`; **a wrong value does not error, it simply receives no frames** |
| `--zenoh-mode` | `peer` | Zenoh session mode: `peer` = retry in the background, **connects even if the bridge starts later** / `client` = requires a connection at session start (errors out without the bridge) / `router` |
| `--zenoh-connect` | `tcp/127.0.0.1:7447` | Endpoints Zenoh actively connects to, comma-separated (default = the local bridge's listening endpoint); use that machine's IP when the bridge is remote |
| `--zenoh-listen` | empty | Zenoh listening endpoints (default none: the local bridge already owns 7447) |
| `--host` | `0.0.0.0` | WS listening address (with `--source ws`) |
| `--port` | `8765` | WS listening port (with `--source ws`) |
| `--dual` | off | Dual arm (default single-arm side mount); with `--upright` dual-arm upright, otherwise dual-arm side-mount column |
| `--upright` | off | Upright mode (single arm: upright right controller; with `--dual`: dual-arm upright without column) |
| `--side` | on (`true` in YAML) | Single-arm side mount = single left arm (left controller, real arm on `:9001`; pass `--no-side` or `--upright` for single-arm upright; ignored when `--dual`) |
| `--viewer` | `gui` | `gui` = pybullet window, `rviz` = RViz2 (needs ROS2), `none` = headless (DIRECT, no RViz2) |
| `--ik` | `pybullet` | `pybullet` (factory) / `pin` / `exact` |
| `--tcp-offset X Y Z` | preset / `0 0 0` | Explicit flange-frame tool offset override in metres (highest precedence, including `0 0 0`). When omitted, uses the selected effector's calibrated `effector.*_tcp_offset` / `effector.profiles.<kind>.tcp_offset`, falling back to `tuning.tcp_offset` (`[0, 0, 0]`) |
| `--deadband-scale` | `1.0` | Spatial hysteresis deadband multiplier; `0` = off (**lets tracking noise through**). Factory thresholds: `t_in=0.15mm`, `t_out=0.30mm`, `r_in=1.5mrad`, `r_out=3.0mrad` |
| `--smooth-alpha` | `0.35` | Base 60 Hz equivalent weight of the adaptive 2-pole critically damped filter, in `(0, 1]`; `1.0` = no filtering. `0` is rejected |
| `--resume-margin` | `1.0` | Legacy compatibility parameter for `--ik exact` (continuous clamping uses no discrete switch hysteresis) |
| `--task-residual-tolerance` | `1e-3` | Residual ratio cap for `--ik exact` exact-feasibility check |
| `--manip-weight` | `0.0` | Manipulability task weight for `--ik pin` (pushes redundancy toward better-conditioned Jacobians); factory `0.0` |
| `--control-frame` | `tool` | Frame in which rotation deltas are read: `tool` = end-effector local frame (factory/current) / `base_link` = base frame (rotates about **world axes**) |
| `--base-link-signs X Y Z` | `-1 -1 1` | Per-axis rotation signs for `--control-frame base_link` (**not re-measured on this bench**) |
| `--real` | off | Enable real-arm bridging |
| `--real-left` / `--real-right` | `127.0.0.1:9001` / `:9002` | Follow service addresses for the left/right arm |
| `--hand` / `--no-hand` | off | Mutually exclusive dexterous hand selector (selects hand `tcp_offset` + spawns `effector_node.py` in standalone Zenoh mode) |
| `--hand-remote HOST:PORT` | `127.0.0.1:9004` | `hand_server.py` address |
| `--gripper` / `--no-gripper` | off | Mutually exclusive gripper selector (selects gripper `tcp_offset` + spawns `effector_node.py` in standalone Zenoh mode) |
| `--gripper-remote HOST:PORT` | `127.0.0.1:9003` | `gripper_server.py` address |
| `--effector KIND\|none` / `--no-effector` | unset | Unified mutually exclusive end-effector selector (supports custom `effector.profiles.<kind>`) |
| `--effector-driver SPEC` | from preset | Driver spec (`gripper`, `hand`, `command`, or `module_or_path.py:ClassName`) |
| `--effector-remote ADDR` | from preset | Driver remote endpoint or command template |
| `--spawn-effector` / `--no-spawn-effector` | auto | Control whether the launcher spawns/stops `scripts/effector_node.py` |

### Direct invocation (without the launcher)

```bash
# 7-DOF arm teleoperation service (completely decoupled from effector trigger I/O)
python scripts/ws_echo_server.py --source zenoh --arm-id armA \
    --zenoh-mode peer --zenoh-connect tcp/127.0.0.1:7447 \
    --viewer gui --ik pybullet [--dual] [--upright] [--side|--no-side] [--no-ros] \
    [--real --real-left 127.0.0.1:9001 --real-right 127.0.0.1:9002] \
    [--gripper|--hand|--effector <kind>|--no-effector] [--tcp-offset X Y Z]

# Standalone pluggable end-effector node (subscribes directly to Zenoh vr_frame)
python scripts/effector_node.py --source zenoh --arm-id armA \
    --zenoh-mode peer --zenoh-connect tcp/127.0.0.1:7447 \
    --effector gripper --effector-remote 127.0.0.1:9003

# Headset connects directly to this machine (no bridge, no zenoh)
python scripts/ws_echo_server.py --source ws --host 0.0.0.0 --port 8765 \
    --viewer gui --ik pybullet [--no-ros]

# Pure simulation (no data source, includes --viewer / --ik / --dual / --upright / --side)
python -m litearm_teleop.teleop_sim --dual --upright --viewer gui --ik pybullet
```

### Real-time joint angle streams, record/replay, and overlay diagnostics

Teleop and Follow asynchronously publish per-arm joint streams at their native rates to Zenoh `litearm/v4/{arm_id}/vr_joints` (or local TCP JSON lines via `--joint-tcp` / `--telemetry-tcp`, with bounded queues and drop counters so slow subscribers never block the control loop, without requiring ROS2):

- `ik` (Teleop IK solver target angles; `meta` includes `headset_ts_ms` and `input_age_ms` when available for end-to-end link latency attribution)
- `sim_current` (simulation current joint angles)
- `sim_command` (simulation downstream command angles)
- `follow_command` (Follow post-clamp firmware command angles)
- `real_measured` (real robot measured feedback angles; stale/disconnected frames report `valid=false, q=null` and never reuse cached values)

```bash
# 1) Minimal live subscriber example (also supports --no-zenoh --tcp 127.0.0.1:9101 --tcp 127.0.0.1:9102)
python teleop/scripts/joint_subscribe_example.py

# 2) Record live streams to JSONL (or pass --record to litearm-vr-bridge/scripts/up.sh to auto-record the whole session)
python teleop/scripts/joint_telemetry_tool.py record --out /tmp/joints.jsonl

# 3) Offline summary and timed replay
python teleop/scripts/joint_telemetry_tool.py summary --in /tmp/joints.jsonl
python teleop/scripts/joint_telemetry_tool.py replay --in /tmp/joints.jsonl --speed 1.0

# 4) Shared-timeline overlay plot (exports self-contained interactive HTML; optional --png / --show)
python teleop/scripts/joint_telemetry_tool.py plot --in /tmp/joints.jsonl --html /tmp/joints.html
```

---

## Teleoperation

| Controller input | Behaviour |
|---|---|
| **gripActive pressed** | Start/anchor (`start` against fresh measured joints, records current controller/TCP anchor) |
| Move the controller while held | Continuous anchored pose tracking at `sim.freq`; with `--real` sent to `arm_follow_server` |
| **gripActive released** | Hold/pause (`hold` clears pursuit without mode switching) |
| **A button pressed** | Explicit smooth cosine homing back to home configuration |
| **trigger pressed** | Dexterous hand fist / gripper close (needs `--hand` / `--gripper`) |
| **trigger released** | Dexterous hand open / gripper open |

The trigger is analogue: it counts as "pressed" only above a threshold, with
debouncing and minimum close duration to filter jitter.

When approaching a singularity or unreachable region: release `gripActive`,
return the controller to neutral, and press `gripActive` again to re-anchor.

---

## Directory layout

```
litearm-vr-teleop/
└── teleop/                            # teleoperation project: model descriptions + sources + launch/stop scripts
    ├── docs/                          # architecture / anchored-tracking / environment / user guide / troubleshooting / development
    ├── config/teleop.yaml             # all configuration options & calibration constants
    ├── src/litearm_teleop/            # own sources: config + data source + anchored target + IK + telemetry
    │   ├── config.py                  # stdlib-only YAML subset loader
    │   ├── pose_target.py             # AnchoredPoseTarget: fixed grip anchor, adaptive 2-pole LPF, spatial deadband
    │   ├── teleop_sim.py              # single/dual-arm simulation + J4 pullback escape + shared velocity/accel clamping
    │   ├── vr_source.py               # VR data source: subscribes to the middle-layer zenoh vr_frame topic
    │   ├── joint_stream.py            # async multi-stream joint telemetry publisher (Zenoh / TCP)
    │   ├── pin_ik.py                  # pinocchio + pink differential IK backend
    │   └── exact_ik.py                # exact task-velocity + bounded damped fallback backend
    ├── launch/
    │   ├── run_teleop_webxr.py        # one-command launcher (standard library only; arguments override teleop.yaml)
    │   └── stop_teleop.sh             # stop
    ├── scripts/
    │   ├── ws_echo_server.py          # teleoperation service (zenoh subscription or WS listener -> teleop_sim in-process)
    │   ├── real_arm_client.py         # real-arm bridge: joint angles -> arm_follow_server (TCP/JSON)
    │   ├── joint_telemetry_tool.py    # record / replay / summary / overlay plot
    │   ├── joint_subscribe_example.py # minimal joint stream subscriber example
    │   ├── probe.py                   # per-stage diagnostic JSONL writer / attribution report
    │   ├── ros_joint_state.py         # ROS2 /joint_states publication (for RViz)
    │   └── decimate_meshes.py         # STL decimation (generates meshes_lowpoly)
    ├── models/                        # model descriptions (geometry source of truth, each an independent ROS2 package)
    │   ├── litearm_description/       # single arm (the SE package from upstream litearm-description)
    │   │   ├── urdf/litearm_description.urdf   # upright (joint1~7 / ee_link)
    │   │   ├── urdf/litearm_side.urdf # horizontal side mount (derived from the upright model)
    │   │   ├── meshes/                # high-detail STL (for RViz)
    │   │   └── meshes_lowpoly/        # decimated STL (for pybullet rendering)
    │   └── dual_litearm_column_description/    # dual-arm URDF + STL: side-mount column / upright (no column),
    │                                          #   both variants reuse the same macro and mesh
    ├── environments/                  # conda environment definition + one-command rebuild
    ├── tests/                         # unit + PyBullet DIRECT integration tests
    └── Makefile  CHANGELOG.md
```

---

## Environment setup

For a first deployment read [Environment setup](teleop/docs/environment-setup.md):
system requirements, dependency list, one-command install, and network mirrors.

```bash
bash environments/setup.sh   # rebuild the conda environment metavr-arm
make smoke                   # smoke test
```

The three entry points (`setup.sh` / `run_teleop_webxr.py` / `Makefile`) all
resolve the **same environment**, so paths do not need to be aligned by hand:

- `setup.sh` asks conda for its root (`conda info --base`) and **does not
  guess** — the environment is created there
- the launcher and `make` resolve in this order: `--metavr-py` (or `METAVR_PY`)
  -> an already-activated environment with the same name -> `conda info --base`
  -> common conda/venv roots

So after `bash environments/setup.sh`, `make smoke` / `make teleop` work
directly without telling them where the environment is. If conda lives in an
unusual place, give a hint:

```bash
export METAVR_PY=~/myconda/envs/metavr-arm/bin/python   # or
make PY_ARM=~/myconda/envs/metavr-arm/bin/python smoke
```

### Runtime dependencies (beyond Python packages)

| Capability | Additional requirement |
|---|---|
| Middle-layer Zenoh data source (**factory** `--source zenoh`) | A local `litearm-vr-bridge` (listening on `tcp/0.0.0.0:7447`) + `eclipse-zenoh` in the environment (already in `environments/metavr-arm-requirements.txt`) |
| RViz2 display | ROS2 Humble |
| Real-arm following | `arm_follow_server` from `litearm-vr-follow` listening on `REAL_LEFT`/`REAL_RIGHT` |
| Dexterous hand | `hand_server.py` from `litearm-vr-follow` listening on `--hand-remote` (this machine needs no CAN/SDK) |
| Gripper | `gripper_server.py` from `litearm-vr-follow` listening on `--gripper-remote` (this machine needs no CAN) |

---

## Documentation index

- [Environment setup](teleop/docs/environment-setup.md) — system requirements / dependencies / installation / network mirrors
- [Anchored tracking](teleop/docs/anchored-tracking.md) — fixed grip-anchor tracking, adaptive filtering, and safety rules
- [Architecture](teleop/docs/architecture.md) — data flow / teleoperation semantics / coordinate mapping
- [User guide](teleop/docs/user-guide.md) — daily operation and common questions
- [Troubleshooting](teleop/docs/troubleshooting.md) — all field-proven pitfalls
- [Development guide](teleop/docs/development.md) — layout / configuration knobs / model changes
