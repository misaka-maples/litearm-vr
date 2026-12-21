[English](README.md) | 简体中文

# litearm-vr-teleop — Quest 3 VR 遥操（手柄位姿 → 关节角）

当前控制采用固定握持锚点与受约束位姿跟踪；部署前请看[漂移修复与迁移说明](teleop/docs/anchored-tracking.md)。

基于 Quest 3 WebXR 手柄的机械臂遥操作系统。手柄位姿经**中间层 zenoh**（由
[`litearm-vr-bridge`](https://gitee.com/yudao_hz_1/litearm-vr-bridge) 从 8765 转发到
`litearm/v4/{arm}/vr_frame`）进来，做遥操语义（固定锚定位姿跟踪）+ 逆运动学解算，
输出 LiteArm V4 七轴机械臂的关节角——仿真里画出来，或者经 TCP 下发给真机跟随服务。
也可以 `--source ws` 退回「本仓库自己监听 8765、头显直连」。

本仓库**只管到关节角为止**。关节角怎么变成电机指令，是
[`litearm-vr-follow`](https://gitee.com/yudao_hz_1/litearm-vr-follow) 的事（见其 README 的 9001 协议契约）。

---

## 数据流

```
Quest 3 手柄(~72Hz)
      │ ws 8765
      ▼
litearm-vr-bridge ──zenoh litearm/v4/{arm}/vr_frame──▶ 本仓库（ws_echo_server.py）
      │  （默认数据源）                                        │
      │                          ├─ 遥操语义：固定握持锚点 + 自适应低通 + 空间滞回死区
      │                          ├─ IK：pybullet（默认）/ pinocchio + pink / exact
      │                          │
      │                          ├──▶ pybullet GUI 窗口 或 RViz2（看）
      │                          ├──▶ real_arm_client ──TCP 9001/9002──▶ arm_follow_server（动）
      │                          ├──▶ HandRemoteClient ──TCP 9004──▶ hand_server（灵巧手）
      │                          └──▶ GripperRemoteClient ──TCP 9003──▶ gripper_server（夹爪）
      │
      └──zenoh .../vr_status──▶ litearm-studio
```

- **默认 `--source zenoh`**：订阅桥转发的帧流（桥的协议见其
  `src/litearm_vr_bridge/protocol.py`）。话题 `litearm/v4/{arm_id}/vr_frame`，
  会话默认 **peer + 连 `tcp/127.0.0.1:7447`**（桥的监听端点）：peer 连不上只后台重试，
  所以**先起 teleop、后起桥也照样跑**（桥上来约 1s 内接上）。arm 段与端点都可配：
  `--arm-id` / `--zenoh-mode` / `--zenoh-connect` / `--zenoh-listen`。
- **`--source ws`**：本仓库自己监听 8765，Quest 客户端直连，不经过桥。
  适合「桥没起也要调遥操」或没有 zenoh 的机器。

---

## 功能特性

- **四种构型**：单臂水平侧装（**默认**，`robot.side: true`，`litearm_side.urdf`，
  占 left 槽 / 左手柄 / `:9001`）、单臂正装（`--upright` 或 `--no-side`，
  `litearm_description.urdf`，占 right 槽 / 右手柄 / `:9002`）、双臂侧装立柱
  （`dual_litearm_column_description`，左右臂镜像协作）、双臂正装（`dual_litearm_upright.urdf`，
  两只独立竖直臂、无立柱，home/映射复用单臂正装基准）
- **三种 IK 后端**（出厂 `--ik pybullet`）：
  - `pybullet`（出厂）— `calculateInverseKinematics`，共享固定握持锚点、自适应二阶低通、
    空间滞回死区、物理速度/加速度限幅，以及 `J4 > -18°` 近伸直奇异无侵入内收重播种脱困
  - `pin` — pinocchio + pink 微分 IK（FrameTask + 可选可操作度任务 + PostureTask，QP 硬约束，
    QP 失败时平滑退化为受限阻尼跟随）；支持单/双臂
  - `exact` — 精确任务速度（`exact_ik.py`），在关节速度盒内精确求解；不可行时由
    `bounded_task_velocity` 连续受限阻尼跟随，再经过共享物理速度/加速度限幅
- **真机跟随**（`--real`）：解算出的关节角逐帧经 TCP/JSON 下发 `arm_follow_server`，
  `gripActive` 边沿映射为 `start` / `hold`（不切换控制模式），按 `A` 键显式触发平滑回零
- **灵巧手 / 夹爪**（`--hand` / `--gripper`）：trigger 边沿经 TCP 远端驱动，
  按下=握拳/闭合，松开=张开。硬件驱动都在 `litearm-vr-follow`，本仓只发指令
- **两种显示后端**：pybullet 自带 3D 窗口（默认，零依赖）/ RViz2（需 ROS2，可叠加 TF），另支持 `none`（DIRECT 无窗口）
- **固定锚定位姿跟踪**：`gripActive` 按下=按当前实测关节与手柄位姿建立固定锚点，松开=`hold`
  清追赶；绝对目标在 `sim.freq` 下持续收敛且不会丢失误差

---

## 快速开始

### 1. 安装环境（首次）

```bash
bash environments/setup.sh   # 一键重建 conda 环境 metavr-arm
make smoke                   # 冒烟测试（应输出 SMOKE TEST PASSED）
```

> ROS2 humble 仅 RViz 显示需要（可选）。详见 [环境准备与配置](teleop/docs/environment-setup.zh-CN.md)。

### 2. 启动遥操服务

```bash
./launch/run_teleop_webxr.py    # 一键启动（默认：单臂侧装 + pybullet 逆解 + pybullet 窗口，不连真机）
make stop                        # 停止
```

默认数据源是中间层 zenoh，所以**先把桥起起来**（桥收头显的 `ws://<电脑IP>:8765`，
再转发到 `litearm/v4/armA/vr_frame`）：

```bash
# 不接桥、头显直连本机时，退回自建 WS 监听（8765）
./launch/run_teleop_webxr.py --source ws
```

### 3. 按需要打开真机 / 末端执行器

启动脚本的参数与 `--help` 一一对应，全部直通：

```bash
./launch/run_teleop_webxr.py --real                        # 连真机（关节角下发 arm_follow_server）
./launch/run_teleop_webxr.py --real --hand --hand-remote 192.168.66.95:9004   # 真机 + 灵巧手
./launch/run_teleop_webxr.py --real --gripper --gripper-remote 192.168.66.95:9003  # 真机 + 夹爪
./launch/run_teleop_webxr.py --dual                        # 双臂侧装立柱
./launch/run_teleop_webxr.py --dual --upright               # 双臂正装（两只独立竖直臂）
./launch/run_teleop_webxr.py --upright                     # 单臂正装（右手柄 / :9002）
./launch/run_teleop_webxr.py --ik exact --deadband-scale 0 # 精确任务速度 + 关死区
```

`make teleop` 也一样，用 `ARGS` 直通：`make teleop ARGS="--dual --viewer rviz"`。

---

## 配置

**全部可选项都写在 [`teleop/config/teleop.yaml`](teleop/config/teleop.yaml)**（含单位、
取值范围与「为什么是这个值」），启动脚本与服务端都读它，用 `--config` 换一份：

```bash
cp teleop/config/teleop.yaml teleop/config/my_arm.yaml
./launch/run_teleop_webxr.py --config teleop/config/my_arm.yaml
./launch/run_teleop_webxr.py --port 9000     # 命令行只用来临时覆盖单项
```

优先级：**命令行 > 配置文件 > 代码里的出厂常量**。布尔项都支持 `--x / --no-x`，
所以配置文件里写 `true` 也能从命令行关掉。配置段落：`server` / `vr`（数据源：zenoh 话题与会话）、
`env` / `robot`（含单双臂、侧装/正装）、`tuning`（手感与 `tracking` 护栏）、`sim`（频率与限幅）、`mapping`
（**标定值**：三套轴映射）、`pin_ik` / `exact_ik`、`real` / `effector` / `controller`。

配置里标着「标定值」的段落是对着真机量出来的，没有重新标定别改。加新选项要动的地方
与两张「选项 → 配置路径」表的说明见 [开发指南](teleop/docs/development.md#配置文件configteleopyaml)。

---

## 启动方式详解

所有参数见 `./launch/run_teleop_webxr.py --help`（默认值见上面的配置文件）。

### 构型

| 构型 | 命令 | 说明 |
|---|---|---|
| **单臂侧装**（默认） | `./launch/run_teleop_webxr.py`（默认启用 `--side`） | 只接一只**左**臂：占 left 槽（左手柄驱动、真机走 `:9001`），home/映射取双臂侧装左臂 |
| 单臂正装 | `--upright` 或 `--no-side` | 右手柄遥操单只竖直臂（真机走 `:9002`） |
| 双臂侧装立柱 | `--dual` | 左右手分别遥操左右臂（镜像协作） |
| 双臂正装（无立柱） | `--dual --upright` | 两只独立竖直臂，home/映射复用单臂正装基准，右臂镜像 |

### IK 后端

| 后端 | 参数 | 依赖 | 特点 |
|---|---|---|---|
| **pybullet**（默认） | `--ik pybullet` | 仅 pybullet | `calculateInverseKinematics` 追踪共享固定锚点 + `J4` 近伸直无侵入内收脱困 + 共享速度/加速度限幅 |
| pinocchio + pink | `--ik pin` | `pin` / `pin-pink` / `qpsolvers` / `quadprog` | 逐拍积分到收敛；QP 失败时回落到受限阻尼雅可比跟随 |
| `exact` 精确任务速度 | `--ik exact` | 无（纯 NumPy） | 速度盒内精确求解；不可行时由 `bounded_task_velocity` 连续受限阻尼跟随 |

### 速度与步长限制

- **`tracking.*`（`teleop/config/teleop.yaml`）**：所有激活的 IK 后端共享同一层物理速度与加速度约束（笛卡尔线/角速度限幅 + 关节速度/加速度/制动包络 `max_joint_velocity` / `max_joint_acceleration`）。
- **`sim.max_step_rad`（`0.2` rad/帧）** 与 **`exact_ik.max_joint_vel`（`10.0` rad/s）**：分别为每拍单步候选增量兜底与 `--ik exact` 速度盒上限（调到 `99.0` 等价于只放开 exact 速度盒；真机 STM32 follow 全速透传，交由固件限幅）。

### 显示后端

| 后端 | 参数 | 依赖 | 说明 |
|---|---|---|---|
| **pybullet GUI**（默认） | `--viewer gui` | 仅 Python 环境 | 自带 3D 窗口，鼠标拖拽旋转/滚轮缩放 |
| RViz2 | `--viewer rviz` | + ROS2 humble | 显示 RobotModel + TF，可叠加更多可视化 |
| 无窗口 | `--viewer none` | 仅 Python 环境 | pybullet 走 DIRECT；既不开 pybullet 窗口也不起 RViz2 |

### 真机 / 独立可插拔末端执行器节点

末端 trigger 控制已与 7 轴臂逆解彻底解耦，拆分为独立进程 `scripts/effector_node.py`（`litearm_teleop.effector_node`），直接订阅 Zenoh `litearm/v4/{arm_id}/vr_frame`（或 `--source ws`）。启动开关**互斥**，并仅在启动时自动选择该设备的标定 `tcp_offset` 预设（优先级：`--tcp-offset X Y Z`（含 `0 0 0`）> `effector.<device>_tcp_offset` / `effector.profiles.<kind>.tcp_offset` / `effector.tcp_offset` > `tuning.tcp_offset` `[0, 0, 0]`）。

| 参数 | 默认 | 说明 |
|---|---|---|
| `--real` | 关 | 启用真机桥接（`real_arm_client.py`，TCP/JSON 下发关节角） |
| `--real-left` / `--real-right` | `127.0.0.1:9001` / `:9002` | 左右臂 `arm_follow_server` 地址 |
| `--gripper` / `--no-gripper` | 关 | 启用/禁用夹爪预设（trigger 边沿 → 经 `effector_node.py` 闭合/张开） |
| `--gripper-remote` | `127.0.0.1:9003` | 夹爪服务 `gripper_server.py` 地址 |
| `--hand` / `--no-hand` | 关 | 启用/禁用灵巧手预设（trigger 边沿 → 经 `effector_node.py` 握拳/张开） |
| `--hand-remote` | `127.0.0.1:9004` | 灵巧手服务 `hand_server.py` 地址 |
| `--effector KIND\|none` / `--no-effector` | 未设（`none`） | 统一选择内置驱动（`gripper`、`hand`、`command`）、自定义 `effector.profiles.<kind>` 或裸臂（`none`） |
| `--effector-driver SPEC` | 取自预设 | 驱动插件规格：`gripper`、`hand`、`command` 或继承 `EffectorDriver` 的 `module_or_path.py:ClassName` |
| `--effector-remote ADDR` | 取自预设 | 驱动远端地址或命令模板（如 `HOST:PORT` 或 `command` 模式 shell 模板） |
| `--spawn-effector` / `--no-spawn-effector` | 自动（Zenoh 默认开） | 是否由 `run_teleop_webxr.py` 伴随拉起/清理 `scripts/effector_node.py`（桥托管模式传 `--no-spawn-effector` 并独立监管 `effector` 进程） |

> `teleop/config/teleop.yaml` 中 `gripper_tcp_offset` 与 `hand_tcp_offset` 出厂保持留空（`~`）：CAD 参考距离（沿法兰 `+Z` 方向夹爪约 `0.1627 m`、灵巧手约 `0.1182 m`）需在真机完成纯手腕旋转标定后再填入；运行期 trigger / 断连 / 重连不会修改臂 IK。
>
> 新增自定义末端无需修改 `ws_echo_server.py`：继承 `litearm_teleop.effector_node.EffectorDriver`（实现 `send(side, action)` 与可选 `check_health()` / `shutdown()`），在 `teleop.yaml` 的 `effector.profiles.<kind>` 配好参数，再以 `--effector <kind> --effector-driver path/to/driver.py:MyDriver` 启动即可。

### 命令行参数总表（`launch/run_teleop_webxr.py`）

启动脚本**只用标准库**，可由系统 `python3` 直接跑；它自己负责找到 metavr-arm 环境。
完整表见 `./launch/run_teleop_webxr.py --help`。

| 参数 | 默认 | 说明 |
|---|---|---|
| `--metavr-py PATH` | 自动解析 | metavr-arm 环境的 python；不传则按 `CONDA_PREFIX` → `conda info --base` → 常见 conda/venv 根 的顺序找 |
| `--source` | `zenoh` | 数据源：`zenoh`=订阅中间层帧流（桥转发）/ `ws`=自建 WS 监听，头显直连 |
| `--arm-id` | `armA` | zenoh 话题里的 arm 段（`litearm/v4/{arm_id}/vr_frame`）。必须与桥的 `ZENOH_ARM_ID` 一致，**填错不报错、只是收不到帧** |
| `--zenoh-mode` | `peer` | zenoh 会话模式：`peer`=连不上只后台重试，**桥后起也能接上** / `client`=开会话时就要求连上（桥没起会报错退出）/ `router` |
| `--zenoh-connect` | `tcp/127.0.0.1:7447` | zenoh 主动连的端点，逗号分隔（默认 = 同机桥的监听端点）；桥在别的机器就写那台 IP |
| `--zenoh-listen` | 空 | zenoh 监听端点（默认不监听：同机的桥已占 7447） |
| `--host` | `0.0.0.0` | WS 监听地址（`--source ws` 时用） |
| `--port` | `8765` | WS 监听端口（`--source ws` 时用） |
| `--dual` | 关 | 双臂（默认单臂侧装）；配 `--upright` 为双臂正装，否则双臂侧装立柱 |
| `--upright` | 关 | 正装模式（单臂=右手柄正装；配 `--dual`=双臂正装无立柱） |
| `--side` | 开（YAML 默认 `true`） | 单臂侧装 = 单左臂（左手柄驱动、真机走 `:9001`；传 `--no-side` 或 `--upright` 切单臂正装；`--dual` 时忽略） |
| `--viewer` | `gui` | `gui`=pybullet 窗口，`rviz`=RViz2（需 ROS2），`none`=无窗口（DIRECT，不起 RViz2） |
| `--ik` | `pybullet` | `pybullet`（出厂）/ `pin` / `exact` |
| `--tcp-offset X Y Z` | 预设 / `0 0 0` | 显式覆盖法兰系工具点偏移（米，最高优先级，含 `0 0 0`）；未传时自动读取所选末端标定的 `effector.*_tcp_offset` / `effector.profiles.<kind>.tcp_offset`，再回退 `tuning.tcp_offset`（`[0, 0, 0]`） |
| `--deadband-scale` | `1.0` | 空间滞回死区阈值乘数；`0`=关掉（**会放行追踪噪声**）。出厂阈值 `t_in=0.15mm / t_out=0.30mm / r_in=1.5mrad / r_out=3.0mrad` |
| `--smooth-alpha` | `0.35` | 自适应二阶临界阻尼低通在 60Hz 下的基础响应权重，取值 `(0, 1]`；`1.0`=不滤波，传入 `0` 会被拒绝 |
| `--resume-margin` | `1.0` | `--ik exact` 兼容参数（连续限幅路径不使用离散开关滞回） |
| `--task-residual-tolerance` | `1e-3` | `--ik exact` 判定精确求解可行的残差比例上限 |
| `--manip-weight` | `0.0` | `--ik pin` 的操纵度任务权重（出厂 `0.0` 关闭；调大会与 FrameTask 竞争） |
| `--control-frame` | `tool` | 旋转增量读在哪个系：`tool`=末端局部系（出厂/现状）/ `base_link`=基座系（绕**世界轴**转，与平移同源） |
| `--base-link-signs X Y Z` | `-1 -1 1` | `--control-frame base_link` 用的逐轴旋转符号（**本台架未重测**） |
| `--real` | 关 | 启用真机桥接 |
| `--real-left` / `--real-right` | `127.0.0.1:9001` / `:9002` | 左右臂 follow 服务地址 |
| `--hand` / `--no-hand` | 关 | 灵巧手互斥开关（启动选灵巧手 `tcp_offset` 并在独立 Zenoh 模式下伴随拉起 `effector_node.py`） |
| `--hand-remote HOST:PORT` | `127.0.0.1:9004` | 灵巧手服务 `hand_server.py` 地址 |
| `--gripper` / `--no-gripper` | 关 | 夹爪互斥开关（启动选夹爪 `tcp_offset` 并在独立 Zenoh 模式下伴随拉起 `effector_node.py`） |
| `--gripper-remote HOST:PORT` | `127.0.0.1:9003` | 夹爪服务 `gripper_server.py` 地址 |
| `--effector KIND\|none` / `--no-effector` | 未设 | 统一互斥末端选择开关（支持自定义 `effector.profiles.<kind>`） |
| `--effector-driver SPEC` | 取自预设 | 驱动插件规格（`gripper`、`hand`、`command` 或 `module_or_path.py:ClassName`） |
| `--effector-remote ADDR` | 取自预设 | 驱动远端地址或命令模板 |
| `--spawn-effector` / `--no-spawn-effector` | 自动 | 控制 launcher 是否伴随拉起/停止 `scripts/effector_node.py` |

### 直接调用（不走一键脚本）

```bash
# 7 轴遥操服务（已与末端 trigger I/O 解耦）
python scripts/ws_echo_server.py --source zenoh --arm-id armA \
    --zenoh-mode peer --zenoh-connect tcp/127.0.0.1:7447 \
    --viewer gui --ik pybullet [--dual] [--upright] [--side|--no-side] [--no-ros] \
    [--real --real-left 127.0.0.1:9001 --real-right 127.0.0.1:9002] \
    [--gripper|--hand|--effector <kind>|--no-effector] [--tcp-offset X Y Z]

# 独立可插拔末端节点（直订 Zenoh vr_frame）
python scripts/effector_node.py --source zenoh --arm-id armA \
    --zenoh-mode peer --zenoh-connect tcp/127.0.0.1:7447 \
    --effector gripper --effector-remote 127.0.0.1:9003

# 头显直连本机（不经桥、不用 zenoh）
python scripts/ws_echo_server.py --source ws --host 0.0.0.0 --port 8765 \
    --viewer gui --ik pybullet [--no-ros]

# 纯仿真（不经任何数据源，含 --viewer / --ik / --dual / --upright / --side）
python -m litearm_teleop.teleop_sim --dual --upright --viewer gui --ik pybullet
```

### 实时多路关节角订阅、录制回放与叠图诊断

遥操与跟随服务默认按各自原生频率异步发布多路关节角到 Zenoh 话题 `litearm/v4/{arm_id}/vr_joints`（亦可配 `--joint-tcp` / `--telemetry-tcp` 走本地 TCP 行流，不依赖 ROS2，慢订阅者有界丢帧绝不阻塞控制周期）：

- `ik`（遥操 IK 解算目标角；可用时在 `meta` 中记录头显源时间 `headset_ts_ms` 与输入驻留龄 `input_age_ms`，用于全链路分段时延诊断）
- `sim_current`（仿真当前关节角）
- `sim_command`（仿真实际下发指令角）
- `follow_command`（跟随服务经关节限位 clamp 后发往固件的指令角）
- `real_measured`（真机实测反馈角，缺帧、过期、断连均标 `valid=false, q=null`，绝不用旧缓存冒充）

```bash
# 1) 最小实时订阅示例（也支持 --no-zenoh --tcp 127.0.0.1:9101 --tcp 127.0.0.1:9102）
python teleop/scripts/joint_subscribe_example.py

# 2) 实时录制到 JSONL（通过桥一键启动会话时可直接用 ./scripts/up.sh --no-service --link --yes --record 自动全链路录制）
python teleop/scripts/joint_telemetry_tool.py record --out /tmp/joints.jsonl

# 3) 离线统计与按时序回放
python teleop/scripts/joint_telemetry_tool.py summary --in /tmp/joints.jsonl
python teleop/scripts/joint_telemetry_tool.py replay --in /tmp/joints.jsonl --speed 1.0

# 4) 同一时间轴叠图对比（导出零依赖自包含交互式 HTML，可选 --png / --show）
python teleop/scripts/joint_telemetry_tool.py plot --in /tmp/joints.jsonl --html /tmp/joints.html
```

---

## 遥操操作

| 手柄输入 | 行为 |
|---|---|
| **gripActive 按下** | 启动/锚定（以新鲜实测构型建立固定锚点 `start`） |
| 按住期间移动手柄 | `sim.freq` 周期连续追踪绝对目标；`--real` 时下发真机 follow |
| **gripActive 松开** | 暂停（发 `hold` 清追赶，不切换控制模式） |
| **A 键按下** | 显式平滑回零（S 曲线回零到 home） |
| **trigger 按下** | 灵巧手握拳 / 夹爪闭合（需 `--hand` / `--gripper`） |
| **trigger 松开** | 灵巧手张开 / 夹爪张开 |

trigger 是模拟量：超过阈值才算「按下」，且带消抖与最小闭合保持时间，过滤抖动。

遇到极限或不可达区域时：松开 gripActive → 手柄回舒适位 → 重新按下 gripActive 重新锚定。

---

## 目录结构

```
litearm-vr-teleop/
└── teleop/                            # 遥操工程：模型描述 + 源码 + 启停脚本
    ├── docs/                          # 架构 / 固定锚点说明 / 环境 / 使用 / 排障 / 开发
    ├── config/teleop.yaml             # 全部可选项与标定常量的唯一真源
    ├── src/litearm_teleop/            # 自有源码：配置 + 数据源 + 固定锚点 + IK + 遥测流
    │   ├── config.py                  # 纯标准库 YAML 子集读取器
    │   ├── pose_target.py             # AnchoredPoseTarget：固定锚点、自适应二阶低通、空间滞回
    │   ├── teleop_sim.py              # 单/双臂仿真 + J4 奇异内收脱困 + 共享速度/加速度限幅
    │   ├── vr_source.py               # VR 数据源：订阅中间层 zenoh 的 vr_frame 话题
    │   ├── joint_stream.py            # 异步多路关节角遥测发布（Zenoh / TCP）
    │   ├── pin_ik.py                  # pinocchio + pink 微分 IK 后端
    │   └── exact_ik.py                # 精确任务速度 + 受限阻尼回落后端
    ├── launch/
    │   ├── run_teleop_webxr.py        # 一键启动（仅标准库；命令行覆盖 teleop.yaml）
    │   └── stop_teleop.sh             # 停止
    ├── scripts/
    │   ├── ws_echo_server.py          # 遥操服务（zenoh 订阅或 WS 监听 → 同进程驱动 teleop_sim）
    │   ├── real_arm_client.py         # 真机桥接：关节角 → arm_follow_server（TCP/JSON）
    │   ├── joint_telemetry_tool.py    # 实时录制 / 回放 / 统计 / 叠图分析
    │   ├── joint_subscribe_example.py # 最小关节流订阅示例
    │   ├── probe.py                   # 逐阶段 JSONL 数据探针与归属报告
    │   ├── ros_joint_state.py         # ROS2 /joint_states 发布（RViz 用）
    │   └── decimate_meshes.py         # STL 降采样（生成 meshes_lowpoly）
    ├── models/                        # 模型描述（几何真源，各为独立 ROS2 包）
    │   ├── litearm_description/       # 单臂（上游 litearm-description 的 SE 包）
    │   │   ├── urdf/litearm_description.urdf   # 正装（joint1~7 / ee_link）
    │   │   ├── urdf/litearm_side.urdf # 水平侧装（正装的派生物）
    │   │   ├── meshes/                # 高精度 STL（RViz 用）
    │   │   └── meshes_lowpoly/        # 降采样 STL（pybullet 渲染用）
    │   └── dual_litearm_column_description/    # 双臂 URDF + STL：侧装立柱 / 正装（无立柱），
    │                                          #   两变体复用同一 macro 与 mesh
    ├── environments/                  # conda 环境定义 + 一键重建
    ├── tests/                         # 单测 + PyBullet DIRECT 集成测试
    └── Makefile  CHANGELOG.md
```

---

## 环境准备

首次部署请先看 [环境准备与配置](teleop/docs/environment-setup.zh-CN.md) —— 系统要求、依赖清单、一键安装、网络镜像渠道。

```bash
bash environments/setup.sh   # 一键重建 conda 环境 metavr-arm
make smoke                   # 冒烟测试
```

三个入口（`setup.sh` / `run_teleop_webxr.py` / `Makefile`）找的是**同一个环境**，
不用手工对齐路径：

- `setup.sh` 直接问 conda 根目录在哪（`conda info --base`），**不猜**——环境就建在那里
- 启动脚本和 `make` 按 `--metavr-py`（或 `METAVR_PY`） → 已激活的同名环境 → `conda info --base`
  → 常见 conda/venv 根 的顺序解析

所以 `bash environments/setup.sh` 之后，`make smoke` / `make teleop` 直接就能用，
不需要再告诉它们环境在哪。conda 装在非常规位置时给个提示即可：

```bash
export METAVR_PY=~/myconda/envs/metavr-arm/bin/python   # 或
make PY_ARM=~/myconda/envs/metavr-arm/bin/python smoke
```

### 运行时依赖（Python 包之外）

| 能力 | 额外需要 |
|---|---|
| 中间层 zenoh 数据源（**出厂** `--source zenoh`） | 同机跑着的 `litearm-vr-bridge`（它 listen `tcp/0.0.0.0:7447`）+ 环境里的 `eclipse-zenoh`（`environments/metavr-arm-requirements.txt` 已含） |
| RViz2 显示 | ROS2 humble |
| 真机跟随 | `litearm-vr-follow` 的 `arm_follow_server` 在 `REAL_LEFT`/`REAL_RIGHT` 上监听 |
| 灵巧手 | `litearm-vr-follow` 的 `hand_server.py` 在 `--hand-remote` 上监听（本机不需要 CAN/SDK） |
| 夹爪 | `litearm-vr-follow` 的 `gripper_server.py` 在 `--gripper-remote` 上监听（本机不需要 CAN） |

---

## 文档索引

- [环境准备与配置](teleop/docs/environment-setup.zh-CN.md) — 系统要求 / 依赖 / 安装 / 网络镜像
- [固定锚点与漂移修复](teleop/docs/anchored-tracking.md) — 固定握持参考、自适应滤波与安全机制
- [系统架构](teleop/docs/architecture.md) — 数据流 / 遥操语义 / 坐标系映射
- [使用手册](teleop/docs/user-guide.zh-CN.md) — 日常操作与常见问题
- [排障手册](teleop/docs/troubleshooting.zh-CN.md) — 全部实战踩坑记录
- [开发指南](teleop/docs/development.md) — 目录 / 配置旋钮 / 模型修改
