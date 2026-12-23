# 系统架构

## 总体数据流（中间层 zenoh 手柄方案，出厂）

```
Quest 3 客户端（手柄位姿，~72Hz）
   │ 手柄 JSON：leftController / rightController
   │ 每帧 { position{x,y,z}, quaternion{x,y,z,w}, rotation(欧拉), gripActive, trigger, tracked }
   ▼ WebSocket (ws, 8765)
litearm-vr-bridge（同机；收帧、状态汇总、掉线兜底、进程启停）
   │ **原样透传**每帧（不合并/不节流/不重排），zenoh pub
   ▼ zenoh 话题 litearm/v4/{arm_id}/vr_frame（arm_id 默认 armA）
   ├──► 遥操服务 scripts/ws_echo_server.py（仅 7 轴臂 IK + 仿真/真机桥接）
   │      订阅上述话题（src/litearm_teleop/vr_source.py）→ gripActive/A 键 → teleop_sim.py
   │      ▼ pybullet calculateInverseKinematics（或 pin/exact）→ 物理速度/加速度限幅 → 显示/真机
   └──► 独立末端节点 scripts/effector_node.py（可选，可插拔 EffectorDriver）
          同样订阅 vr_frame → trigger 边沿去抖 → gripper/hand/command/自定义插件驱动
```

- 本仓**只订阅、不上报**：话题、arm 段与会话参数都可配（`config/teleop.yaml` 的 `vr:` 段）。
  ⚠ **不做解析以外的加工** —— 桥那边定死了「只透传」，本仓再合并/节流就等于偷偷改协议。
- **`--source ws`（回退）**：本仓自己监听 8765，Quest 客户端直连（下面「WS 回退」一节）。
  两条路收到的都是**同一种帧**，之后完全同构。

## 为什么这个数据源是「中间层」而不是本仓自建 WS

桥（`litearm-vr-bridge`）要集中做三件本仓做不了的事：状态汇总（头显/真机/进程合成一条
状态流给上位机）、掉线兜底（>500ms 无帧就地持位）、进程启停。这些都要求**收帧位置唯一**，
所以头显只连桥，本仓从 zenoh 拿帧。桥的完整设计见其 `docs/DESIGN.md`。

## zenoh 会话怎么连（`vr_source.ZenohFrameSource`）

| 配置 | 出厂 | 为什么 |
|---|---|---|
| `vr.source` | `zenoh` | 出厂走中间层；`ws` 是本仓自建监听（无桥时用） |
| `vr.arm_id` | `armA` | 话题里的 arm 段，必须与桥的 `ZENOH_ARM_ID`、`litearm-server --arm-id` 一致。**不一致不报错，只是永远收不到帧** |
| `vr.zenoh_mode` | `peer` | 可连也可被连。**为什么不是 client**：client 要求开会话时就已连上端点，桥没起会直接 `ZError` 抛错退出 —— 而「先起 teleop、后起桥」是正常顺序。peer 连不上只是后台重试（实测桥后起约 **1s** 内接上） |
| `vr.zenoh_connect` | `tcp/127.0.0.1:7447` | 桥的监听端点（桥在别的机器就写那台 IP）。逗号分隔可给多个。**配了它就不做组播/流言发现**（只跟写明的端点说话） |
| `vr.zenoh_listen` | 空 | 默认不监听：桥已经 listen 在 7447，同机再听会撞端口。要给别的机器留入口才配 |

话题与会话这套与桥 `docs/DEPLOY.md` 里「消费者」那条配方同源（只是模式从 client 换成 peer，
理由见上表）。

**回调线程与队列。** zenoh 的订阅回调跑在它自己的线程上，而 pybullet 必须在主线程调，
所以回调只做「解码 + 入队」（深度 64 同桥，保留控制边沿帧并合并同状态中间位姿），事件循环通过
`on_frame` 唤醒及 `tick()` 前同步排空将帧送入 `TeleopBridge`。空载荷/非 UTF-8 样本计数记错，
与桥的 `TeleopPublisher` 同一纪律。

**Ctrl-C 要自己抢回来。** zenoh 的 Rust 运行时会装自己的 SIGINT 处理（做优雅退出），
装完就把信号吞了 —— KeyboardInterrupt 再也到不了 Python，前台按 Ctrl-C 毫无反应
（只能 SIGTERM / Ctrl-\\）。所以 `start()` 在 `zenoh.open()` **之后**又装了一次 Python
的处理器（它直接调 sigaction、不走 Python 的 signal 模块，之后再装才盖得住）。
回归用例：`tests/test_vr_source.py` 的信号用例（真发 SIGINT，验子进程能不能被打断）。

## WS 回退（`--source ws`）

```
Quest 3 客户端 ──ws 8765──▶ scripts/ws_echo_server.py（同进程驱动 teleop_sim）
```

- 没有桥、或本机没有 zenoh，也要能调遥操：这条路与改造前逐字相同，只是变成了**可选**。
- 数据源不同、之后完全同构：同一个 `TeleopBridge.handle_frame`。
- 启动：`./launch/run_teleop_webxr.py --source ws`（或直接
  `python scripts/ws_echo_server.py --source ws --host 0.0.0.0 --port 8765`）。
- 只有这条路占 8765，所以启动脚本**只在 `--source ws` 时**查端口占用。

## 配置层（`config/teleop.yaml`）

```
config/teleop.yaml ──► launch/run_teleop_webxr.py ──┬─► 自己用（host/port/单双臂/显示后端/数据源）
   （全部可选项）        优先级: 命令行>配置>常量     ├─► --config 转发 ──► scripts/ws_echo_server.py（启动时按末端预设选 tcp_offset）
                                                      └─► 伴随启动/桥独立托管 ──► scripts/effector_node.py（独立订阅 vr_frame）
```

- 读取器 `src/litearm_teleop/config.py` **只用标准库**（自带 YAML 子集解析器）。这不是
  洁癖：启动脚本要在 metavr-arm 环境建好之前、用系统 python3 跑，那时既没有 pybullet
  也没有第三方 YAML 库。
- 两个入口都读**同一个文件**（启动脚本把 `--config` 原样转发给服务端），所以不会出现
  「启动脚本按 A 配置、服务端按 B 配置」。
- 分两层落到仿真：`Tuning` 管**遥操输入端与运行护栏**（死区、平滑、坐标系、滞回、精确 IK 容差、`tracking`），
  `SimConfig` 管**仿真与运动学**（频率、限幅、home、轴映射、收敛容差、两个 IK 后端的
  求解器参数）。两者的默认值都还是模块常量，逐位不变 —— 配置层是加法，不是行为变更。
- 末端执行器**互斥开关**（`--gripper/--no-gripper`、`--hand/--no-hand`、`--effector <kind>|none/--no-effector`）
  由 `effector_node.resolve_effector_selection()` 统一校验并只在启动时决定 `tcp_offset`
  （`--tcp-offset X Y Z` 优先于设备标定预设 `effector.*_tcp_offset` 与 `tuning.tcp_offset`）；
  `ws_echo_server.py` 本身不持有任何末端驱动连接或 trigger 状态。

## 手柄数据格式

**两个数据源收到的是同一种帧**（桥就是原样透传头显发来的那条 JSON），每帧一条 JSON 文本：

```json
{
  "leftController": {
    "position": {"x": .., "y": .., "z": ..},
    "quaternion": {"x": .., "y": .., "z": .., "w": ..},
    "rotation": {"x": .., "y": .., "z": ..},
    "gripActive": false, "trigger": 0.0, "tracked": true
  },
  "rightController": { "..." },
  "timestamp": 1787641468151,
  "recenter": 0
}
```

- 默认单臂侧装（`robot.side: true`）取 `leftController`，单臂正装（`--upright` / `--no-side`）
  取 `rightController`，双臂模式左右并存；`tracked=false` 时标记追踪缺失并忽略位姿
- `gripActive` 边沿驱动 `start` / `hold`；`aButton` 上升沿触发平滑回零；`trigger` 仅由独立 `scripts/effector_node.py` 消费（7 轴遥操进程完全忽略 `trigger`）
- `rotation`（欧拉角，度）当前未使用——遥操只用 `position` + `quaternion`
- `recenter`：头显重定位计数器。计数器变化的那一帧是不连续点：`TeleopBridge`
  在喂 `update_pose` **之前**对每只臂 `hold`（保持当前位姿）并 `pause`（丢弃
  握持锚点、`_pending_hand` 与 `_last_hand`），然后要求操作者松开再按 grip；
  该帧的位姿跳变绝不会被当成手部位移。没有该字段的旧帧按 0 处理。
- zenoh 帧队列把 `recenter` 也算进控制边沿签名：计数器变化那一帧不会被同状态位姿合并掉。

## 频率

| 环节 | 频率 |
|---|---|
| 手柄位姿推流 | ~72 Hz（客户端） |
| 桥收帧 → zenoh → 本仓（或 `--source ws` 直收） | 客户端驱动；控制循环固定按 `sim.freq`（出厂 60 Hz）独立 `tick` |
| 动作平滑 | 自适应二阶临界阻尼低通（出厂 `tuning.smooth_alpha=0.35`）+ 空间滞回死区 |
| zenoh 帧队列 | 深度 64（`vr_source.DEFAULT_QUEUE_SIZE`）；保留边沿并合并同状态位姿，满载写故障屏障 |

## 遥操语义（`teleop_sim.py` + `pose_target.py`）

- **gripActive 上升沿**：`start`——先验实测反馈，再以手柄/当前 TCP 建立固定握持锚点（不自动 `movej`）
- **gripActive 下降沿**：`pause` / `hold`——撤回追赶、清握持锚点并就地保持
- **A 键上升沿**：显式按 S 曲线余弦插值平滑回 `home`
- **recenter 计数器变化**：保持——丢弃握持锚点与缓存样本，必须重新按 grip 才恢复
- **固定锚点映射**：由 `AnchoredPoseTarget` 从握持锚点计算完整目标位姿（平移经 `translation_remap`，
  旋转按 `tool` / `base_link` 正交矩阵共轭），经过自适应二阶低通与空间滞回死区，不累加逐帧残差
- **IK 与限幅**：`--ik pybullet`（含 `J4 > -18°` 内收重播种脱困）/ `--ik pin` / `--ik exact`，
  之后由 `Arm.tick` 统一施加 `tracking` 中的关节速度/加速度/制动包络约束

## 双臂侧装（dual）

- **模型加载**：直接加载**单个双臂+立柱 URDF**（`dual_litearm_column.urdf`，含立柱
  `column_base_link`），一个 robot_id。`package://` mesh 路径运行时替换为本地绝对路径。
- **关节索引**：双臂 URDF 有 18 个关节（14 可动 + 4 fixed）。pybullet 的
  `calculateInverseKinematics` 只对**可动关节**返回解（跳过 fixed），输入/输出都是
  14 维：`left_Joint1..7` → 0..6，`right_Joint1..7` → 7..13（见 `Arm._ik_index`）。
- **单臂 IK**：对某臂做 IK 时，构造 14 维参数——本臂关节用真实限位+当前 q 作种子，
  **另一臂关节用 `lo=up=当前值` 锁死**（`jointRanges=0`），使求解器只在本臂关节上收敛。
  否则 restPoses 只作用到前 7 关节（左臂），右臂 IK 无法收敛。
- **挂载位姿**：左臂 `pos=(0,+0.055,0)` rpy=(−90°,0,0)（单臂侧装姿态，base 绕 X 轴 −90°）；
  右臂 `pos=(0,-0.055,0)` rpy=(−90°,0,180°)（= 左臂绕立柱竖轴 Z 转 180°，背靠背镜像）。
  home 构型相应把 J1 偏 ∓90°（左 −π/2、右 +π/2），使两臂末端初始世界位姿与改前一致。
- **对称协作**：左右臂轴映射符号相反（见 `SIDE_CONFIG`）——同一手柄动作在两臂产生
  镜像末端运动（双手同时前推 → 两臂同时向外）

## 双臂正装（upright）

`--dual --upright`：两只**独立竖直臂、无立柱**（不是柱子上两臂侧伸）。

- **模型**：`models/dual_litearm_column_description/urdf/dual_litearm_upright.urdf`（xacro 源
  `dual_litearm_upright.xacro`）。与侧装**同包**（复用同一 `litearm_macro.xacro` 与
  `meshes/`），root 是一个无 visual 的轻量共同 link `world`，两臂以 `rpy=0 0 0`
  **正装**挂在其下、沿 ±y 分开 0.25m。
- **镜像**：右臂 mount `rpy="0 0 3.1416"`（绕竖直轴转 180°，与侧装的 Rz(180) 同源），
  home = `SINGLE_Q_HOME * MIRROR_SIGNS`（其中 `J5=0.0`），与左臂构成精确镜像。
- **home/映射**：复用**单臂正装基准**——两臂均用 `CTRL_AXIS_REMAP`
  （`Rz(-90°) @ diag(1,-1,-1)`，补偿 `SINGLE_Q_HOME` 中 `J5` 由 `-1.57` 改为 `0.0` 的
  工具系 `+90°` 偏转并吸收原 `[1,-1,-1]` 符号）+ `CTRL_TRANSLATION_REMAP` +
  `ROTATION_AXIS_SIGNS = [1,1,1]`（见 `UPRIGHT_CONFIG`），不复用 `SIDE_CONFIG`（那是水平侧装基准，
  末端朝向差 90°）。
  ⚠ 右臂镜像映射（`home_right = SINGLE_Q_HOME * MIRROR_SIGNS`，`J5=0.0`，基座
  `rpy="0 0 3.1416"`）尚未上真机标定；若手感不对，可单独调整 `upright_rotation_signs_right`
  而不影响单臂正装。
- **代码路径**：与 `dual` 完全同构（单 body、14 关节、`left_`/`right_` 前缀、
  `ik_index` 0..6 / 7..13）——`LiteArmTeleopSim.__init__` 里按 `upright` 只换
  URDF 路径、映射配置与 home 三项。

## 坐标系与映射（关键！）

- **WebXR 空间**：右手系，X 右 Y 上 Z 后（-Z 前）
- **机械臂基座系**：右手系，Z 上；初始位姿下臂在 xz 平面内，末端 Z 轴≈-x
- **VR↔基座对应**（实测调定，正装见 `CTRL_*` / `UPRIGHT_CONFIG`，侧装见 `SIDE_CONFIG`）：
  - `axis_remap`（正装） / `dual_axis_remap`（侧装）：旋转映射（`tool` 语义
    `tgt_R = tcp_R0 @ M @ rel_R @ M.T`，`M = diag(rotation_signs) @ axis_remap.T`）。
    正装取 `[[0,-1,0],[-1,0,0],[0,0,-1]]` + `[1,1,1]` 补偿 `J5=0.0`；侧装 `q_home` 原先即
    `J5=0.0`，独立保持 `DUAL_AXIS_REMAP = I_3` 与原符号不变。
  - `translation_remap`：平移映射（实测反解定标：手柄右移→画面右 +x、
    前推→画面深处 +y、上移→上 +z）
  - `rotation_signs`：逐轴旋转符号（rel_rotvec 分量 0/1/2 = 末端局部 X/Y/Z）：
    正装已将 `[1,-1,-1]` 并入 `CTRL_AXIS_REMAP`，此处为 `[1,1,1]`；侧装左/右臂保持
    `[1,-1,-1]` / `[-1,1,-1]`（俯仰 Y 与摆腕 Z 翻转或滚转 X/摆腕 Z 取反）。
  - **左右差异**：侧装右臂 `rotation_signs` 的「滚转/摆腕」取反、「俯仰」保持（对称协作）；
    联调若方向不对，侧装调 `SIDE_CONFIG`，正装双臂调 `upright_rotation_signs_right`。

## pybullet 实现要点

- **模型**：`models/litearm_description/`（单臂正装 / 单臂侧装）与
  `models/dual_litearm_column_description/`（双臂侧装立柱 / 双臂正装无立柱）
  URDF 直接 `loadURDF(useFixedBase=True)`，7 关节限位取自 URDF（几何唯一真源）；
  mesh 分两套——`meshes/`（高精度，RViz 用）、`meshes_lowpoly/`（降采样，pybullet 渲染用）
- **FK 帧陷阱**：`getLinkState` 的 `[0][1]` 是质心帧（COM），`[4][5]` 才是 URDF link
  原点帧（与旧 pylitearm 的 ee_frame_link 帧同构，差 5cm+ 不可混用）
- **IK**：DLS 求解器，`lowerLimits/upperLimits` 钳制、`restPoses=当前 q` +
  `jointDamping=0.01` 拉 null space；home 处 sigma_min=0.142 与旧 pinocchio 口径一致
- **显示**：RViz2（RobotModel + TF，`/joint_states`）；无 ROS2 时降级 pybullet DIRECT（无窗口）
