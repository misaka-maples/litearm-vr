[English](user-guide.md) | 简体中文

# 使用手册

## 可选项都在这一个文件里：`config/teleop.yaml`

全部可调项（含单位、取值范围与说明）都在 `config/teleop.yaml`，包括频率、限幅、
初始构型、轴映射标定值、IK 求解器参数、死区手感、真机地址、灵巧手/夹爪参数。
启动脚本与服务端都读它。

优先级：**命令行 > 配置文件 > 代码出厂常量**。所以：

```bash
cp config/teleop.yaml config/my_arm.yaml   # 改这一份，别动出厂的那份
./launch/run_teleop_webxr.py --config config/my_arm.yaml
./launch/run_teleop_webxr.py --port 9000   # 临时覆盖单项，不改文件
```

- 布尔项都支持 `--x / --no-x`（如 `--dual` / `--no-dual`），配置文件里写了 `true`
  也能从命令行关掉。
- **标着「标定值」的段落**（`mapping`、夹爪行程、各末端标定的 `effector.*_tcp_offset` / `tuning.tcp_offset`）是对着真机量出来的，没有重新标定别改 —— 改了不报错，只会让手和臂的对应
  关系错掉。
- 配置文件里删掉某个键不会报错，该键退回代码里的出厂常量。

## 每次使用流程（中间层 zenoh 手柄遥操）

1. **启动桥**（电脑）：`litearm-vr-bridge`（收头显的 8765，转发到 zenoh
   `litearm/v4/{arm}/vr_frame`）。本仓默认就从这条话题取帧。
2. **启动服务端**（电脑）：
   ```bash
   ./launch/run_teleop_webxr.py              # 裸臂（zenoh + pybullet）
   ./launch/run_teleop_webxr.py --gripper    # + 独立 effector_node.py 与夹爪 tcp_offset 预设
   ./launch/run_teleop_webxr.py --hand       # + 独立 effector_node.py 与灵巧手 tcp_offset 预设
   ```
   电脑弹出 pybullet 3D 窗口（鼠标拖拽旋转/滚轮缩放），机械臂保持初始位姿；
   终端打印 `数据源: 中间层 zenoh 订阅 litearm/v4/armA/vr_frame（…）`。
   没接桥、想让头显直连本机时改用 `--source ws`（此时头显连 `ws://<电脑IP>:8765/`）。

3. **连接头显客户端**：
   - Quest 客户端连接 `ws://<电脑IP>:8765/`（桥的在听地址，IP 与电脑同一 Wi-Fi 下）
   - 手柄数据开始发送（每帧 JSON，含 leftController/rightController）
   - 收到第一帧时终端会打一行 `[诊断] 首帧原始数据: …` —— 看到它才说明帧真的到了

3. **遥操**：
   | 操作 | 功能 |
   |---|---|
   | 主操作手柄 gripActive 按下（默认单臂侧装用左手；`--upright` / `--no-side` 正装用右手） | 启动 / 锚定（`start`） |
   | 主操作手柄 gripActive 松开 | 暂停（`hold`） |
   | 手柄移动 / 旋转 | 在固定锚点下持续追踪 |
   | 主操作手柄 A 键按下 | 显式平滑回零（回到 `home`） |
   | 双手松开 grip，长按左手菜单键（或同时长按两个摇杆键）1.2 秒 | 重定位：把跟踪坐标系转到当前朝向 |
   | 松开再按 gripActive | 在新坐标系里重新锚定并恢复跟随 |
   | 扳机 | 独立 `effector_node.py` 消费（需互斥开关 `--gripper` / `--hand` / `--effector <kind>`；臂 IK 完全忽略扳机） |

## 转身后重定位

手柄→机械臂的映射固定在建连时头显建立的跟踪坐标系上。如果开始遥操后转身面向显示器，
「向前推手」在跟踪坐标系里已经不再是同一个方向，机械臂就会按错误的身体相对方向响应。
**不要重启客户端，也不要重标定 `mapping.*`**，用重定位：

1. 双手都松开 grip。
2. 长按**左手菜单键** 1.2 秒；如果菜单键被头显系统截走，就**同时长按两个摇杆键** 1.2 秒。
   头显必须在跟踪状态，且不要抬头/低头到接近正上/正下。
3. 两个手柄短促振动，头显面板显示重定位状态。头显把跟踪空间转到当前朝向，并把帧里的
   `recenter` 计数器 +1。
4. 松开再按 gripActive。机械臂会在坐标系跳变期间保持原位，靠新的握持重新锚定；
   跳变绝不会被当成手部位移。

终端会打印 `[遥操] 收到重定位 #N：已丢弃握持锚点，等待重新握持`；桥/Studio 的链路卡
在重新按 grip 之前显示重新握持提示。单/双臂、正装/侧装现有的映射组都不用改。

## 场景可视化（pybullet 窗口）

- 机械臂本体（URDF STL 渲染）
- 灰色视觉地面（仅显示，无碰撞）

## 常见问题速查

| 现象 | 处理 |
|---|---|
| 连不上 ws | 检查 IP、电脑/头显同网段、**桥**在跑、端口 8765（`--source ws` 时才是本仓在听） |
| 服务端在跑但一条帧都收不到 | ① 桥起了吗（默认数据源是中间层）；② `--arm-id` 与桥的 `ZENOH_ARM_ID` 是否一致（**不一致不报错，只是收不到**）；③ `--zenoh-connect` 是否指向桥的监听端点（默认 `tcp/127.0.0.1:7447`）；④ 看终端有没有 `[诊断] 首帧原始数据`。退一步：`--source ws` 让头显直连本机，先确认头显自己在发 |
| 机械臂不动 | 确认握下的是生效那一侧的手柄 gripActive（默认侧装为左，正装 `--upright` 为右）；手柄需处于头显追踪视野内 |
| 机械臂暂停保持或触及极限 | 松开 gripActive 暂停 → 手柄回中立位 → 重新按下 gripActive 重新锚定；查看终端 `[保持]` 提示 |
| 转身面向显示器后，前后左右的手感方向不对 | 做重定位手势（双手松开 grip，长按左手菜单键或两个摇杆键 1.2 秒），再重新按 grip。不要重标定 `mapping.*` |
| `--ik exact` 快速大幅挥动时跟得偏慢 | 连续受限回落设计语义：所需速度超出速度盒（`exact_ik.max_joint_vel` 与行程限制）时自动切换为 `bounded_task_velocity` 受限阻尼跟随，不再直接锁停 |
| 运动方向/镜像不对 | 调 `config/teleop.yaml` 的 `mapping` 段（`axis_remap`/`translation_remap`/`rotation_signs`/`dual_*`），改完重跑（见 architecture.md） |
| 改了 `config/teleop.yaml` 没生效 | ① 看启动时打的 `[配置] <路径>` 是不是你改的那份（`--config` 换文件）；② 同一项在命令行上也给了 —— **命令行赢**；③ 键名写错/缩进错了会退回出厂常量且不报错，跑 `make test-config` 会帮你查出来 |
| 换网络后连不上 | 重跑 run_teleop_webxr.py（自动更新 IP）→ 客户端重新连接 |
