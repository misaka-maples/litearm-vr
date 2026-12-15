[English](gripper-sdk-compat.md) | 简体中文

# 夹爪 SDK 的版本切换与兼容层（`vendor/litegrip` + `litegrip_compat.py`）

本文说明 `litearm-vr-follow` 如何换用 litegrip-python 的新分支，以及为什么控制环
（`gripper_server.py`）不需要跟着改。写给维护夹爪服务的人。

## 结论

- 随包携带的 SDK 换成了 litegrip-python 的 `test/device-validation-20261125`
  分支（commit `e206ea6`），逐字节放在 `vendor/litegrip`，来源与树哈希记录在
  该目录的 `VENDORED.md`。
- 新版删掉了控制环依赖的三样 1.x 入口。补回它们的是
  `litegrip_compat.py` —— **SDK 一个字节都没有改**，换 SDK 版本只动这一层。
- `gripper_server.py` 只 `from litegrip_compat import ...`，不再直接
  `import litegrip`，也不 `import litegrip.teleop`。

## 为什么要这一层

控制环是按 litegrip-python **1.x** 的公开入口写的。新分支在 `4a28a4f` 把遥操整块
（`teleop.py` / `zenoh_link.py` / `trajectory.py`）删掉，重构时又收了几样：

| 1.x 入口（控制环在用） | 新 SDK | 兼容层的做法 |
| --- | --- | --- |
| `LiteGrip.send_mit_frame(q, kp, kd, dq=0, tau=0)` | 改名为私有 `_send_mit_frame` | 同名方法转发到私有入口（老 SDK 上也兼容） |
| `LiteGrip.poll(timeout_s=0) -> bool` | 只在 CAN 层：`LiteGrip._can.poll(...)` | 有 `poll` 就转发，没有就落到 `_can.poll` |
| `litegrip.teleop.rad_to_openness(rad, cfg)` | 随 `teleop.py` 删除 | 逐字保留 v1.3.1 的实现（`travel_mm` / `_clamp01` 一并带上） |
| `LiteGrip(mst_id=None)` | `mst_id` 必须是 `int` | `None` 时不传该关键字，用 SDK 默认值 |
| 其余（`config` / `connect` / `enable` / `get_state` / `load_calibration` / `open` / `close` / `disconnect` …） | 仍在 | `__getattr__` 原样转发，不做二次封装 |

只补「入口形状」，不碰帧格式、标定换算和电机协议 —— 那些仍然只属于 SDK。

## 加载优先级

`litegrip_compat.sdk_source_dir()` 按顺序找：

1. `LITEGRIP_SDK` 指向的目录（必须含 `litegrip/__init__.py`，坏路径视为无效）；
2. 随包的 `vendor/`；
3. 都没有时，用解释器里已安装的 `litegrip`。

找到源码目录后会**插到 `sys.path` 最前面**，压过 site-packages 里可能存在的旧版。
桥的安装包通过 `LITEGRIP_SDK` 指向 `sdk/litegrip-python/src`，与
`packaging/sdk-pins.env` 的 pin 一致。

`run_gripper_server.sh` 的探测顺序与上面一致；探不到会指名报错并打印候选路径，
不再出现「进程秒退、下游只看到 Connection refused」。

## 不做什么

- **不手改 `vendor/litegrip` 里的任何文件。** 改了下次 re-vendor 会整目录覆盖，
  而且 `test_litegrip_compat.py` 的树哈希会失败。要改就提给上游再 re-vendor。
- **不把遥操塞回 SDK。** 遥操引擎在遥操仓（`litearm-teleop-isomorphic`）自己的
  中间层里；本仓只需要「读一帧、发一帧」。
- **不在控制环里 import `litegrip`。** 版本差异只允许出现在兼容层。

## 换到新 SDK 的步骤

1. 按 `vendor/litegrip/VENDORED.md` 的 re-vendor 步骤整目录替换（用
   `git archive <sha> src/litegrip`，不要拷正在检出的工作树）。
2. 更新 `VENDORED.md` 的 commit、日期与树哈希；同步 `packaging/sdk-pins.env`
   的 `LITEGRIP_PYTHON_REF`。
3. `python3 test_litegrip_compat.py`：树哈希、干净解释器导入、1.x 入口补回、
   `rad_to_openness` 正反装换算。
4. `bash scripts/ci.sh follow`：控制环、状态消息、实测状态一起过。
5. 读一遍 `git log --oneline <旧 sha>..<新 sha>`，再决定兼容层要不要加新入口。
