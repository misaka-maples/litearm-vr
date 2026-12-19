#!/usr/bin/env bash
# litearm-vr-bridge 一键启动。
#
#   ./scripts/up.sh                  # 预检 → 起桥 → 拉链路（见下面的"真机分档"）
#   ./scripts/up.sh --link           # 显式接上真机链路（拉起 follow_server + teleop）
#   ./scripts/up.sh --link --record  # 拉起链路并自动录制会话五路关节遥测 JSONL
#   ./scripts/up.sh --no-link        # 只起桥，不碰上游
#   ./scripts/up.sh --status         # 看一眼链路现状
#   ./scripts/up.sh --stop           # 停桥（走它自己的"先 latch 再收子进程"流程）
#
# 真机分档（重要）：生成的 teleop 命令里带 `--real` 时，本脚本**不会**自动拉起上游 ——
# 那一步要人明确敲 `--link`（非交互环境还要 `--yes`）。仿真（不带 --real）才一键到底。
# 理由见 README：一条命令把"监控垫片"和"真机控制栈上电"耦合成一个动作，不合适。
set -euo pipefail

CALLER_PWD="$(pwd)"
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

LOG_DIR="${LOG_DIR:-$ROOT/logs}"
PIDFILE="$LOG_DIR/bridge.pid"
BOOT_LOG="$LOG_DIR/bridge.out"

ENV_FILE=""
USE_VENV=1
DO_CHECK=1
USE_SERVICE=auto
LINK=auto          # auto | yes | no
ASSUME_YES=0
RECORD=0
RECORD_DIR=""
ACTION=up          # up | stop | status | check
PY=""
EFF_GRIPPER=""     # "" | "1" | "0"
EFF_HAND=""        # "" | "1" | "0"
EFF_KIND=""        # "" | "none" | "gripper" | "hand" | <name>
EFF_DRIVER=""
EFF_REMOTE=""
EFF_GRIPPER_REMOTE=""
EFF_HAND_REMOTE=""
TCP_OFFSET=""

die() { echo "错误：$*" >&2; exit 1; }
note() { echo "[$1] ${*:2}"; }

usage() {
  sed -n '2,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  cat <<'EOF'

选项：
  --env FILE     指定 env 文件（默认依次找 ./bridge.env、/etc/litearm-vr-bridge.env、
                 ~/.config/litearm-vr-bridge/env）
  --link         接上真机链路：发 teleop.start，按配置拉起 follow_server + teleop (+ effector)
  --no-link      只起桥，不发 teleop.start
  --yes, -y      真机确认不问（非交互环境必须给）
  --gripper      启用独立夹爪控制节点并选择夹爪标定 tcp_offset（与 --hand 互斥）
  --no-gripper   禁用夹爪（与 --no-hand 组合可回到裸臂）
  --hand         启用独立灵巧手控制节点并选择灵巧手标定 tcp_offset（与 --gripper 互斥）
  --no-hand      禁用灵巧手
  --effector KIND
                 指定独立末端设备预设：none | gripper | hand | 自定义 profile 名
  --no-effector  裸臂模式（不启末端节点，恢复 tuning.tcp_offset）
  --effector-driver DRIVER
                 自定义末端驱动：gripper | hand | command | module_or_path.py:ClassName
  --effector-remote TARGET
                 自定义末端服务 host:port 或 command 驱动命令模板
  --gripper-remote HOST:PORT
                 夹爪服务地址（默认 <follow_host>:9003）
  --hand-remote HOST:PORT
                 灵巧手服务地址（默认 <follow_host>:9004）
  --tcp-offset X Y Z
                 手动覆盖 3D 法兰系 TCP 偏置（米，包含 0 0 0；优先级高于设备标定）
  --record       自动录制本次会话的五路关节遥测到时间戳 JSONL（默认落 logs/）
  --record-dir DIR
                 指定遥测 JSONL 输出目录（隐含开启 --record）
  --no-service   不用 systemd，就在本机后台起一个（日志与 pid 落在 logs/）
  --no-venv      不用 .venv，用系统 python3
  --no-check     跳过 --doctor 预检
  --check-only   只跑 --doctor 预检后退出（不起桥）
  --stop         停桥（若在录制，同时刷盘并收掉录制进程）
  --status       打印一帧链路快照
EOF
}

resolve_record_dir() {
  local raw="$1"
  [ -n "$raw" ] || die "--record-dir 需要目录路径"
  case "$raw" in
    "~")   printf '%s\n' "$HOME" ;;
    "~/"*) printf '%s\n' "$HOME/${raw#~/}" ;;
    /*)    printf '%s\n' "$raw" ;;
    *)     printf '%s\n' "$CALLER_PWD/$raw" ;;
  esac
}

while [ $# -gt 0 ]; do
  case "$1" in
    --env)             [ $# -ge 2 ] || die "--env 需要文件路径"; ENV_FILE="$2"; shift 2 ;;
    --link)            LINK=yes; shift ;;
    --no-link)         LINK=no; shift ;;
    --yes|-y)          ASSUME_YES=1; shift ;;
    --gripper)         EFF_GRIPPER=1; shift ;;
    --no-gripper)      EFF_GRIPPER=0; shift ;;
    --hand)            EFF_HAND=1; shift ;;
    --no-hand)         EFF_HAND=0; shift ;;
    --effector)        [ $# -ge 2 ] || die "--effector 需要设备名或 none"; EFF_KIND="$2"; shift 2 ;;
    --effector=*)      EFF_KIND="${1#*=}"; shift ;;
    --no-effector)     EFF_KIND=none; shift ;;
    --effector-driver) [ $# -ge 2 ] || die "--effector-driver 需要驱动名或插件路径"; EFF_DRIVER="$2"; shift 2 ;;
    --effector-driver=*) EFF_DRIVER="${1#*=}"; shift ;;
    --effector-remote) [ $# -ge 2 ] || die "--effector-remote 需要地址或命令模板"; EFF_REMOTE="$2"; shift 2 ;;
    --effector-remote=*) EFF_REMOTE="${1#*=}"; shift ;;
    --gripper-remote)  [ $# -ge 2 ] || die "--gripper-remote 需要 HOST:PORT"; EFF_GRIPPER_REMOTE="$2"; shift 2 ;;
    --gripper-remote=*) EFF_GRIPPER_REMOTE="${1#*=}"; shift ;;
    --hand-remote)     [ $# -ge 2 ] || die "--hand-remote 需要 HOST:PORT"; EFF_HAND_REMOTE="$2"; shift 2 ;;
    --hand-remote=*)   EFF_HAND_REMOTE="${1#*=}"; shift ;;
    --tcp-offset)      [ $# -ge 4 ] || die "--tcp-offset 需要三个数值 X Y Z"; TCP_OFFSET="$2 $3 $4"; shift 4 ;;
    --record)          RECORD=1; shift ;;
    --record-dir)      [ $# -ge 2 ] || die "--record-dir 需要目录路径"; RECORD=1; RECORD_DIR="$(resolve_record_dir "$2")"; shift 2 ;;
    --record-dir=*)    RECORD=1; RECORD_DIR="$(resolve_record_dir "${1#*=}")"; shift ;;
    --no-service)      USE_SERVICE=no; shift ;;
    --no-venv)         USE_VENV=0; shift ;;
    --no-check)        DO_CHECK=0; shift ;;
    --check-only)      ACTION=check; shift ;;
    --stop)            ACTION=stop; shift ;;
    --status)          ACTION=status; shift ;;
    -h|--help)         usage; exit 0 ;;
    *)                 die "未知参数：$1（-h 看用法）" ;;
  esac
done

# 校验末端执行器参数互斥（一次只能启用一种设备）
eff_pos=()
[ "$EFF_GRIPPER" = "1" ] && eff_pos+=("gripper")
[ "$EFF_HAND" = "1" ] && eff_pos+=("hand")
if [ -n "$EFF_KIND" ] && [ "$EFF_KIND" != "none" ]; then
  case " ${eff_pos[*]:-} " in
    *" $EFF_KIND "*) ;;
    *) eff_pos+=("$EFF_KIND") ;;
  esac
fi
if [ "${#eff_pos[@]}" -gt 1 ]; then
  die "参数冲突：同时指定了 ${eff_pos[*]}（一次只能启用一种末端执行器）"
fi
if [ "$EFF_KIND" = "none" ] && [ "${#eff_pos[@]}" -gt 0 ]; then
  die "参数冲突：--no-effector/--effector none 不能与 ${eff_pos[*]} 同时使用"
fi
if [ "$EFF_KIND" = "gripper" ] && [ "$EFF_GRIPPER" = "0" ]; then
  die "参数冲突：--effector gripper 与 --no-gripper 不能同时使用"
fi
if [ "$EFF_KIND" = "hand" ] && [ "$EFF_HAND" = "0" ]; then
  die "参数冲突：--effector hand 与 --no-hand 不能同时使用"
fi

# --check-only 要求"跑预检后退出"，--no-check 要求"跳过预检" —— 两者叠加
# 会什么都不检查就返回 0，脚本里看着"预检通过"其实什么都没跑，所以直接拒。
if [ "$ACTION" = check ] && [ "$DO_CHECK" = 0 ]; then
  die "--check-only 与 --no-check 互相矛盾：前者要跑预检，后者跳过预检。只保留一个。"
fi

# ── 配置 ────────────────────────────────────────────────────────────────────

load_env() {
  local file="$ENV_FILE" candidate
  if [ -z "$file" ]; then
    for candidate in "$ROOT/bridge.env" /etc/litearm-vr-bridge.env \
                     "$HOME/.config/litearm-vr-bridge/env"; do
      if [ -f "$candidate" ]; then file="$candidate"; break; fi
    done
  fi
  if [ -z "$file" ]; then
    note 配置 "没有 env 文件，用默认值（现场部署请跑 ./scripts/install.sh 生成一份）"
    return
  fi
  [ -f "$file" ] || die "env 文件不存在：$file"
  note 配置 "加载 $file"
  parse_env "$file"
}

# 按 systemd EnvironmentFile 的语义读 KEY=VALUE：一行一个、整行注释、
# 值可加引号、**不执行任何东西**。
#
# 不能用 `.` source：那样 `FOLLOW_SERVER_CMD=python3 /path/x.py --port 9001` 里的
# 空格会被当成命令分隔，而且文件里出现 $(...) 就会被执行 —— 同一个文件 systemd 也读，
# 两边必须是一套语义（systemd 不支持行尾注释，所以示例里注释都单独占行）。
parse_env() {
  local file="$1" line key value
  while IFS= read -r line || [ -n "$line" ]; do
    line="${line#"${line%%[![:space:]]*}"}"           # 去左空白
    case "$line" in ''|'#'*) continue ;; esac
    case "$line" in *=*) ;; *) continue ;; esac
    key="${line%%=*}"
    value="${line#*=}"
    key="${key%"${key##*[![:space:]]}"}"              # 去右空白
    case "$key" in *[!A-Za-z0-9_]*) note 警告 "跳过不规范的行：$key"; continue ;; esac
    value="${value%$'\r'}"                            # 容忍 CRLF
    case "$value" in
      \"*\") value="${value#\"}"; value="${value%\"}" ;;
      \'*\') value="${value#\'}"; value="${value%\'}" ;;
    esac
    export "$key=$value"
  done < "$file"
}

pick_python() {
  if [ "$USE_VENV" = 1 ]; then
    if [ ! -x "$ROOT/.venv/bin/python" ]; then
      note 准备 "创建虚拟环境 .venv（首次会慢一点）"
      if python3 -m venv "$ROOT/.venv" >/dev/null 2>&1; then
        "$ROOT/.venv/bin/pip" install -q -e "$ROOT" >/dev/null 2>&1 \
          || "$ROOT/.venv/bin/pip" install -q "websockets>=13" "eclipse-zenoh>=1.0" >/dev/null 2>&1 \
          || true
      fi
    fi
    if [ -x "$ROOT/.venv/bin/python" ]; then PY="$ROOT/.venv/bin/python"; return; fi
    note 准备 "venv 建不起来，回落到系统 python3"
  fi
  PY="$(command -v python3)" || die "找不到 python3"
  "$PY" -c 'import websockets, zenoh' >/dev/null 2>&1 \
    || die '当前 python3 缺依赖：python3 -m pip install --user "websockets>=13" "eclipse-zenoh>=1.0"（或去掉 --no-venv）'
}

load_env
# 应用命令行末端开关（覆盖 env 文件里的旧设置）
if [ "${#eff_pos[@]}" -eq 1 ]; then
  chosen="${eff_pos[0]}"
  export EFFECTOR_KIND="$chosen"
  if [ "$chosen" = "gripper" ]; then
    export TELEOP_GRIPPER=1 TELEOP_HAND=0
  elif [ "$chosen" = "hand" ]; then
    export TELEOP_GRIPPER=0 TELEOP_HAND=1
  else
    export TELEOP_GRIPPER=0 TELEOP_HAND=0
  fi
elif [ "$EFF_KIND" = "none" ]; then
  export EFFECTOR_KIND=none TELEOP_GRIPPER=0 TELEOP_HAND=0
elif [ "$EFF_GRIPPER" = "0" ] && [ "$EFF_HAND" = "0" ]; then
  export EFFECTOR_KIND=none TELEOP_GRIPPER=0 TELEOP_HAND=0
else
  if [ "$EFF_GRIPPER" = "0" ]; then
    export TELEOP_GRIPPER=0
    [ "${EFFECTOR_KIND:-}" = "gripper" ] && export EFFECTOR_KIND=none
  fi
  if [ "$EFF_HAND" = "0" ]; then
    export TELEOP_HAND=0
    [ "${EFFECTOR_KIND:-}" = "hand" ] && export EFFECTOR_KIND=none
  fi
fi
[ -n "$EFF_DRIVER" ] && export EFFECTOR_DRIVER="$EFF_DRIVER"
[ -n "$EFF_REMOTE" ] && export EFFECTOR_REMOTE="$EFF_REMOTE"
[ -n "$EFF_GRIPPER_REMOTE" ] && export TELEOP_GRIPPER_REMOTE="$EFF_GRIPPER_REMOTE"
[ -n "$EFF_HAND_REMOTE" ] && export TELEOP_HAND_REMOTE="$EFF_HAND_REMOTE"
[ -n "$TCP_OFFSET" ] && export TELEOP_TCP_OFFSET="$TCP_OFFSET"

if [ "$RECORD" = 1 ]; then
  export BRIDGE_RECORD=1
  if [ -n "$RECORD_DIR" ]; then
    export BRIDGE_RECORD_DIR="$RECORD_DIR"
  elif [ -z "${BRIDGE_RECORD_DIR:-}${TELEMETRY_RECORD_DIR:-}" ]; then
    export BRIDGE_RECORD_DIR="${PROCESS_LOG_DIR:-$LOG_DIR}"
  fi
fi
pick_python
# venv 里装了包就不用 PYTHONPATH；不然按 DEPLOY.md 的老办法指到 src/
if ! "$PY" -c 'import litearm_vr_bridge' >/dev/null 2>&1; then
  export PYTHONPATH="$ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
fi

bridge() { "$PY" -m litearm_vr_bridge "$@"; }
# 判活走 `/healthz`（头显那个口上的只读 HTTP）而不是 `--ctl status`：后者要连 zenoh，
# 而"zenoh 挂了"恰好是我们最需要还能判活的时候。zenoh 的实情由 `--ctl status` 与
# `/healthz` 的 `zenoh` 段回答。
bridge_alive() {
  "$PY" - "${BRIDGE_PORT:-8765}" <<'EOF' >/dev/null 2>&1
import sys, urllib.request
try:
    with urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[1]}/healthz", timeout=1.0) as r:
        sys.exit(0 if r.status == 200 else 1)
except Exception:
    sys.exit(1)
EOF
}

active_recording_path() {
  "$PY" - "${BRIDGE_PORT:-8765}" <<'EOF' 2>/dev/null || true
import json, sys, urllib.request
try:
    with urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[1]}/healthz", timeout=1.0) as r:
        data = json.loads(r.read().decode("utf-8", "replace"))
    rec = data.get("recording") or {}
    if rec.get("active") and rec.get("path"):
        print(rec["path"])
except Exception:
    pass
EOF
}

if [ "$ACTION" = status ]; then
  bridge --ctl status
  exit $?
fi

# ── 停 ──────────────────────────────────────────────────────────────────────

service_kind() {
  if [ -f "$HOME/.config/systemd/user/litearm-vr-bridge.service" ]; then
    echo user
  elif [ -f /etc/systemd/system/litearm-vr-bridge.service ]; then
    echo system
  else
    echo none
  fi
}

stop_local() {
  [ -f "$PIDFILE" ] || return 1
  local pid i=0
  pid="$(cat "$PIDFILE" 2>/dev/null || true)"
  rm -f "$PIDFILE"
  [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null || return 1

  note 桥 "停止本地实例 pid=$pid（它会先 latch 就地持位，再收掉子进程）"
  kill -TERM "$pid" 2>/dev/null || true
  while kill -0 "$pid" 2>/dev/null && [ "$i" -lt 50 ]; do sleep 0.2; i=$((i + 1)); done
  if kill -0 "$pid" 2>/dev/null; then
    note 警告 "10 秒还没退出，SIGKILL"
    kill -KILL "$pid" 2>/dev/null || true
  fi
  return 0
}

if [ "$ACTION" = stop ]; then
  rec_path="$(active_recording_path)"
  stopped=0
  case "$(service_kind)" in
    user)
      if systemctl --user stop litearm-vr-bridge; then
        stopped=1
        note 桥 "已停止（用户级 systemd）"
      else
        note 警告 "停用户级服务失败：systemctl --user status litearm-vr-bridge"
      fi ;;
    system)
      if systemctl stop litearm-vr-bridge 2>/dev/null; then
        stopped=1
        note 桥 "已停止（系统 systemd）"
      elif [ "$(id -u)" != 0 ]; then
        note 警告 "停系统服务需要权限：sudo systemctl stop litearm-vr-bridge"
      fi ;;
  esac
  if stop_local; then stopped=1; fi
  if [ "$stopped" = 0 ]; then
    note 桥 "没有找到在跑的桥"
  elif [ -n "$rec_path" ]; then
    note 录制 "关节遥测已保存：$rec_path"
  fi
  exit 0
fi

# ── 预检 ────────────────────────────────────────────────────────────────────

if [ "$DO_CHECK" = 1 ]; then
  if ! bridge --doctor; then
    die "预检有 FAIL，先修好再启动（或者 --no-check 跳过，但你知道自己在做什么）"
  fi
fi

if [ "$ACTION" = check ]; then
  note 预检 "完成（--check-only），未启动桥"
  exit 0
fi

# ── 起桥 ────────────────────────────────────────────────────────────────────

start_local() {
  mkdir -p "$LOG_DIR"
  if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
    note 桥 "本地实例已在运行（pid $(cat "$PIDFILE")）"
    return
  fi
  note 桥 "本机后台启动，日志：$BOOT_LOG"
  nohup "$PY" -m litearm_vr_bridge >>"$BOOT_LOG" 2>&1 </dev/null &
  echo $! >"$PIDFILE"
}

wait_bridge() {
  local i=0
  while [ "$i" -lt 50 ]; do
    bridge_alive && return 0
    sleep 0.2
    i=$((i + 1))
  done
  return 1
}

if bridge_alive; then
  note 桥 "已在运行"
else
  kind="$(service_kind)"
  if [ "$USE_SERVICE" = no ]; then kind=none; fi
  case "$kind" in
    user)
      systemctl --user start litearm-vr-bridge || die "用户级服务起不来：systemctl --user status litearm-vr-bridge"
      note 桥 "已启动（用户级 systemd）" ;;
    system)
      if [ "$(id -u)" = 0 ]; then
        systemctl start litearm-vr-bridge || die "系统服务起不来：systemctl status litearm-vr-bridge"
      elif ! systemctl start litearm-vr-bridge 2>/dev/null; then
        die "起不了系统服务（需要 root）。二选一：
       sudo systemctl start litearm-vr-bridge
       ./scripts/up.sh --no-service        # 本机后台起一个"
      fi
      note 桥 "已启动（系统 systemd）" ;;
    none)
      start_local ;;
  esac

  wait_bridge || die "桥起来了但没响应，看 $BOOT_LOG（或 journalctl -u litearm-vr-bridge）"
  note 桥 "就绪"
fi

# ── 拉链路 ──────────────────────────────────────────────────────────────────

# 桥的 zenoh 监听端口：从 ZENOH_LISTEN_ENDPOINTS（tcp/host:port）里取最后一段
zenoh_port() {
  local ep="${ZENOH_LISTEN_ENDPOINTS:-tcp/0.0.0.0:7447}"
  echo "${ep##*:}"
}

lan_ip() {
  "$PY" - <<'PY' 2>/dev/null || true
import socket
try:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.5)
    sock.connect(("8.8.8.8", 80))
    print(sock.getsockname()[0])
except OSError:
    pass
PY
}

teleop_is_real() {
  # 桥自己算好的：teleop 是不是接真机（REAL=1，或自定义命令里带 --real）
  bridge --print-config 2>/dev/null | "$PY" -c '
import json, sys
try:
    cfg = json.load(sys.stdin)
except ValueError:
    cfg = {}
print("1" if cfg.get("real_arm") else "0")
'
}

confirm_real() {
  [ "$ASSUME_YES" = 1 ] && return 0
  echo
  echo "  ⚠  即将拉起 teleop 并接真机（--real）：按住 grip 将以当前关节姿态锚定并驱动真机（A 键回零）。"
  echo "     确认：机械臂已上电、工作区无人、急停在手。"
  if [ -t 0 ]; then
    printf "     继续？[y/N] "
    read -r answer
    case "$answer" in
      y|Y|yes|YES) return 0 ;;
      *) echo "     已取消（桥还在跑，随时可以再敲 --link）。"; return 1 ;;
    esac
  fi
  die "非交互环境接真机必须显式确认：加 --yes"
}

real_arm=0
[ "$(teleop_is_real)" = 1 ] && real_arm=1

record_hint=""
if [ "$RECORD" = 1 ]; then
  record_hint=" --record"
  if [ -n "$RECORD_DIR" ]; then
    record_hint=" --record --record-dir $(printf '%q' "$RECORD_DIR")"
  fi
fi

link_code=0
case "$LINK" in
  no)
    note 链路 "只起桥，没有接上游（--no-link）"
    if [ "$RECORD" = 1 ]; then
      note 录制 "已开启录制配置；拉起链路（./scripts/up.sh --link${record_hint}）时开始写 JSONL"
    fi
    ;;
  yes)
    if [ "$real_arm" = 1 ]; then confirm_real || exit 0; fi
    echo
    bridge --ctl up || link_code=$?
    ;;
  auto)
    if [ "$real_arm" = 1 ]; then
      echo
      note 链路 "检测到 teleop 接了真机（--real）：不自动拉起上游。"
      echo "        确认工作区无人、急停在手之后，敲："
      echo "            ./scripts/up.sh --link${record_hint}"
    else
      echo
      note 链路 "仿真模式：自动拉起上游"
      bridge --ctl up || link_code=$?
    fi
    ;;
esac

# 链路那步失败也把头显地址讲完 —— 那几行恰恰是操作员最需要的
echo
note 头显 "面板里填 ws://$(lan_ip):${BRIDGE_PORT:-8765}"
echo "        看门狗：>${FRAME_WARN_MS:-200}ms 无帧告警，>${FRAME_FALLBACK_MS:-500}ms 自动 hold 就地保持"
echo "        现状：./scripts/up.sh --status      停止：./scripts/up.sh --stop"
echo
# 上位机那侧要跑的东西。浏览器说不了原生 zenoh，得经这台 router 进来 ——
# 所以它不是"可选的调优"，没有它上位机连不上。teleop 与 ctl 不需要它。
note 上位机 "在**上位机那台机器**上跑（deploy/zenoh-router.service 就是它）："
echo "            zenoh-bridge-remote-api --connect tcp/$(lan_ip):$(zenoh_port) \\"
echo "                --ws-port 10000 --no-multicast-scouting"
echo "        然后 VR 页里填：ws://$(lan_ip):10000   arm_id=${ZENOH_ARM_ID:-armA}"
echo "        ⚠ 10000 要放行；arm_id 必须与这里、与 teleop 的一致"
exit "$link_code"
