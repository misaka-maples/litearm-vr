#!/usr/bin/env bash
# 启动灵巧手常驻 CAN / CAN FD 服务 (hand_server.py)，跑在灵巧手所在的工控机上。
#
# 与 arm_follow_server / gripper_server 同类：收 close/open(+side) 指令，经
# linkerbot_hand v1.2.0 + linkerbot_transport v1.0.2（MIT）驱动灵巧手。
# 默认使用仓库随包携带的 vendor/linkerbot_hand 与 vendor/linkerbot_transport，
# 可用 LINKERBOT_SDK 覆盖 SDK 目录（支持 <dir> 或 <dir>/src 布局）。
# 宿主机需安装 python-can>=4.6.1,<5.0。
#
# CAN 接口需先 up（脚本不代劳）：
#   经典 CAN：sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
#   CAN FD：  sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on && sudo ip link set can0 up
#
# 用法 (参数原样透传给 hand_server.py)：
#   ./run_hand_server.sh                                    # 按 follow.yaml 的 hand 段启动
#   ./run_hand_server.sh --can can0 --model auto --port 9004
# 配置段在 follow.yaml 的 hand（FOLLOW_CONFIG 可换一份）；命令行 > follow.yaml > 出厂常量。
set -euo pipefail

# 切到脚本所在目录，保证能找到 hand_server.py 与 vendor/
cd "$(dirname "$0")"

VENDOR_DIR="$PWD/vendor"
SDK_DIR=""
SDK_PATHS=()

if [ -n "${LINKERBOT_SDK:-}" ]; then
    if [ -f "$LINKERBOT_SDK/linkerbot_hand/__init__.py" ]; then
        SDK_DIR="$LINKERBOT_SDK"
    elif [ -f "$LINKERBOT_SDK/src/linkerbot_hand/__init__.py" ]; then
        SDK_DIR="$LINKERBOT_SDK/src"
    fi
fi

if [ -z "$SDK_DIR" ] && [ -f "$VENDOR_DIR/linkerbot_hand/__init__.py" ]; then
    SDK_DIR="$VENDOR_DIR"
fi

if [ -n "$SDK_DIR" ]; then
    SDK_PATHS+=("$SDK_DIR")
    if [ ! -f "$SDK_DIR/linkerbot_transport/__init__.py" ] \
        && [ -f "$VENDOR_DIR/linkerbot_transport/__init__.py" ]; then
        SDK_PATHS+=("$VENDOR_DIR")
    fi
    _joined="$(IFS=:; echo "${SDK_PATHS[*]}")"
    export PYTHONPATH="$_joined${PYTHONPATH:+:$PYTHONPATH}"
    echo "[灵巧手服务] linkerbot_hand SDK: $SDK_DIR"
else
    echo "[灵巧手服务] linkerbot_hand SDK: python3 site-packages"
fi

_want_help=0
for _arg in "$@"; do
    if [ "$_arg" = "-h" ] || [ "$_arg" = "--help" ]; then
        _want_help=1
        break
    fi
done

if [ "$_want_help" -eq 0 ]; then
    if ! _probe_err="$(python3 -c "import linkerbot_hand" 2>&1)"; then
        if echo "$_probe_err" | grep -Eq "No module named 'can(\.[^']*)?'"; then
            {
                echo "缺少宿主机依赖 python-can（linkerbot_hand / linkerbot_transport 运行时依赖）。"
                echo "  修法：python3 -m pip install \"python-can>=4.6.1,<5.0\""
                echo "        或 python3 -m pip install linkerbot-hand"
            } >&2
        else
            {
                echo "找不到可用的 linkerbot_hand SDK（或 linkerbot_transport）。找过："
                echo "  \$LINKERBOT_SDK (及其 src/)"
                echo "  $VENDOR_DIR"
                echo "  python3 site-packages"
                echo "  导入错误：$_probe_err"
                echo "  修法：LINKERBOT_SDK=/path/to/linkerbot-hand-python-sdk/src $0 $*"
                echo "        或 python3 -m pip install linkerbot-hand"
            } >&2
        fi
        exit 1
    fi
fi

exec python3 follow_config.py --exec hand -- "$@"
