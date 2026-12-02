#!/usr/bin/env bash
set -euo pipefail

export GALBOT_JOY_WS="${GALBOT_JOY_WS:-/home/galbot/galbot_joy_ws}"
export GALBOT_SDK_DIR="${GALBOT_SDK_DIR:-/data/galbot/lib}"
device_path="${GALBOT_JOY_DEVICE_PATH:-/dev/input/by-id/usb-Flydigi_Flydigi_Direwolf_4_Flydigi_Direwolf_4-event-joystick}"
device_name="${GALBOT_JOY_DEVICE_NAME:-Microsoft X-Box360 pad}"
v_linear="${GALBOT_JOY_V_LINEAR:-0.10}"
v_angular="${GALBOT_JOY_V_ANGULAR:-0.20}"
v_lateral="${GALBOT_JOY_V_LATERAL:-0.05}"
v_torso="${GALBOT_JOY_V_TORSO:-0.01}"

if [[ "$device_path" != /dev/input/by-id/*-event-joystick ]]; then
    printf '无效的接收器路径 %s\n' "$device_path" >&2
    exit 1
fi
# 在 exec 后保持 FD 9 打开，供 launch 校验并在整个进程生命周期持锁。
exec 9<>/run/galbot-joy/control.lock
if ! /usr/bin/flock --nonblock 9; then
    printf '另一实例已占用银河遥控\n' >&2
    exit 1
fi

launcher="$GALBOT_JOY_WS/install/wheeltec_joy/share/wheeltec_joy/scripts/run_galbot_joy.sh"
if [[ ! -r "$launcher" ]]; then
    launcher="$GALBOT_JOY_WS/install/share/wheeltec_joy/scripts/run_galbot_joy.sh"
fi
if [[ ! -r "$launcher" ]]; then
    printf '找不到已安装的银河遥控入口，请构建工作区 %s\n' "$GALBOT_JOY_WS" >&2
    exit 1
fi

printf '开始预热银河 SDK，同时等待目标飞智接收器\n'
exec /bin/bash "$launcher" "device_path:=$device_path" "device_name:=$device_name" \
    dry_run:=false "v_linear:=$v_linear" "v_angular:=$v_angular" \
    "v_lateral:=$v_lateral" "v_torso:=$v_torso"
