#!/usr/bin/env bash
set -euo pipefail

if (( EUID != 0 )); then
    printf '请通过 sudo 运行此安装脚本\n' >&2
    exit 1
fi

source_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
unit=/etc/systemd/system/galbot-joy.service
config=/etc/default/galbot-joy
helper=/usr/local/libexec/galbot-joy/run-service

# 保存已有的不同文件，便于撤销本次更新。
save_previous() {
    local source_file="$1" target_file="$2"
    if [[ -f "$target_file" ]] && ! cmp -s -- "$source_file" "$target_file"; then
        cp -p -- "$target_file" "$target_file.previous"
    fi
}

install -d -m 0755 /usr/local/libexec/galbot-joy
save_previous "$source_dir/scripts/run_galbot_joy_service.sh" "$helper"
save_previous "$source_dir/systemd/galbot-joy.service" "$unit"
install -m 0755 "$source_dir/scripts/run_galbot_joy_service.sh" "$helper"
install -m 0644 "$source_dir/systemd/galbot-joy.service" "$unit"
if [[ ! -e "$config" ]]; then
    install -m 0644 "$source_dir/systemd/galbot-joy.default" "$config"
else
    printf '保留现有服务配置 %s\n' "$config"
fi

systemctl daemon-reload
systemctl enable galbot-joy.service
printf '已安装并启用开机启动。首次启动由操作者执行 sudo systemctl start galbot-joy.service\n'
