#!/usr/bin/env bash
set -euo pipefail

project_directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$project_directory"


if [[ -f /.dockerenv && -f /opt/ros/jazzy/setup.bash ]]; then
    # The container normally starts one simulation automatically.
    service_pid="$(pgrep -f '^[^ ]*python3 /opt/ros/[^ ]*/bin/ros2 launch rmcs_sim arena[.]launch[.]py( |$)' || true)"
    if [[ -n "$service_pid" ]]; then
        if [[ "$service_pid" == *$'\n'* ]]; then
            printf '检测到多个仿真节点，请先停止重复节点。\n' >&2
            exit 1
        fi
        stop_simulation() {
            trap '' INT TERM
            pkill -TERM -P "$service_pid" 2>/dev/null || kill -TERM "$service_pid" 2>/dev/null || true
            while kill -0 "$service_pid" 2>/dev/null && [[ "$(ps -o stat= -p "$service_pid")" != Z* ]]; do sleep 0.2; done
            exit 0
        }
        trap stop_simulation INT TERM
        active_port="$(cat "$HOME/.cache/rm_sim/port" 2>/dev/null || printf '%s' "${RM_SIM_PORT:-8765}")"
        printf '已接管运行中的仿真服务 http://127.0.0.1:%s/\n' "$active_port"
        printf '按 Ctrl+C 停止仿真服务。\n'
        while kill -0 "$service_pid" 2>/dev/null && [[ "$(ps -o stat= -p "$service_pid")" != Z* ]]; do sleep 0.5; done
        exit 0
    fi
    exec bash scripts/start.sh
fi

docker compose version >/dev/null
exec docker compose up --force-recreate --abort-on-container-exit --no-deps sim
