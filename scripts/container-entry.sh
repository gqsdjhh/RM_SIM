#!/usr/bin/env bash
# Keep the development container available after the simulation is stopped.
set -eo pipefail
cd /workspaces/RM_SIM

service_pid=""
stop_container() {
    trap '' INT TERM
    if [[ -n "$service_pid" ]]; then
        pkill -TERM -P "$service_pid" 2>/dev/null || kill -TERM "$service_pid" 2>/dev/null || true
        wait "$service_pid" 2>/dev/null || true
    fi
    exit 0
}
trap stop_container INT TERM

bash scripts/start.sh &
service_pid=$!
wait "$service_pid" || true
service_pid=""
printf '仿真已停止。在容器终端执行 ./start.sh 可再次启动。\n'
sleep infinity &
service_pid=$!
wait "$service_pid"
