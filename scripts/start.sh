#!/usr/bin/env bash
set -eo pipefail
cd /workspaces/RM_SIM
mkdir -p "$HOME"
printf '正在编译并启动仿真，绑定成功后会显示控制台地址。\n'
printf '按 Ctrl+C 停止仿真服务。\n'
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --merge-install --base-paths src
source install/setup.bash
exec ros2 launch rmcs_sim arena.launch.py port:="${RM_SIM_PORT:-8765}" "$@"
