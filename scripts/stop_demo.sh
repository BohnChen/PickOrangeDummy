#!/bin/bash
# 停止 demo：结束进程 → 机械臂收回 REST → 失能
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
[ -f install/setup.bash ] && source install/setup.bash

tmux send-keys -t demo C-c 2>/dev/null || true
tmux send-keys -t visual C-c 2>/dev/null || true
sleep 2
tmux kill-session -t demo 2>/dev/null || true
tmux kill-session -t visual 2>/dev/null || true

python3 scripts/arm_park_disable.py || true
echo "✅ demo 已停止，机械臂已收臂/失能（以手感确认）"
