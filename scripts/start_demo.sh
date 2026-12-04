#!/bin/bash
# 一键启动套果 demo（v4l2 视觉 + 机械臂串口直控）
# 用法: ./scripts/start_demo.sh [--dry] [--ros]
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
[ -f install/setup.bash ] && source install/setup.bash

if ! ls /dev/serial/by-id/*REF* >/dev/null 2>&1; then
  echo "!! 机械臂未连接：检查驱动板电源 + USB-C 数据线"
  exit 1
fi
if [ -f config/calibration/2026-12-03_handeye/calib_result.json ] && [ ! -f /tmp/opencode/calib_result.json ]; then
  mkdir -p /tmp/opencode
  cp config/calibration/2026-12-03_handeye/calib_result.json /tmp/opencode/calib_result.json
fi

tmux kill-session -t demo 2>/dev/null || true
ARGS="$@"
tmux new-session -d -s demo "cd $ROOT && source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 -u scripts/demo_enclosure.py $ARGS 2>&1 | tee -a /tmp/demo.log"

echo "✅ demo 已启动"
echo "   实时日志: tail -f /tmp/demo.log"
echo "   进入会话: tmux attach -t demo      (退出: Ctrl-B 然后 D)"
echo "   停止并收臂: ./scripts/stop_demo.sh"
