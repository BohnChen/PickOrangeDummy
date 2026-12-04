#!/bin/bash
# 演示模式（外接屏/VNC）：
#   1) 套果 demo（--ros，发布 /joint_states）
#   2) RViz：机械臂模型实时跟随
#   3) 双相机画面：D435i（含柑橘识别叠加）+ Astra
#
# 用法:
#   ./scripts/start_visual.sh                  # 用当前 DISPLAY
#   DISPLAY=:2 ./scripts/start_visual.sh       # VNC 屏幕（远程看）
#   DISPLAY=:1024 ./scripts/start_visual.sh    # 物理 HDMI 屏
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
export DISPLAY="${DISPLAY:-:2}"

tmux kill-session -t visual 2>/dev/null || true
tmux kill-session -t demo 2>/dev/null || true

# 1) demo + ROS 关节镜像
tmux new-session -d -s visual -n demo "cd $ROOT && source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 -u scripts/demo_enclosure.py --ros 2>&1 | tee -a /tmp/demo.log"

# 2) RViz：robot_state_publisher + RViz 配置（独立脚本，避免 tmux 引号/变量展开问题）
tmux new-window -t visual -n rviz "bash -c 'cd $ROOT && export DISPLAY=$DISPLAY && ./scripts/start_rviz.sh'"

# 3) Astra 驱动（提供 /camera/color + /camera/depth）
if [ -d "$HOME/ros2_ws_orbbec/install" ]; then
  tmux new-window -t visual -n astra "bash -c 'source /opt/ros/jazzy/setup.bash && source $HOME/ros2_ws_orbbec/install/setup.bash && ros2 launch orbbec_camera astra_pro_plus.launch.py'"
fi

# 4) 双相机 2x2 实时画面（D435i RGB+识别 | D435i 深度 / Astra RGB | Astra 深度）
tmux new-window -t visual -n cameras "bash -c 'cd $ROOT && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export DISPLAY=$DISPLAY && python3 -u scripts/camera_wall.py --ros'"

echo "✅ 演示模式已启动（tmux: visual）"
echo "   DISPLAY=$DISPLAY"
echo "   日志: tail -f /tmp/demo.log"
echo "   停止: ./scripts/stop_demo.sh"
