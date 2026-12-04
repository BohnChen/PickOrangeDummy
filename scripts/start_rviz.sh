#!/bin/bash
# RViz 显示：robot_state_publisher + rviz2（供 start_visual.sh 调用）
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
export DISPLAY="${DISPLAY:-:2}"

XACRO="$(ros2 pkg prefix dummyarm_description)/share/dummyarm_description/urdf/dummyarm.xacro"
xacro "$XACRO" > /tmp/demo_arm.urdf
if [ ! -s /tmp/demo_arm.urdf ]; then
  echo "!! xacro 生成 URDF 失败"; exit 1
fi
# dummyarm_description 的 STL 是 ATF 特殊二进制（RViz 无法解析）
# 改用 dummyarm_cad_description 的标准 Fusion 碰撞 STL（低模，演示足够）
SHARE="$(ros2 pkg prefix dummyarm_description)/share/dummyarm_description"
CAD="$(ros2 pkg prefix dummyarm_cad_description)/share/dummyarm_cad_description/meshes"
sed -i \
  -e "s|package://dummyarm_description/meshes/arm_base.stl|file://$CAD/base_link/base_link_collision.stl|g" \
  -e "s|package://dummyarm_description/meshes/arm_J1.stl|file://$CAD/J1/J1_collision.stl|g" \
  -e "s|package://dummyarm_description/meshes/arm_J23.stl|file://$CAD/J2J3/J2J3_collision.stl|g" \
  -e "s|package://dummyarm_description/meshes/arm_J4.stl|file://$CAD/J4/J4_collision.stl|g" \
  -e "s|package://dummyarm_description/meshes/arm_J5A.stl|file://$CAD/35_20Motor_Assembly/J5_collision.stl|g" \
  -e "s|package://dummyarm_description/meshes/arm_J5B.stl|file://$CAD/35_20Motor_Assembly/J5_collision.stl|g" \
  -e "s|package://dummyarm_description/meshes/arm_J6.stl|file://$CAD/35_20Motor_Assembly_1/J6_collision.stl|g" \
  /tmp/demo_arm.urdf
sed -i "s|package://dummyarm_description|file://$SHARE|g" /tmp/demo_arm.urdf
# 碰撞 STL 是厘米单位 → 缩放 0.01（原视觉网格毫米单位 0.001）
sed -i 's/ scale="0.001 0.001 0.001"/ scale="0.01 0.01 0.01"/g' /tmp/demo_arm.urdf

pkill -f "rviz_demo.launch.py" 2>/dev/null || true
sleep 0.5
exec ros2 launch scripts/rviz_demo.launch.py
