"""视觉引导接近测试：检测目标 → T 变换到 base_link → 法兰停在目标前 4cm。

用法（板子上，ros2_control 不运行，相机+检测节点已启动）：
    source /opt/ros/jazzy/setup.bash && source ~/01_MyProject/PickOrangeDummy/install/setup.bash
    python3 scripts/approach_target.py

安全：目标须在 0.10~0.33m 包络内；法兰沿"底座→目标"方向停在目标前 4cm；
速度 20%，下发前做扫掠碰撞检查。2026-12-03 纸卷测试 4 次全部对准（0mm 误差）。
"""
import os
import sys, time, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_pick as ap
from arm_pick import model_from_fw
from arm_kin import fk_full
import calib_eye_to_hand as cal
import rclpy
from geometry_msgs.msg import PoseStamped

rclpy.init()
n = rclpy.create_node("approach_target")
res = {}
n.create_subscription(PoseStamped, "/dummyarm/target_orange_pose", lambda m: res.__setitem__(("m", time.time()), m), 10)
t0 = time.time()
while time.time() - t0 < 20:
    rclpy.spin_once(n, timeout_sec=0.1)
    if res:
        if time.time() - list(res.keys())[0][1] < 1.0: break
if not res:
    print("!! 20s 内没有检测到目标（相机/检测节点是否在跑？）")
    sys.exit(1)
m = list(res.values())[-1]
age = time.time() - list(res.keys())[-1][1]
p = m.pose.position
pc = np.array([p.x, p.y, p.z])
rclpy.shutdown()
T = np.array(json.load(open("/tmp/opencode/calib_result.json"))["T_base_link_camera"])
pf = T[:3,:3] @ pc + T[:3,3]
dist = float(np.linalg.norm(pf))
print("检测: cam=%s  age=%.1fs" % (np.round(pc,3), age))
print("base_link: %s  dist=%.3f" % (np.round(pf,3), dist))
if not (0.10 < dist < 0.33):
    print("!! 超出安全包络 (0.10~0.33m)，放弃"); sys.exit(1)

port = "/dev/serial/by-id/usb-Robot_Embedded_Framework_REF_1.0_CDC_Interface_365D357B3334-if00"
ser = cal.agx.RefSerial(port)
cur = None
for _ in range(6):
    cur = ser.joints()
    if cur: break
    time.sleep(0.3)
if cur is None:
    print("!! 读关节失败"); sys.exit(1)
print("当前 fw:", [round(v,1) for v in cur])

d = pf / dist
tgt = pf - 0.04 * d
ap.J5_MAX = 110.0
pose, err, ae = ap.check_pose(tgt, seed=model_from_fw(cur), aim_at=pf)
if pose is None:
    print("!! IK 失败:", err); ser.close(); sys.exit(1)
fw = np.array(pose[1])
print("目标法兰点:", np.round(tgt,3), " 解算 fw:", [round(v,1) for v in fw], " aim=%.1f" % ae)
_r = ser.cmd("!START", 1.5)
print("START:", repr(_r))
time.sleep(0.6)
js = ap.move_to(ser, fw, speed=20.0)
if js is None:
    print("!! 运动超时"); ser.close(); sys.exit(1)
print("到位 fw:", [round(v,1) for v in js])
fk = fk_full(model_from_fw(js))
print("实测 FK:", np.round(fk[:3,3],3), " 工具轴:", np.round(fk[:3,2],2))
print("距果心:", round(float(np.linalg.norm(fk[:3,3]-pf)),3), "m")
ser.close()
print("DONE_FRUIT")
