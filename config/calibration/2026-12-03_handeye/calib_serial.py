import sys, os, time, glob
import numpy as np
sys.path.insert(0, "/home/arduino/01_MyProject/PickOrangeDummy/scripts")
from instant_tap import forward_kinematics_tool0
import importlib.util
spec = importlib.util.spec_from_file_location("agx", "/home/arduino/01_MyProject/PickOrangeDummy/scripts/arm_goto_xyz.py")
agx = importlib.util.module_from_spec(spec)
spec.loader.exec_module(agx)

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation as R

class Cam(Node):
    def __init__(self):
        super().__init__("calib_serial")
        self.latest = None
        self.t = 0.0
        self.create_subscription(PoseStamped, "/dummyarm/target_orange_pose", self.cb, 10)
    def cb(self, m):
        self.latest = m
        self.t = time.time()

def main():
    rclpy.init()
    cam = Cam()
    refs = glob.glob("/dev/serial/by-id/*REF*")
    port = refs[0] if refs else None
    if mod := False:
        pass
    if port is None:
        print("NO_REF_PORT"); return
    ser = agx.RefSerial(port)
    print("serial:", port)
    time.sleep(0.2)
    for _ in range(20):
        rclpy.spin_once(cam, timeout_sec=0.05)
    pts_b, pts_c = [], []
    last_pb = None
    try:
        while True:
            for _ in range(5):
                rclpy.spin_once(cam, timeout_sec=0.05)
            fw = ser.joints()
            pb = np.array(forward_kinematics_tool0(agx.fw_to_model_rad(fw))) if fw else None
            dt = time.time() - cam.t if cam.latest else 99
            pc = np.array([cam.latest.pose.position.x, cam.latest.pose.position.y, cam.latest.pose.position.z]) if (cam.latest and dt < 1.5) else None
            fw_s = "无" if fw is None else [round(x, 1) for x in fw]
            pb_s = "无" if pb is None else pb.round(3).tolist()
            pc_s = "无" if pc is None else pc.round(3).tolist()
            print(f"\n状态: 关节={fw_s} | tool0={pb_s} | 相机={pc_s}")
            cmd = input("[操作] 摆好位姿后按回车记录 (q=求解): ").strip()
            if cmd.lower() == "q":
                break
            fw = ser.joints()
            dt = time.time() - cam.t if cam.latest else 99
            if fw is None:
                print("❌ 读关节角失败"); continue
            if cam.latest is None or dt > 1.5:
                print(f"❌ 相机看不到黄色标志物（最近一次 {dt:.1f}s 前）"); continue
            pb = np.array(forward_kinematics_tool0(agx.fw_to_model_rad(fw)))
            p = cam.latest.pose.position
            pc = np.array([p.x, p.y, p.z])
            if last_pb is not None and np.linalg.norm(pb - last_pb) < 0.01:
                print("⚠ 与上一点位置几乎相同，建议换个位姿")
                if input("  强制记录? (y/n): ").strip().lower() != "y":
                    continue
            pts_b.append(pb); pts_c.append(pc); last_pb = pb
            print(f"✔ 第 {len(pts_b)} 点: base={pb.round(3).tolist()} cam={pc.round(3).tolist()}")
    except (KeyboardInterrupt, EOFError):
        pass
    print(f"\n有效点: {len(pts_b)}")
    if len(pts_b) >= 3:
        A = np.array(pts_c); B = np.array(pts_b)
        cA = A.mean(0); cB = B.mean(0)
        H = (A - cA).T @ (B - cB)
        U, S, Vt = np.linalg.svd(H)
        Rm = Vt.T @ U.T
        if np.linalg.det(Rm) < 0:
            Vt[2, :] *= -1; Rm = Vt.T @ U.T
        t = cB - Rm @ cA
        r = R.from_matrix(Rm)
        roll, pitch, yaw = r.as_euler("xyz")
        print("=== T(base_link <- camera_optical) ===")
        print(f"t   = [{t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f}] m")
        print(f"rpy = [{roll:.4f}, {pitch:.4f}, {yaw:.4f}] rad")
        res = [np.linalg.norm(Rm @ a + t - b) for a, b in zip(A, B)]
        print("残差(mm):", np.round(np.array(res)*1000, 1).tolist(), "max=", round(max(res)*1000, 1))
    else:
        print("点数不足")
    rclpy.shutdown()

main()
