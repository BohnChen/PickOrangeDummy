"""v4l2 直采视觉引导接近（绕开 librealsense 驱动）。

- 彩色: /dev/video1 YUYV 640x480@30
- 深度: /dev/video0 Z16 640x480@30（mm）
- 检测: HSV 黄色最大块 → 圆心像素
- 深度: 用深度/彩色内参 + 深度→彩色外参迭代投影采样
- 输出: base_link 果实坐标 → 罩口停果前 5cm 的法兰目标 → IK 规划

用法: python3 v4l2_pick_test.py [--go]     (--go 才实际运动)
"""
import sys, os, time, json, subprocess
import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_pick as ap
from arm_pick import model_from_fw
from arm_kin import fk_full
import calib_eye_to_hand as cal

W, H = 640, 480
N = W * H * 2
MODE_GO = "--go" in sys.argv

# ---- 标定数据 ----
T = None
for p in ("/tmp/opencode/calib_result.json",
          os.path.join(os.path.dirname(os.path.abspath(__file__)), "../config/calibration/2026-12-03_handeye/calib_result.json")):
    if os.path.exists(p):
        T = np.array(json.load(open(p))["T_base_link_camera"]); break
if T is None:
    print("!! 找不到 T_base_link_camera"); sys.exit(1)

# 内参/外参（2026-12-04 从相机读取）
fx_c, fy_c, cx_c, cy_c = 606.3746337890625, 606.4630126953125, 321.466796875, 238.4568634033203
fx_d, fy_d, cx_d, cy_d = 388.4622802734375, 388.4622802734375, 323.0708923339844, 240.6837615966797
R_dc = np.array([[0.9999891519546509, -0.004568685777485371, 0.0008915320504456758],
                 [0.004571789875626564, 0.9999833703041077, -0.003511556191369891],
                 [-0.000875474011991173, 0.0035155941732227802, 0.9999934434890747]])
t_dc = np.array([0.01466862577944994, 3.030644620594103e-05, 0.00047401912161149085])  # depth->color

MOUTH_STANDOFF = 0.125   # tool0 -> 罩口
MOUTH_GAP = 0.05         # 罩口离果心


def start(dev, extra):
    return subprocess.Popen(["v4l2-ctl", "-d", dev, "--set-fmt-video=width=640,height=480," + extra,
                             "--stream-mmap", "--stream-to=-"],
                            stdout=subprocess.PIPE, bufsize=0)


def read_frame(p):
    buf = b""
    while len(buf) < N:
        c = p.stdout.read(N - len(buf))
        if not c:
            raise EOFError
        buf += c
    return np.frombuffer(buf, dtype=np.uint8)


def detect(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (18, 70, 80), (38, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    if cv2.contourArea(c) < 200:
        return None
    (u, v), r = cv2.minEnclosingCircle(c)
    return float(u), float(v), float(r), mask


def depth_point(u, v, depth_m):
    zc = 0.3
    pd = None
    for _ in range(4):
        ray = np.array([(u - cx_c) / fx_c, (v - cy_c) / fy_c, 1.0]) * zc
        pd = R_dc.T @ (ray - t_dc)
        if pd[2] <= 0:
            return None
        ud = fx_d * pd[0] / pd[2] + cx_d
        vd = fy_d * pd[1] / pd[2] + cy_d
        ui, vi = int(round(ud)), int(round(vd))
        if not (3 <= ui < W - 3 and 3 <= vi < H - 3):
            return None
        roi = depth_m[vi - 2:vi + 3, ui - 2:ui + 3]
        roi = roi[roi > 0]
        if roi.size < 5:
            return None
        z_d = float(np.median(roi))
        pd = np.array([(ud - cx_d) / fx_d * z_d, (vd - cy_d) / fy_d * z_d, z_d])
        pc = R_dc @ pd + t_dc
        zc = pc[2]
    return R_dc @ pd + t_dc


def main():
    pc = start("/dev/video1", "pixelformat=YUYV")
    pd = start("/dev/video0", "pixelformat=Z16 ")
    time.sleep(0.8)
    try:
        # 丢弃前几帧（曝光/流稳定）
        for _ in range(6):
            read_frame(pc); read_frame(pd)
        bgr = None
        depth_m = None
        got = None
        for _ in range(40):
            fc = read_frame(pc)
            fd = read_frame(pd)
            bgr = cv2.cvtColor(fc.reshape(H, W, 2), cv2.COLOR_YUV2BGR_YUYV)
            depth_m = fd.view(np.uint16).reshape(H, W).astype(np.float32) / 1000.0
            got = detect(bgr)
            if got:
                break
        if not got:
            print("!! 没检测到黄色目标")
            cv2.imwrite("/tmp/v4l2_debug.jpg", bgr)
            return 1
        u, v, r, mask = got
        p_cam = depth_point(u, v, depth_m)
        if p_cam is None:
            print("!! 深度采样失败 (u,v)=(%.0f,%.0f)" % (u, v))
            cv2.imwrite("/tmp/v4l2_debug.jpg", bgr)
            return 1
        pf = T[:3, :3] @ p_cam + T[:3, 3]
        dist = float(np.linalg.norm(pf))
        print("检测: 像素=(%.0f,%.0f) r=%.1fpx 相机系=%s" % (u, v, r, np.round(p_cam, 3)))
        print("base_link: %s  离座 %.3f m" % (np.round(pf, 3), dist))
        # 调试图
        dbg = bgr.copy()
        cv2.circle(dbg, (int(u), int(v)), int(r), (0, 255, 0), 2)
        cv2.putText(dbg, "%.3f,%.3f,%.3f" % tuple(pf), (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.imwrite("/tmp/v4l2_debug.jpg", dbg)
        if not (0.10 < dist < 0.34):
            print("!! 超出包络 (0.10~0.34m)，仅输出检测结果")
            return 1
        axis = pf / dist
        flange = pf - (MOUTH_STANDOFF + MOUTH_GAP) * axis
        ap.J5_MAX = 110.0
        port = "/dev/serial/by-id/usb-Robot_Embedded_Framework_REF_1.0_CDC_Interface_365D357B3334-if00"
        ser = cal.agx.RefSerial(port)
        cur = None
        for _ in range(6):
            cur = ser.joints()
            if cur: break
            time.sleep(0.3)
        print("当前 fw:", [round(x, 1) for x in cur] if cur else None)
        pose, err, ae = ap.check_pose(flange, seed=model_from_fw(cur), aim_at=pf)
        if pose is None:
            print("!! IK 失败:", err)
            ser.close(); return 1
        fw = np.array(pose[1])
        print("罩口目标: %s  (法兰: %s)" % (np.round(pf - MOUTH_GAP * axis, 3), np.round(flange, 3)))
        print("解算 fw:", [round(x, 1) for x in fw], " aim=%.1f°" % ae)
        print("关节变化:", [round(x, 1) for x in (fw - np.array(cur))])
        if not MODE_GO:
            print("(规划模式，未运动；加 --go 执行)")
            ser.close(); return 0
        print("START:", repr(ser.cmd("!START", 1.5)))
        time.sleep(0.6)
        js = ap.move_to(ser, fw, speed=15.0, timeout=60.0)
        if js is None:
            print("!! 运动失败"); ser.close(); return 1
        print("到位 fw:", [round(x, 1) for x in js])
        fk = fk_full(model_from_fw(js))
        mouth = fk[:3, 3] + MOUTH_STANDOFF * fk[:3, 2]
        print("实测 tool0:", np.round(fk[:3, 3], 3), " 罩口:", np.round(mouth, 3), " 距果心 %.3f m" % np.linalg.norm(mouth - pf))
        ser.close()
        return 0
    finally:
        pc.kill(); pd.kill()

if __name__ == "__main__":
    sys.exit(main())
