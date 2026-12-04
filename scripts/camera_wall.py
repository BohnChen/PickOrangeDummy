"""演示：双相机实时画面 + 柑橘识别叠加。

- 左：D435i 彩色（叠加黄色目标检测 + base_link 坐标）
- 右：Astra Pro Plus 彩色
- 纯 v4l2 直采（不依赖 ROS / librealsense）

用法（板子上，需图形界面 DISPLAY）：
    python3 scripts/camera_wall.py            # 窗口
    python3 scripts/camera_wall.py --snap     # 抓一帧存 /tmp/camera_wall.jpg（无窗口）
"""
import sys, os, time, subprocess, glob
import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from v4l2_pick_test import (find_rs_nodes, start, read_frame, detect, depth_point,
                            W, H, T)

SNAP = "--snap" in sys.argv


def find_uvc_color(vid_pid_prefixes):
    """按 USB VID 找 UVC 彩色节点（要求支持 YUYV）。"""
    for usbdev in sorted(glob.glob("/sys/bus/usb/devices/*")):
        try:
            vid = open(usbdev + "/idVendor").read().strip()
            pid = open(usbdev + "/idProduct").read().strip()
        except OSError:
            continue
        if (vid, pid) not in vid_pid_prefixes:
            continue
        for node in sorted(glob.glob(usbdev + ":*/video4linux/video[0-9]")):
            dev = "/dev/" + node.rsplit("/", 1)[-1]
            try:
                out = subprocess.run(["v4l2-ctl", "-d", dev, "--list-formats"],
                                     capture_output=True, text=True, timeout=3).stdout
            except Exception:
                continue
            if "'YUYV'" in out:
                return dev
    return None


def main():
    d435_color, d435_depth = find_rs_nodes()
    astra_color = find_uvc_color({("2bc5", "060f"), ("2bc5", "050f")})
    print("d435i color:", d435_color, " depth:", d435_depth, " astra:", astra_color)
    if not d435_color or not d435_depth:
        print("找不到 D435i"); return 1
    pc = start(d435_color, "pixelformat=YUYV")
    pd = start(d435_depth, "pixelformat=Z16 ")
    pa = start(astra_color, "pixelformat=YUYV") if astra_color else None
    time.sleep(0.8)
    for _ in range(6):
        read_frame(pc); read_frame(pd)
        if pa:
            read_frame(pa)
    if SNAP:
        fc = read_frame(pc); fd = read_frame(pd)
        bgr = cv2.cvtColor(fc.reshape(H, W, 2), cv2.COLOR_YUV2BGR_YUYV)
        depth_m = fd.view(np.uint16).reshape(H, W).astype(np.float32) / 1000.0
        got = detect(bgr)
        if got:
            u, v, r, _ = got
            p = depth_point(u, v, depth_m)
            if p is not None:
                pb = T[:3, :3] @ p + T[:3, 3]
                cv2.circle(bgr, (int(u), int(v)), int(r), (0, 255, 0), 2)
                cv2.putText(bgr, "%.3f,%.3f,%.3f" % tuple(pb), (10, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1)
        cv2.imwrite("/tmp/camera_wall.jpg", bgr)
        pc.kill(); pd.kill()
        if pa: pa.kill()
        print("SAVED /tmp/camera_wall.jpg")
        return 0
    print("窗口模式：按 q 退出")
    while True:
        try:
            fc = read_frame(pc); fd = read_frame(pd)
            bgr = cv2.cvtColor(fc.reshape(H, W, 2), cv2.COLOR_YUV2BGR_YUYV)
            depth_m = fd.view(np.uint16).reshape(H, W).astype(np.float32) / 1000.0
            got = detect(bgr)
            if got:
                u, v, r, _ = got
                p = depth_point(u, v, depth_m)
                cv2.circle(bgr, (int(u), int(v)), int(r), (0, 255, 0), 2)
                if p is not None:
                    pb = T[:3, :3] @ p + T[:3, 3]
                    cv2.putText(bgr, "base %.3f %.3f %.3f" % tuple(pb), (10, 24),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1)
            left = cv2.resize(bgr, (640, 480))
            if pa:
                fa = read_frame(pa)
                astra = cv2.cvtColor(fa.reshape(H, W, 2), cv2.COLOR_YUV2BGR_YUYV)
                right = cv2.resize(astra, (640, 480))
            else:
                right = np.zeros_like(left)
            canvas = np.hstack([left, right])
            cv2.imshow("demo cameras (D435i | Astra)  q=quit", canvas)
            if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                break
        except KeyboardInterrupt:
            break
    pc.kill(); pd.kill()
    if pa: pa.kill()
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
