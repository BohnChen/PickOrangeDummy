"""演示：双相机实时画面 + 柑橘识别叠加。

两种模式：
1) 独立模式（默认）：自己采 D435i + Astra，D435i 上做识别
       python3 scripts/camera_wall.py
2) ROS 模式（与 demo 一起用，避免抢相机）：
       订阅 demo 发布的 /dummyarm/vision_debug_image（含识别框），自己只采 Astra
       python3 scripts/camera_wall.py --ros
3) --snap：抓一帧存 /tmp/camera_wall.jpg（仅独立模式）
"""
import sys, os, time, subprocess, glob
import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from v4l2_pick_test import (find_rs_nodes, start, read_frame, detect, depth_point,
                            W, H, T)

SNAP = "--snap" in sys.argv
ROS_MODE = "--ros" in sys.argv


def find_uvc_color(vid_pid):
    """按 USB VID/PID 找 UVC 彩色节点（要求支持 YUYV）。"""
    for usbdev in sorted(glob.glob("/sys/bus/usb/devices/*")):
        try:
            v = open(usbdev + "/idVendor").read().strip()
            p = open(usbdev + "/idProduct").read().strip()
        except OSError:
            continue
        if (v, p) not in vid_pid:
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


def astra_frame(pa, left_shape):
    if pa is None:
        return np.zeros(left_shape, np.uint8)
    fa = read_frame(pa)
    return cv2.cvtColor(fa.reshape(H, W, 2), cv2.COLOR_YUV2BGR_YUYV)


def main_ros():
    import rclpy
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    astra = find_uvc_color({("2bc5", "060f"), ("2bc5", "050f")})
    print("astra:", astra)
    pa = start(astra, "pixelformat=YUYV") if astra else None
    time.sleep(0.8)
    for _ in range(6):
        if pa:
            read_frame(pa)
    bridge = CvBridge()
    latest = {"img": None}
    rclpy.init()
    node = rclpy.create_node("camera_wall_ros")
    node.create_subscription(Image, "/dummyarm/vision_debug_image",
                             lambda m: latest.__setitem__("img", bridge.imgmsg_to_cv2(m, "bgr8")),
                             10)
    print("ROS 模式：订阅 /dummyarm/vision_debug_image，q 退出")
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.03)
            left = latest["img"]
            if left is None:
                left = np.zeros((480, 640, 3), np.uint8)
            left = cv2.resize(left, (640, 480))
            right = cv2.resize(astra_frame(pa, (480, 640, 3)), (640, 480))
            canvas = np.hstack([left, right])
            cv2.imshow("demo cameras (D435i+detect | Astra)  q=quit", canvas)
            if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                break
    except KeyboardInterrupt:
        pass
    if pa:
        pa.kill()
    cv2.destroyAllWindows()
    return 0


def main():
    case = {("2bc5", "060f"), ("2bc5", "050f")}
    d435_color, d435_depth = find_rs_nodes()
    astra = find_uvc_color(case)
    print("d435i color:", d435_color, " depth:", d435_depth, " astra:", astra)
    if not d435_color or not d435_depth:
        print("找不到 D435i"); return 1
    pc = start(d435_color, "pixelformat=YUYV")
    pd = start(d435_depth, "pixelformat=Z16 ")
    pa = start(astra, "pixelformat=YUYV") if astra else None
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
        if pa:
            pa.kill()
        print("SAVED /tmp/camera_wall.jpg")
        return 0
    print("独立模式：q 退出")
    try:
        while True:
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
            right = cv2.resize(astra_frame(pa, (480, 640, 3)), (640, 480))
            cv2.imshow("demo cameras (D435i | Astra)  q=quit", np.hstack([left, right]))
            if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                break
    except KeyboardInterrupt:
        pass
    pc.kill(); pd.kill()
    if pa:
        pa.kill()
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main_ros() if ROS_MODE else main())
