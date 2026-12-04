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


def colorize_depth(d, max_m=1.2):
    """16UC1 深度图（mm）→ JET 伪彩色（bgr8）。"""
    dm = d.astype(np.float32) / 1000.0
    d8 = (np.clip(dm / max_m, 0, 1) * 255).astype(np.uint8)
    d8[dm <= 0] = 0
    return cv2.applyColorMap(d8, cv2.COLORMAP_JET)


def main_ros():
    """2x2 布局：D435i RGB(+识别) | D435i 深度 / Astra RGB | Astra 深度"""
    import rclpy
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    bridge = CvBridge()
    frames = {"d_rgb": None, "d_depth": None, "a_rgb": None, "a_depth": None}
    use_v4l2_astra = "--astra-v4l2" in sys.argv

    rclpy.init()
    node = rclpy.create_node("camera_wall_ros")
    node.create_subscription(Image, "/dummyarm/vision_debug_image",
                             lambda m: frames.__setitem__("d_rgb", bridge.imgmsg_to_cv2(m, "bgr8")), 10)
    node.create_subscription(Image, "/dummyarm/depth_vis",
                             lambda m: frames.__setitem__("d_depth", bridge.imgmsg_to_cv2(m, "bgr8")), 10)
    if not use_v4l2_astra:
        node.create_subscription(Image, "/camera/color/image_raw",
                                 lambda m: frames.__setitem__("a_rgb", bridge.imgmsg_to_cv2(m, "bgr8")), 10)
        node.create_subscription(Image, "/camera/depth/image_raw",
                                 lambda m: frames.__setitem__("a_depth", colorize_depth(bridge.imgmsg_to_cv2(m, "16UC1"))), 10)

    pa = None
    last_astra_ros = 0.0
    astra_timer = {"t": time.time()}
    if use_v4l2_astra:
        astra = find_uvc_color({("2bc5", "060f"), ("2bc5", "050f")})
        print("astra(v4l2):", astra)
        if astra:
            pa = start(astra, "pixelformat=YUYV")
            time.sleep(0.8)
            for _ in range(6):
                read_frame(pa)
    else:
        print("Astra 走 ROS 驱动（/camera/...）；无数据将自动回退 v4l2")
    print("2x2 模式：q 退出")

    blank = np.zeros((480, 640, 3), np.uint8)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            if not use_v4l2_astra and frames["a_rgb"] is None:
                # ROS 驱动 5 秒没有画面 → 回退 v4l2 采 Astra 彩色
                if time.time() - astra_timer["t"] > 5.0 and pa is None:
                    astra = find_uvc_color({("2bc5", "060f"), ("2bc5", "050f")})
                    print("Astra ROS 无数据，回退 v4l2:", astra)
                    if astra:
                        try:
                            pa = start(astra, "pixelformat=YUYV")
                        except Exception:
                            pa = None
            if pa is not None:
                try:
                    frames["a_rgb"] = cv2.cvtColor(read_frame(pa).reshape(H, W, 2), cv2.COLOR_YUV2BGR_YUYV)
                except Exception:
                    pass
            def tile(key):
                img = frames[key]
                if img is None:
                    return blank.copy()
                img = cv2.resize(img, (640, 480))
                if img.ndim == 2:
                    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
                return img
            top = np.hstack([tile("d_rgb"), tile("d_depth")])
            bot = np.hstack([tile("a_rgb"), tile("a_depth")])
            canvas = np.vstack([top, bot])
            cv2.putText(canvas, "D435i RGB+detect", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(canvas, "D435i depth", (648, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(canvas, "Astra RGB", (8, 502), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(canvas, "Astra depth", (648, 502), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow("demo cameras 2x2  (q=quit)", canvas)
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
