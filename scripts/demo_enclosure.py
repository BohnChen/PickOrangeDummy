"""套果 demo：视觉自动检测 → 接近套果 → J4 翻转倒果 → 退 5cm → 收臂。

工作方式：
- 持续用 v4l2 直采（彩色+深度），检测橙红色柑橘（HSV 阈值）
- 目标稳定 N 帧 + 法兰可达 → 自动执行一套动作
- 动作完成后退回 REST；等目标从视野消失 2 秒后重新待命（车开走）
- 不控制底盘（遥控器手动），本脚本只管机械臂

用法（板子上）：
    python3 scripts/demo_enclosure.py            # 自动待命+执行
    python3 scripts/demo_enclosure.py --dry      # 只检测/规划，不动
"""
import sys, os, time, threading, argparse
import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_pick as ap
from arm_pick import model_from_fw
from arm_kin import fk_full
import calib_eye_to_hand as cal
from v4l2_pick_test import (find_rs_nodes, start, read_frame, detect, depth_point,
                            plan_approach, W, H, MOUTH_STANDOFF, T, fx_c, fy_c, cx_c, cy_c)

# ---- 参数 ----
ENCLOSE_BEYOND = 0.05     # 罩口越过果心 5cm
J4_FLIP_DEG = -82.0       # 翻转角度：-82°（倒料位手动摆位实测，J4 -6.8 → -88.8）
SHAKE_DJ2 = 8.0           # 倒料抖动：J2 抬升幅度（度）
SHAKE_TIMES = 3           # 抬升-回落次数
RETREAT_M = 0.05          # 翻转后退 5cm
STABLE_FRAMES = 10        # 稳定帧数
STABLE_TOL_M = 0.02       # 稳定容差 2cm
REARM_LOST_S = 2.0        # 目标消失多久后重新待命
REST = np.array([0.0, -73.0, 180.0, 0.0, 0.0, 0.0])
SERIAL = "/dev/serial/by-id/usb-Robot_Embedded_Framework_REF_1.0_CDC_Interface_365D357B3334-if00"

# 倒料预备位（config/discharge_pose.json，J1..J5；J6 运行时保留当前值）
def _load_discharge_pose():
    import json
    for p in ("/home/arduino/01_MyProject/PickOrangeDummy/config/discharge_pose.json",
              os.path.join(os.path.dirname(os.path.abspath(__file__)), "../config/discharge_pose.json")):
        if os.path.exists(p):
            return json.load(open(p))["discharge_pose_fw_deg"]
    return [0.0, 0.0, 90.0, 0.0, 0.0, 0.0]

DISCHARGE_POSE = _load_discharge_pose()

latest = {"color": None, "depth": None, "t": 0.0}
stop_flag = False
ROS_MODE = "--ros" in sys.argv
DEBUG = os.environ.get("DEMO_DEBUG") == "1"
DBG_LAST = [0.0]
ROS_FW = [None]
ROS_IMG = [None]
ROS_DEPTH = [None]
JOINT_NAMES = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]


def ros_publisher_thread():
    """把机械臂关节角（固件度→模型弧度）发布到 /joint_states，供 RViz 显示。"""
    import rclpy
    from sensor_msgs.msg import JointState
    rclpy.init()
    node = rclpy.create_node("demo_joint_mirror")
    pub = node.create_publisher(JointState, "/joint_states", 10)
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image
    bridge = CvBridge()
    img_pub = node.create_publisher(Image, "/dummyarm/vision_debug_image", 10)
    depth_pub = node.create_publisher(Image, "/dummyarm/depth_vis", 10)
    node.get_logger().info("demo joint mirror up")
    while not stop_flag:
        fw = ROS_FW[0]
        if fw is not None:
            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.name = list(JOINT_NAMES)
            msg.position = list(model_from_fw(fw))
            pub.publish(msg)
        img = ROS_IMG[0]
        if img is not None:
            try:
                imsg = bridge.cv2_to_imgmsg(img, "bgr8")
                imsg.header.stamp = node.get_clock().now().to_msg()
                img_pub.publish(imsg)
            except Exception:
                pass
        dv = ROS_DEPTH[0]
        if dv is not None:
            try:
                dmsg = bridge.cv2_to_imgmsg(dv, "bgr8")
                dmsg.header.stamp = node.get_clock().now().to_msg()
                depth_pub.publish(dmsg)
            except Exception:
                pass
        time.sleep(0.05)
    node.destroy_node()


def reader(proc, key):
    while not stop_flag:
        try:
            buf = read_frame(proc)
        except Exception:
            break
        latest[key] = buf
        latest["t"] = time.time()


def ensure_move(ser, fw, speed=15.0, timeout=45.0, park=False):
    """固件会静默失能/静默忽略指令。

    优化：发指令后 1.5s 探测——运动中固件不响应查询（返回 None）；
    若还能读到位置且没变化，说明指令被忽略，立刻重试（不再等满超时）。
    """
    import arm_safety
    fw = np.asarray(fw, dtype=float)
    for attempt in range(6):
        ser.cmd("!START", 1.5)
        time.sleep(1.0)
        cur = read_joints(ser)
        if cur is None:
            continue
        fw = np.asarray(fw, dtype=float).copy()
        fw[5] = cur[5]      # 永远保留刚读到的刀片角度，避免 J6 参考漂移触发锁
        try:
            arm_safety.check_all(fk_full(model_from_fw(cur)), fk_full(model_from_fw(fw)), park=park)
        except Exception as e:
            log("  扫掠拦截: %s" % e)
            return None
        ser.write(">" + ",".join("%.3f" % v for v in fw) + ",%.1f" % speed)
        time.sleep(1.5)
        probe = ser.joints()
        if probe is not None and np.max(np.abs(np.array(probe) - np.array(cur))) < 0.3:
            log("  指令未生效（未使能），快速重试 %d" % (attempt + 1))
            continue
        js = cal.wait_motion(ser, fw, timeout=timeout)
        if js is not None and np.max(np.abs(np.array(js) - fw)) < 3.0:
            ROS_FW[0] = list(js)
            return js
        log("  未到位，重试 %d" % (attempt + 1))
    return None


def log(msg):
    print("[%s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


def _dbg(msg):
    """DEMO_DEBUG=1 时输出链路调试信息。"""
    if DEBUG:
        log("dbg: " + msg)


def read_joints(ser):
    for _ in range(6):
        j = ser.joints()
        if j:
            ROS_FW[0] = list(j)
            return j
        time.sleep(0.3)
    return None


def run_cycle(ser, pf, axis, dry):
    """执行一套：回 HOME → 接近套果 → J4 翻转 → 退 5cm → 收臂。"""
    standoff = MOUTH_STANDOFF - ENCLOSE_BEYOND          # 0.075
    flange = pf - standoff * axis
    pre = read_joints(ser)
    if pre is None:
        log("读关节失败"); return False
    # 先规划（耗时 10~20s，此时机械臂空闲，避免规划期自动失能导致指令被吞）
    best = plan_approach(pf, pre, standoff)
    if best is None:
        log("IK 无解，放弃"); return False
    dq, fw, axis2, flange2, deg, ae = best
    log("规划: 方位%+.0f° 法兰=%s 轴差=%.1f° 关节变化=%s" %
        (deg, np.round(flange2, 3), ae, np.round(fw - np.array(pre), 1)))
    if dry:
        return True
    # 规则：每次开始工作前先回 HOME（保留刀片 J6 角度）
    home = [0.0, 0.0, 90.0, 0.0, 0.0, round(pre[5], 2)]
    if np.max(np.abs(np.array(pre) - np.array(home))) > 3.0:
        log("先回 HOME ...")
        if ensure_move(ser, home, speed=10.0, timeout=60.0) is None:
            log("回 HOME 失败"); return False
    # 回 HOME 后立刻套果（避免空闲自动失能）
    js = ensure_move(ser, fw, speed=25.0)
    if js is None:
        log("接近失败"); return False
    log("已套住: fw=%s" % np.round(js, 1))
    time.sleep(0.5)

    # 带着果实移动到倒料预备位（末端最高处，保留刀片角度）
    cur_h = read_joints(ser)
    if cur_h is None:
        log("读关节失败"); return False
    dpose = list(DISCHARGE_POSE); dpose[5] = round(cur_h[5], 2)
    jh = ensure_move(ser, dpose, speed=15.0, timeout=60.0)
    if jh is None:
        log("带果到倒料位失败"); return False
    log("带果到达倒料预备位: fw=%s" % np.round(jh, 1))
    time.sleep(0.8)

    # 在倒料位做翻转（刀片 J6 保持不动）
    flipped = list(jh)
    flipped[3] = jh[3] + J4_FLIP_DEG
    ser.j6_locked = False
    try:
        jf = ensure_move(ser, flipped, speed=10.0, timeout=25.0)
    finally:
        ser.j6_locked = True
    if jf is None:
        log("J4 翻转失败"); return False
    log("倒料翻转完成: J4=%.1f°" % jf[3])

    # 倒料抖动：抬升-回落 ×N（切到顺序执行模式，连发指令排队执行）
    up = list(jf); up[1] = jf[1] + SHAKE_DJ2
    try:
        import arm_safety
        arm_safety.check_all(fk_full(model_from_fw(jf)), fk_full(model_from_fw(up)))
        ser.cmd("#CMDMODE 1", 0.6)          # 顺序执行
        ser.cmd("!START", 1.0); time.sleep(0.6)
        for i in range(SHAKE_TIMES):
            ser.write(">" + ",".join("%.3f" % v for v in up) + ",25.0")
            ser.write(">" + ",".join("%.3f" % v for v in jf) + ",25.0")
        js_sh = cal.wait_motion(ser, jf, timeout=45.0)
        ser.cmd("#CMDMODE 2", 0.6)          # 恢复可打断模式
        log("倒料抖动 %d 次: %s" % (SHAKE_TIMES, "OK" if js_sh else "超时"))
    except Exception as e:
        ser.cmd("#CMDMODE 2", 0.6)
        log("抖动跳过: %s" % e)

    time.sleep(2.0)     # 翻转/抖动后停留 2 秒，再回 REST

    # 收臂：退刀后直接回 REST（park 模式；REST 折叠位半径小必须放宽 L3）
    cur3 = read_joints(ser) or list(REST)
    j6_now = round(cur3[5], 2)
    rest_fw = list(REST); rest_fw[5] = j6_now
    jr = ensure_move(ser, rest_fw, speed=15.0, timeout=60.0, park=True)
    log("收臂: %s" % ("OK" if jr else "失败"))
    return jr is not None


def main():
    global stop_flag
    apg = argparse.ArgumentParser()
    apg.add_argument("--dry", action="store_true")
    apg.add_argument("--ros", action="store_true", help="发布 /joint_states 与 /dummyarm/vision_debug_image")
    args = apg.parse_args()

    color_node, depth_node = find_rs_nodes()
    log("color=%s depth=%s" % (color_node, depth_node))
    if not color_node or not depth_node:
        log("找不到 RealSense 节点"); return 1
    pc = start(color_node, "pixelformat=YUYV")
    pd = start(depth_node, "pixelformat=Z16 ")
    time.sleep(0.8)
    for _ in range(6):
        read_frame(pc); read_frame(pd)
    tc = threading.Thread(target=reader, args=(pc, "color"), daemon=True)
    td = threading.Thread(target=reader, args=(pd, "depth"), daemon=True)
    tc.start(); td.start()

    ser = None
    for k in range(30):
        try:
            ser = cal.agx.RefSerial(SERIAL)
            break
        except Exception:
            log("等待机械臂串口... (%d/30)" % (k + 1))
            time.sleep(2.0)
    if ser is None:
        log("机械臂未连接（检查驱动板电源 / USB-C 数据线）")
        return 1
    ap.J5_MAX = 110.0
    if ROS_MODE:
        threading.Thread(target=ros_publisher_thread, daemon=True).start()
        log("ROS 镜像已启用（/joint_states）")

    buf = []
    last_done_t = 0.0
    armed = True
    try:
        while True:
            c = latest["color"]; d = latest["depth"]
            if c is None or d is None or time.time() - latest["t"] > 1.0:
                time.sleep(0.05); continue
            bgr = cv2.cvtColor(c.reshape(H, W, 2), cv2.COLOR_YUV2BGR_YUYV)
            depth_m = d.view(np.uint16).reshape(H, W).astype(np.float32) / 1000.0
            got = detect(bgr)
            _dbg("检出=%s armed=%s buf=%d" % ("无" if got is None else "u=%.0f v=%.0f r=%.0f" % got[:3], armed, len(buf)))
            if ROS_MODE:
                dvis = np.clip(depth_m / 1.2, 0, 1)
                d8 = (dvis * 255).astype(np.uint8)
                d8[depth_m <= 0] = 0
                ROS_DEPTH[0] = cv2.applyColorMap(d8, cv2.COLORMAP_JET)
                dbg = bgr.copy()
                if got is not None:
                    u0, v0, r0, _ = got
                    cv2.circle(dbg, (int(u0), int(v0)), int(r0), (0, 255, 0), 2)
                ROS_IMG[0] = dbg
            if got is None:
                buf.clear()
                if not armed and time.time() - last_done_t > REARM_LOST_S:
                    armed = True
                    log("目标已消失，重新待命")
                time.sleep(0.05); continue
            if not armed:
                time.sleep(0.05); continue
            u, v, r, _ = got
            p_cam = depth_point(u, v, depth_m)
            _dbg("深度=%s" % ("无效" if p_cam is None else "[%.3f %.3f %.3f]m" % tuple(p_cam)))
            if p_cam is None:
                buf.clear(); time.sleep(0.05); continue
            pf = T[:3, :3] @ p_cam + T[:3, 3]
            if ROS_MODE and ROS_IMG[0] is not None and np.linalg.norm(pf) < 0.6:
                cv2.putText(ROS_IMG[0], "base %.3f %.3f %.3f" % tuple(pf), (10, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1)
            buf.append(pf)
            if len(buf) > STABLE_FRAMES:
                buf.pop(0)
            if not armed or len(buf) < STABLE_FRAMES:
                time.sleep(0.05); continue
            arr = np.array(buf)
            spread = float(np.max(np.linalg.norm(arr - arr.mean(0), axis=1)))
            if spread > STABLE_TOL_M:
                _dbg("未稳定: spread=%.3fm buf=%d pf=[%.3f %.3f %.3f]" % (spread, len(buf), pf[0], pf[1], pf[2]))
                time.sleep(0.05); continue
            pf = arr.mean(0)
            axis = pf / np.linalg.norm(pf)
            # 法兰可达性
            standoff = MOUTH_STANDOFF - ENCLOSE_BEYOND
            flange_r = float(np.linalg.norm(pf - standoff * axis))
            if not (0.10 < flange_r < 0.33):
                _dbg("超可达窗口: |pf|=%.3f flange_r=%.3f buf=%d" % (np.linalg.norm(pf), flange_r, len(buf)))
                time.sleep(0.05); continue
            log("目标稳定: base=%s 离座%.3fm → 开始套果" % (np.round(pf, 3), np.linalg.norm(pf)))
            try:
                ok = run_cycle(ser, pf, axis, args.dry)
            except Exception as e:
                log("!! 本循环异常: %r" % e)
                ok = False
            log("动作结束: %s" % ("成功" if ok else "失败/中止"))
            armed = False
            last_done_t = time.time()
            buf.clear()
            time.sleep(1.0)
    except KeyboardInterrupt:
        log("收到 Ctrl+C，退出")
    finally:
        stop_flag = True
        try:
            pc.kill(); pd.kill()
        except Exception:
            pass
        try:
            ser.close()
        except Exception:
            pass
        log("BYE")
    return 0


if __name__ == "__main__":
    sys.exit(main())
