#!/usr/bin/env python3
"""chassis_node — /cmd_vel ⇄ Arduino RouterBridge RPC，带租约心跳与安全默认。

设计要点（见 docs/architecture_v2.md §6 / §10 / §15）：

  1. **单一写者**：底盘串口只有 arduino-router 与它背后的本节点在写。
  2. **心跳独立于 ROS executor**：20 Hz 续租约跑在独立线程里，
     executor 卡住也不会导致车失去租约（反而会主动收油）。
  3. **默认不动车**：`allow_motion` 默认 False。此时节点只做
     status 轮询与状态发布，绝不发 drive/creep——方便在没有安全确认时联调。
  4. **转向取负号**：底盘 steer>0 = 右，ROS angular.z>0 = 左。
  5. **有限步进**：Creep 一定在 duration 后 stop()，且有超时兜底。

参数：
  rpc_target    unix:/var/run/arduino-router.sock | tcp:127.0.0.1:7501
  allow_motion  false（默认）— true 才会真的下发运动指令
  max_speed_pct 50
  k_linear      100.0   %/(m/s)
  k_angular     100.0   %/(rad/s)
  cmd_timeout_s 0.30    /cmd_vel 过期即收油
  v_per_pct     0.008   m/s per 1% 油门（占位，需标定）
  # ---- v3.1 里程计 / 超声（2026-12-01）----
  wheel_radius      0.088   轮半径 m（6.5寸轮毂，实测）
  pulses_per_rev    1.0     霍尔脉冲/圈（占位，需标定）
  wheelbase         0.750   轴距 m（实测）
  steer_rad_per_pct 0.005   rad/% 转向角换算（占位，需标定）
  odom_frame        odom
  base_frame        base_footprint
  laser_publish_hz  5.0
"""

from __future__ import annotations

import math
import re
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from pickorange_interfaces.action import Creep
from pickorange_interfaces.msg import ChassisState

from .rpc import RpcClient, RpcError

THR_MIN_EFFECTIVE = 30.0   # 实测：15% 车不动，30% 才起步
CREEP_MIN_STEP_M = 0.10    # 斜率限制决定的最小有效步长（见 README）


class ChassisNode(Node):
    def __init__(self):
        super().__init__("chassis_node")

        self.declare_parameter("rpc_target", "unix:/var/run/arduino-router.sock")
        self.declare_parameter("allow_motion", False)
        self.declare_parameter("max_speed_pct", 50)
        self.declare_parameter("k_linear", 100.0)
        self.declare_parameter("k_angular", 100.0)
        self.declare_parameter("cmd_timeout_s", 0.30)
        self.declare_parameter("v_per_pct", 0.008)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("status_period_s", 1.0)
        self.declare_parameter("wheel_radius", 0.088)
        self.declare_parameter("pulses_per_rev", 1.0)
        self.declare_parameter("wheelbase", 0.750)
        self.declare_parameter("steer_rad_per_pct", 0.005)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("laser_publish_hz", 5.0)

        gp = self.get_parameter
        self.rpc_target = gp("rpc_target").value
        self.allow_motion = bool(gp("allow_motion").value)
        self.max_speed = float(gp("max_speed_pct").value)
        self.k_linear = float(gp("k_linear").value)
        self.k_angular = float(gp("k_angular").value)
        self.cmd_timeout = float(gp("cmd_timeout_s").value)
        self.v_per_pct = float(gp("v_per_pct").value)
        self.rate_hz = float(gp("rate_hz").value)
        self.status_period = float(gp("status_period_s").value)
        self.wheel_radius = float(gp("wheel_radius").value)
        self.pulses_per_rev = float(gp("pulses_per_rev").value)
        self.wheelbase = float(gp("wheelbase").value)
        self.steer_rad_per_pct = float(gp("steer_rad_per_pct").value)
        self.odom_frame = str(gp("odom_frame").value)
        self.base_frame = str(gp("base_frame").value)
        self.laser_hz = float(gp("laser_publish_hz").value)

        self.rpc = RpcClient(self.rpc_target, default_timeout=1.0)

        # 共享状态
        self._lock = threading.Lock()
        self._thr = 0.0
        self._steer = 0.0
        self._last_cmd_t = 0.0
        self._paused = False            # 互锁/急停时为 True
        self._sending = False           # 当前是否正在下非零指令

        # 从固件 status() 解析出来的缓存
        self._fw = {"latched": 0, "leased": 0, "left_ms": 0,
                    "wd_stops": 0, "stops": 0,
                    "out_thr": 0, "out_steer": 0, "dir": 0}
        # 四轮轮速 + 超声（10Hz 轮询缓存）
        self._wheel_hz = [0.0, 0.0, 0.0, 0.0]
        self._sonar = {"angle_deg": 90.0, "range_mm": 0.0,
                       "valid": False, "scan": False}
        self._avoid = {"active": False, "steer": 0.0,
                       "side_l": 0.0, "side_r": 0.0}

        # 里程计状态（m, rad）
        self._odom = {"x": 0.0, "y": 0.0, "th": 0.0, "last_t": None}
        # 超声 1° 分桶缓冲：181 桶（-90°..+90° 车体系），(range_m, timestamp)
        self._sonar_bins = [(None, 0.0)] * 181

        cb = ReentrantCallbackGroup()

        self.create_subscription(TwistStamped, "cmd_vel", self._on_cmd_vel, 10,
                                 callback_group=cb)
        self.state_pub = self.create_publisher(ChassisState, "chassis/state", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.laser_pub = self.create_publisher(LaserScan, "scan", 10)
        self._tf = TransformBroadcaster(self)

        self.create_service(Trigger, "chassis/estop", self._srv_estop,
                            callback_group=cb)
        self.create_service(Trigger, "chassis/arm", self._srv_arm,
                            callback_group=cb)
        self.create_service(Trigger, "chassis/stop", self._srv_stop,
                            callback_group=cb)

        self._creep_srv = ActionServer(
            self, Creep, "chassis/creep",
            execute_callback=self._creep_execute,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda g: CancelResponse.ACCEPT,
            callback_group=cb,
        )

        # 心跳线程：独立于 ROS executor
        self._running = True
        self._hb = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self._hb.start()

        self.create_timer(0.1, self._publish_state)

        self.get_logger().info(
            f"chassis_node up | target={self.rpc_target} | "
            f"allow_motion={self.allow_motion}")
        if not self.allow_motion:
            self.get_logger().warn(
                "allow_motion=false：只看状态、不驱动电机。"
                "确认车架空/周围无人后，用 --ros-args -p allow_motion:=true 开启。")

    # ------------------------------------------------------------------ 回调
    def _on_cmd_vel(self, msg: TwistStamped):
        v = msg.twist.linear.x
        w = msg.twist.angular.z
        # 底盘：steer>0 = 右；ROS：angular.z>0 = 左 ⇒ 取负
        thr = max(-self.max_speed, min(self.max_speed, self.k_linear * v))
        steer = max(-100.0, min(100.0, -self.k_angular * w))
        with self._lock:
            self._thr = thr
            self._steer = steer
            self._last_cmd_t = time.monotonic()

    def _srv_estop(self, _req, resp: Trigger.Response):
        try:
            self.rpc.call("estop")
            with self._lock:
                self._paused = True
                self._thr = 0.0
                self._steer = 0.0
            resp.success = True
            resp.message = "latched"
        except RpcError as exc:
            resp.success = False
            resp.message = str(exc)
        return resp

    def _srv_arm(self, _req, resp: Trigger.Response):
        try:
            self.rpc.call("arm")
            with self._lock:
                self._paused = False
                self._thr = 0.0
                self._steer = 0.0
                self._last_cmd_t = 0.0
            resp.success = True
            resp.message = "armed (outputs at neutral)"
        except RpcError as exc:
            resp.success = False
            resp.message = str(exc)
        return resp

    def _srv_stop(self, _req, resp: Trigger.Response):
        try:
            self.rpc.call("stop")
            with self._lock:
                self._thr = 0.0
                self._steer = 0.0
                self._last_cmd_t = 0.0
            resp.success = True
            resp.message = "stopped (neutral, coasting)"
        except RpcError as exc:
            resp.success = False
            resp.message = str(exc)
        return resp

    # ------------------------------------------------------------ 心跳线程
    def _heartbeat_loop(self):
        period = 1.0 / self.rate_hz
        next_status = 0.0
        next_sensor = 0.0
        next_laser = 0.0
        while self._running:
            now = time.monotonic()
            with self._lock:
                fresh = (now - self._last_cmd_t) <= self.cmd_timeout
                thr, steer = (self._thr, self._steer) if fresh else (0.0, 0.0)
                paused = self._paused

            try:
                if self.allow_motion and not paused and (thr or steer):
                    self.rpc.call("drive", int(round(thr)), int(round(steer)),
                                  timeout=0.3)
                    self._sending = True
                elif self._sending:
                    # 从「有指令」掉到「没指令」时补一帧中位，别等租约过期
                    self.rpc.call("stop", timeout=0.3)
                    self._sending = False

                if now >= next_status:
                    next_status = now + self.status_period
                    self._poll_status()

                if now >= next_sensor:          # 10 Hz：轮速 + 超声 + 避障
                    next_sensor = now + 0.1
                    self._poll_sensors(now)

                if now >= next_laser:           # 发布 LaserScan
                    next_laser = now + 1.0 / self.laser_hz
                    self._publish_laser(now)
            except RpcError as exc:
                self.get_logger().warn(f"rpc: {exc}", throttle_duration_sec=2.0)
                self._sending = False
            except Exception as exc:            # 解析/发布异常不能杀死心跳线程
                self.get_logger().error(
                    f"heartbeat: {exc}", throttle_duration_sec=5.0)

            time.sleep(period)

    @staticmethod
    def _kv(text: str) -> dict:
        out = {}
        for part in re.split(r"[\s,]+", str(text)):   # 固件输出空格/逗号分隔都要兼容
            if "=" in part:
                k, _, v = part.partition("=")
                out[k] = v
        return out

    def _poll_status(self):
        raw = self.rpc.call("status", timeout=0.5)
        out = self._kv(raw)
        with self._lock:
            self._fw["latched"] = int(out.get("latched", 0))
            self._fw["leased"] = int(out.get("leased", 0))
            left = out.get("left", "0ms").rstrip("ms")
            self._fw["left_ms"] = int(left or 0)
            self._fw["wd_stops"] = int(out.get("wd_stops", 0))
            self._fw["stops"] = int(out.get("stops", 0))
            self._fw["dir"] = int(out.get("dir", 0))
            thr_steer = out.get("out", "0/0")
            t, _, s = thr_steer.partition("/")
            self._fw["out_thr"] = int(t or 0)
            self._fw["out_steer"] = int(s or 0)

    def _poll_sensors(self, now):
        """10Hz：拉四轮轮速 + 超声读数 + 避障状态，顺便积分里程计。"""
        try:
            wh = self.rpc.call("wheel_speeds", timeout=0.3)
        except RpcError:
            wh = None
        try:
            sr = self.rpc.call("sonar_read", timeout=0.3)
        except RpcError:
            sr = None
        try:
            si = self.rpc.call("sonar_info", timeout=0.3)
        except RpcError:
            si = None

        with self._lock:
            if wh is not None:
                d = self._kv(wh)
                self._wheel_hz = [float(d.get(k, 0)) for k in
                                  ("lf", "rf", "lr", "rr")]
            if sr is not None:
                d = self._kv(sr)
                self._sonar["angle_deg"] = float(d.get("angle", 90))
                self._sonar["range_mm"] = float(d.get("mm", 0))
                self._sonar["valid"] = int(d.get("valid", 0)) == 1
                self._sonar["scan"] = int(d.get("scan", 0)) == 1
            if si is not None:
                d = self._kv(si)
                self._avoid["active"] = int(d.get("avoid", 0)) == 1
                self._avoid["steer"] = float(d.get("steer", 0))
                self._avoid["side_l"] = float(d.get("L", 0))
                self._avoid["side_r"] = float(d.get("R", 0))
                fw = self._fw
                out_thr, out_steer, fdir = (
                    fw["out_thr"], fw["out_steer"], fw["dir"])

        self._update_odom(now, out_thr, out_steer, fdir)
        self._update_sonar_bins(now)

    # -------------------------------------------------------------- 里程计
    def _update_odom(self, now, out_thr, out_steer, fdir):
        """自行车模型：四轮平均轮速 → 线速度，转向 → 角速度，积分位姿。"""
        if self._odom["last_t"] is None:
            self._odom["last_t"] = now
            return
        dt = now - self._odom["last_t"]
        self._odom["last_t"] = now
        if dt <= 0:
            return

        # 霍尔脉冲无方向信息：方向取固件档位 dir（1 前进 / -1 倒车）
        hz = sum(self._wheel_hz) / 4.0
        circ = 2.0 * math.pi * self.wheel_radius
        speed_mps = fdir * hz * circ / max(self.pulses_per_rev, 0.001)

        steer_rad = out_steer * self.steer_rad_per_pct
        yaw_rate = speed_mps * math.tan(steer_rad) / self.wheelbase

        th = self._odom["th"]
        self._odom["th"] += yaw_rate * dt
        self._odom["x"] += speed_mps * math.cos(th) * dt
        self._odom["y"] += speed_mps * math.sin(th) * dt

        self._publish_odom_tf(now, speed_mps, yaw_rate)

    def _publish_odom_tf(self, now, v, w):
        odom = self._odom
        stamp = self.get_clock().now().to_msg()

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = odom["x"]
        tf.transform.translation.y = odom["y"]
        tf.transform.translation.z = 0.0
        half = odom["th"] / 2.0
        tf.transform.rotation.z = math.sin(half)
        tf.transform.rotation.w = math.cos(half)
        self._tf.sendTransform(tf)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = odom["x"]
        msg.pose.pose.position.y = odom["y"]
        msg.pose.pose.orientation.z = math.sin(half)
        msg.pose.pose.orientation.w = math.cos(half)
        msg.twist.twist.linear.x = v
        msg.twist.twist.angular.z = w
        self.odom_pub.publish(msg)

    # -------------------------------------------------------------- LaserScan
    def _update_sonar_bins(self, now):
        """把最新超声读数塞进 1° 分桶缓冲（181 桶，-90°..+90° 车体系）。"""
        ang = self._sonar["angle_deg"]
        # 固件角 → 车体 ROS 角：0=右(→-90°)，90=前(→0°)，180=左(→+90°)
        ros_deg = ang - 90.0
        idx = int(round(ros_deg + 90.0))
        if 0 <= idx <= 180:
            rng = (self._sonar["range_mm"] / 1000.0
                   if self._sonar["valid"] and self._sonar["range_mm"] > 0
                   else float("inf"))
            self._sonar_bins[idx] = (rng, now)

    def _publish_laser(self, now):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.angle_min = -math.pi / 2.0
        msg.angle_max = math.pi / 2.0
        msg.angle_increment = math.pi / 180.0
        msg.range_min = 0.02
        msg.range_max = 2.5
        ranges = []
        stale = 2.0    # 读数保鲜 2 秒，过期按 inf
        for rng, ts in self._sonar_bins:
            ranges.append(rng if (rng is not None and
                                 (now - ts) < stale) else float("inf"))
        msg.ranges = ranges
        self.laser_pub.publish(msg)

    # --------------------------------------------------------------- 发布
    def _publish_state(self):
        with self._lock:
            thr, steer = self._thr, self._steer
            fw = dict(self._fw)
            paused = self._paused
            wheel = list(self._wheel_hz)
            sonar = dict(self._sonar)
            avoid = dict(self._avoid)

        msg = ChassisState()
        msg.mode = ChassisState.MODE_FAULT if fw["latched"] else (
            ChassisState.MODE_FWD if thr > 0 else
            ChassisState.MODE_REV if thr < 0 else ChassisState.MODE_STOP)
        msg.throttle_pct = float(thr)
        msg.steer_pct = float(steer)
        msg.leased = bool(fw["leased"])
        msg.lease_remaining_s = fw["left_ms"] / 1000.0
        msg.estop_latched = bool(fw["latched"]) or paused
        msg.wd_stops = fw["wd_stops"]
        msg.stop_calls = fw["stops"]
        msg.battery_v = 0.0
        msg.cmd_seq = 0
        # v3.1 新增
        msg.wheel_lf_hz = wheel[0]
        msg.wheel_rf_hz = wheel[1]
        msg.wheel_lr_hz = wheel[2]
        msg.wheel_rr_hz = wheel[3]
        msg.sonar_angle_deg = sonar["angle_deg"]
        msg.sonar_range_mm = sonar["range_mm"]
        msg.sonar_valid = sonar["valid"]
        msg.sonar_scan_active = sonar["scan"]
        msg.avoid_active = avoid["active"]
        msg.avoid_steer_pct = avoid["steer"]
        msg.side_l_mm = avoid["side_l"]
        msg.side_r_mm = avoid["side_r"]
        self.state_pub.publish(msg)

    # ------------------------------------------------------------ Creep Action
    def _creep_execute(self, goal_handle):
        goal = goal_handle.request
        dist = float(goal.distance_m)
        spd = float(goal.max_speed) or 30.0
        result = Creep.Result()
        feedback = Creep.Feedback()

        if not self.allow_motion:
            goal_handle.abort()
            result.success = False
            result.error_code = "DRY_RUN"
            result.message = "allow_motion=false"
            return result

        if abs(dist) < CREEP_MIN_STEP_M:
            self.get_logger().warn(
                f"creep {dist:.3f}m 小于最小有效步长 {CREEP_MIN_STEP_M}m，"
                "已被钳制（斜率限制下更短的步进无法起步）")
            dist = math.copysign(CREEP_MIN_STEP_M, dist)

        spd = max(THR_MIN_EFFECTIVE, min(self.max_speed, abs(spd)))
        v = max(0.02, self.v_per_pct * spd)          # m/s 占位估计
        dur = abs(dist) / v
        timeout = max(dur, 1.0) + 1.0

        thr = math.copysign(spd, dist)
        self.get_logger().info(
            f"creep {dist:+.3f}m @ {spd:.0f}% (v≈{v:.3f} m/s, {dur:.2f}s)")

        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < dur:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    break
                if time.monotonic() - t0 > timeout:
                    break
                self.rpc.call("drive", int(round(thr)), 0, timeout=0.3)
                elapsed = time.monotonic() - t0
                feedback.traveled_m_est = float(math.copysign(v * elapsed, dist))
                feedback.remaining_m = float(max(0.0, abs(dist) - v * elapsed))
                goal_handle.publish_feedback(feedback)
                time.sleep(1.0 / self.rate_hz)
        except RpcError as exc:
            result.success = False
            result.error_code = "RPC"
            result.message = str(exc)
            try:
                self.rpc.call("stop", timeout=0.3)
            except RpcError:
                pass
            goal_handle.abort()
            return result
        finally:
            try:
                self.rpc.call("stop", timeout=0.3)
            except RpcError:
                pass

        result.traveled_m_est = float(math.copysign(v * (time.monotonic() - t0), dist))
        result.success = True
        result.error_code = "SUCCESS"
        goal_handle.succeed()
        return result

    # ---------------------------------------------------------------- 收尾
    def destroy_node(self):
        self._running = False
        try:
            self.rpc.call("stop", timeout=0.3)
        except RpcError:
            pass
        self.rpc.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ChassisNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
