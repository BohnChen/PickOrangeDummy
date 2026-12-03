# 底盘 ROS 集成（2026-12-03，EDL 重刷后重新部署验证）

> 本文记录 `pickorange_chassis` 的 `chassis_node` 在新系统上的部署与验证结果。
> 底盘固件：`chassis_v3_sonar`（RPC 接口见 `chassis_control_verified.md`）。

---

## 1. 前置：用户组

`chassis_node` 直连 arduino-router 的 unix socket（`root:arduino-router 0660`），
需把用户加入组（一次性，重登录生效）：

```bash
sudo usermod -aG arduino-router arduino
# 重新 ssh 后 groups 里应出现 arduino-router
```

（旧的 `scripts/router_proxy.sh` Docker 中继方案不再需要。）

## 2. 启动

```bash
cd ~/01_MyProject/PickOrangeDummy
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# 只读（默认，不动车）
ros2 run pickorange_chassis chassis_node \
  --ros-args -p rpc_target:=unix:/var/run/arduino-router.sock -p allow_motion:=false

# 允许运动（车必须架空/周围无人）
ros2 run pickorange_chassis chassis_node \
  --ros-args -p rpc_target:=unix:/var/run/arduino-router.sock -p allow_motion:=true
```

## 3. 接口清单

| 接口 | 类型 | 说明 |
|---|---|---|
| `/cmd_vel` | **`geometry_msgs/TwistStamped`**（⚠️ 不是 Twist） | 订阅；`linear.x`→油门%，`angular.z`→转向%（+z=左） |
| `/scan` | `sensor_msgs/LaserScan` | 超声转 LaserScan（`base_footprint`，±90°，0.02–2.5 m） |
| `/chassis/state` | 自定义 `ChassisState` | 油门/转向/租约/急停计数/避障参数，**1 Hz** |
| `/odom` | `nav_msgs/Odometry` | 自行车模型；**无轮速线时为静止**（见 §5） |
| `/chassis/estop` | `std_srvs/Trigger` | 锁存急停 |
| `/chassis/arm` | `std_srvs/Trigger` | 解除急停 |
| `/chassis/stop` | `std_srvs/Trigger` | 立即停车 |
| `/chassis/creep` | Action | 点动 |

关键参数（默认）：`max_speed_pct=50`、`k_linear=100`（v→%）、`k_angular=100`（ω→%）、
`cmd_timeout_s=0.3`、`v_per_pct=0.008`、`wheel_radius=0.088`、`wheelbase=0.750`、
`steer_rad_per_pct=0.005`。

## 4. 验证记录（2026-12-03）

| 测试 | 命令 | 结果 |
|---|---|---|
| 直行 20% | `/cmd_vel` `linear.x=0.2, angular.z=0` ×3s | ✅ `throttle_pct=20.0`，**车轮转动** |
| 转向 | `/cmd_vel` `angular.z=0.8` ×2s | ✅ `steer_pct=-80.0`（ROS +z=左），舵机打角 |
| 租约超时 | 停止发布后 | ✅ `leased=false`，自动停车 |
| `/scan` | `ros2 topic echo /scan --once` | ✅ LaserScan 正常 |
| `/chassis/state` | `ros2 topic echo` | ✅ 实时数据 |

**油门-速度标定实测（2026-12-03）**：

- `v=0.1` → 10%：**车轮不转**（低于电机启动阈值，文档 §7 的「15% 以下几乎不动」）
- `v=0.2` → 20%：车轮转动 ✅（低速测试的可用下限）
- `v=0.3` → 30%：可靠起步（慢速参考值）

> 结论：运动测试建议 v ≥ 0.2 m/s；需要更慢的稳定行走时按 §7 用 30% 基准再做 cm/s 标定。

## 5. 已知限制

1. **`/cmd_vel` 类型是 `TwistStamped`**：Nav2 / 常见 teleop 默认发 `Twist`，
   接入时需要桥接（例如 `twist_stamper` 节点）或用支持 stamped 的遥控方案。
2. **`/odom` 静止**：轮速反馈四线未接入（见 `chassis_control_verified.md` §9.1 决定），
   里程计不积分。恢复接线并标定 `pulses_per_rev` 后再启用。
3. `/chassis/state` 发布频率 1 Hz，采样时注意时效。
