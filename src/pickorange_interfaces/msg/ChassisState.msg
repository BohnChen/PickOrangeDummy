# 底盘状态（chassis_node 发布，20 Hz）
#
# 语义对齐 firmware/chassis_v2_atomic：
#   - 固件是「租约」模型：任何指令把租约续到 now + 300 ms，过期立即硬停
#   - estop 是固件内「锁存」：置位后一切运动指令返回 false，必须显式 arm()
#   - brake() 不存在；STOP = 三路 1500 µs 中位 = 滑行

int8 MODE_STOP  = 0
int8 MODE_FWD   = 1
int8 MODE_REV   = 2
int8 MODE_FAULT = 3

int8 mode

float32 throttle_pct         # -100..100（负数 = 倒车）
float32 steer_pct            # -100..100（**正 = 右**，与 ROS angular.z 相反）

bool leased                  # 租约当前是否有效
float32 lease_remaining_s    # 距硬停还有多久（> 0.3 说明指令没跟上）

bool estop_latched           # 固件锁存急停是否置位
uint32 wd_stops              # 看门狗强制停车累计次数（判断链路是否在抖）
uint32 stop_calls            # 显式 stop() 累计次数

float32 battery_v            # 0.0 = 未接电压采样（需硬件 ADC 分压，见架构 §3.8）

uint32 cmd_seq               # 已接受的指令序号（用于丢弃过期指令）

# ---- v3.1 固件新增（2026-12-01）----
float32 wheel_lf_hz          # 四轮轮速（霍尔脉冲频率）
float32 wheel_rf_hz
float32 wheel_lr_hz
float32 wheel_rr_hz

float32 sonar_angle_deg      # 传感器头当前角度（0=右 90=前 180=左，实测）
float32 sonar_range_mm       # 最近一次测距
bool sonar_valid
bool sonar_scan_active       # 自动扫描是否在跑

bool avoid_active            # 侧向避障转向是否生效
float32 avoid_steer_pct      # 生效的避障转向值
float32 side_l_mm            # 左侧分桶读数（0=无）
float32 side_r_mm            # 右侧分桶读数（0=无）
