# 底盘固件启动模式（Startup mode）与启动成功判据

> 本文回答两个问题：
> 1. **Immediate 模式和 Wait-for-Linux 模式有什么区别？**
> 2. **Immediate 模式下没有点阵动画，怎么判断板子启动成功了？**
>
> 记录日期：2026-12-02（loader 卡死事故当天整理）

---

## 1. 结论速览

| 问题 | 答案 |
|---|---|
| 108 颗 LED 点阵归谁驱动？ | **STM32 的 loader**（`matrixBegin/matrixPlay`，设备树节点 `LED_MATRIX_COUNTER`） |
| 为什么现在开机没有动画？ | 底盘固件编译时用了 **Immediate** 模式，loader 不等待、不播动画 |
| 没有动画是故障吗？ | **不是**。Immediate 模式下点阵不亮是正常状态 |
| 那怎么判断启动成功？ | 看 **小脑三件套**：`1209:ca01` 枚举 + router 连上 `ttySTM0` + RPC 回 `PONG`（见第 4 节） |
| 为什么选 Immediate？ | **安全**：Wait-for-Linux 模式下上电后 60~90 秒无 PWM 信号，底盘控制器「缺档位信号默认前进」，车可能自己动 |

---

## 2. 背景：双脑架构与 loader

VENTUNO Q 是双脑板：

- **大脑**：Qualcomm QRB2210（Ubuntu 24.04 / ROS 2 Jazzy），跑导航、视觉、`arduino-router`
- **小脑**：STM32H5F5，跑实时固件（50Hz PWM、超声、舵机、轮速）

小脑的 flash 布局：

| 地址 | 内容 | 说明 |
|---|---|---|
| `0x08000000` | **loader**（311,832 字节，来自 core 1.1.0 的 `firmwares/zephyr-arduino_ventuno_q_stm32h5f5xx.bin`） | 上电先跑它；负责点阵动画、USB CDC、加载 sketch、错误指示 |
| `0x08100000` | **sketch**（底盘固件，约 122KB） | 实际业务固件（`chassis_v3_sonar`） |

**关键事实：108 颗 LED 点阵是 loader 驱动的**（`matrixPlay()` 等符号在 loader 二进制里，
设备树有 `LED_MATRIX_COUNTER` 计数节点）。**sketch 不驱动点阵**。

> 注意区分：STM 区那 4 颗小 RGB 灯是**大脑侧**通过 I2C（`pca963x`）驱动的，和点阵不是一回事。

---

## 3. 三种 Startup mode 的区别

定义来自 core 的 `boards.txt`（`arduino:zephyr:ventunoq`）：

```
menu.wait_linux_boot=Startup mode
unoq.menu.wait_linux_boot.yes=Wait for Linux      → build.boot_mode=  (默认等待)
unoq.menu.wait_linux_boot.no=Immediate            → build.boot_mode=immediate
unoq.menu.wait_linux_boot.app=Wait for App        → build.boot_mode=app
```

| 模式 | FQBN 写法 | loader 行为 | 点阵动画 | 上电到出中位帧 |
|---|---|---|---|---|
| **Wait for Linux**（出厂默认） | `wait_linux_boot=yes`（不写即默认） | 等 Linux 的 `arduino-router` 连上（约 60~90 秒）再启动 sketch | ✅ 播放 logo→心跳→全闪 | 60~90 秒后 |
| **Immediate**（本项目选用） | `wait_linux_boot=no` | 上电 **~1 秒**直接启动 sketch，不等 Linux | ❌ 不播放 | ~1 秒 |
| Wait for App | `wait_linux_boot=app` | 等指定的 App 就绪后再启动 sketch | ✅ 等待期间播放 | 取决于 App |

> 补充：Immediate 模式下 sketch 自己仍会在 `Bridge.begin()` 里**阻塞等 Linux**——
> 区别在于「谁先等」：loader 不等（立即启动 sketch），sketch 先发 300ms 中位帧再等 router。

### 为什么选 Immediate？（2026-11-01 定案）

底盘控制器有一个已知危险特性（实测记录见 `chassis_loader_red_led_incident.md` §8）：

- **缺档位信号（D6）时默认是前进**，不是停止；
- 无信号 ≠ 停，必须持续给 1500µs 中位帧才会停。

Wait-for-Linux 模式下，上电后的 60~90 秒里 STM32 还没启动 sketch，
三路 PWM（D3/D5/D6）没有任何输出 → 底盘控制器可能按「缺信号 = 前进」动作。
**Immediate 模式把这段无保护窗口从 60~90 秒压缩到约 1 秒**，是安全设计，不是随便选的。

**代价**：loader 不等待 → 不播放点阵动画。点阵变暗是正常现象。

---

## 4. Immediate 模式下如何判断「启动成功」

不要看点阵。分两层检查：

### 4.1 大脑（Linux 侧）

| 检查 | 命令 / 现象 | 通过标准 |
|---|---|---|
| 风扇 | 目视 | 转（说明 PMIC/SoC 上电） |
| 网络 | `ping bohnuno.local` 或 `ssh ventuno` | 能连上 |
| 系统 | `uptime` | 时间在累计、无反复重启 |
| VNC | `vnc://192.168.2.2:5902` | 能进 XFCE 桌面（终端窗口） |

### 4.2 小脑（STM32 侧）—— 三件套

```bash
# 在板子上执行（或 ssh ventuno 后执行）
lsusb | grep 1209                       # ① 期望：Bus ... ID 1209:ca01
ls /dev/ttySTM0                         # ② 期望：存在（→ ttyACM0）
journalctl -u arduino-router -b | grep "Opened serial"   # ③ 期望：Opened serial connection serial=/dev/ttySTM0
```

```bash
# ④ 终极验证：RPC ping（脚本见 docs 或附录）
sudo python3 /tmp/rpc_ping.py          # 期望：b'...PONG'
```

四项全过 = 小脑固件在跑、Linux↔router↔串口↔MCU 全链路正常。

> **反例对照**：2026-12-02 事故时，小脑的表现是「lsusb 无 1209、无 ttySTM0、点阵不亮」。
> 注意「点阵不亮」单独出现**不能**作为故障判据（Immediate 模式本来就不亮），
> 必须配合 1209 和 router 状态一起看。

---

## 5. LED 点阵的硬件验证方法（不影响底盘固件结论）

如果想单独验证点阵硬件是否完好（比如怀疑引脚损坏），用 core 自带的例子：

```bash
# 依赖：ArduinoGraphics 库
arduino-cli lib install ArduinoGraphics

# 例子：重播开机动画，并写回 loader 的 bootanimation 分区
cp -r ~/.arduino15/packages/arduino/hardware/zephyr/1.1.0/libraries/Arduino_LED_Matrix/examples/Reflash_Bootanimation \
      ~/01_MyProject/PickOrangeDummy/firmware/matrix_boot_anim
mv .../matrix_boot_anim/Reflash_Bootanimation.ino .../matrix_boot_anim/matrix_boot_anim.ino

# 烧录（会临时替换底盘固件；测完记得烧回）
bash scripts/flash_chassis.sh matrix_boot_anim

# 观察：点阵应播放开机动画两遍 → 最后常亮 "OK :)"
# 测完恢复底盘固件：
bash scripts/flash_chassis.sh chassis_v3_sonar
```

**2026-12-02 实测结果**：点阵播放动画正常、显示 `OK :)` → 点阵硬件与 STM32 相关引脚完好。

---

## 6. 2026-12-02 事故记录（loader 卡死）

| 项 | 内容 |
|---|---|
| 现象 | 上电后点阵不亮、Linux 侧也无法启动（网口无链路）；小脑时好时坏（偶发一次黄绿/舵机抖动） |
| 定位 | SWD 检查：STM32 芯片活着、sketch 内容完好（0x08100000 头合法、122,672 字节），但 **loader 卡死**（PC 冻结在 loader 区 0x0801dc58，两次采样不动） |
| 根因 | loader 固件损坏（flash 内容异常）。诱因最可能是**异常断电 / 带电插拔信号线**，无法进一步确证 |
| 恢复 | EDL 重刷 Linux 侧（大脑）+ 仅重写 STM32 loader（311,832 字节）+ 官方复位序列 |
| 验证 | 冷启动两次：`1209:ca01` 枚举、router 连 `ttySTM0`、RPC `PONG` 全部通过 |
| 教训 | ① 关机再断电；② 接/拔任何信号线前，板子和小车电源两头断电；③ 轮速线接前量电平 ≤3.3V |

> 完整救援流程参考：`docs/chassis_control_verified.md`（烧录/复位规范、`flash_chassis.sh`）
> 与 `docs/chassis_loader_red_led_incident.md`（loader 错误灯节奏、SWD 诊断步骤）。

---

## 7. 快速参考

| 操作 | 命令 |
|---|---|
| 编译 + 烧录底盘固件 | `cd ~/01_MyProject/PickOrangeDummy && bash scripts/flash_chassis.sh chassis_v3_sonar`（**不需要 sudo**，用户要在 `gpiod` 组） |
| 烧录中位待机固件（安全态） | `bash scripts/flash_chassis.sh chassis_neutral` |
| 查小脑是否在线 | `lsusb \| grep 1209` |
| 查 router 日志 | `journalctl -u arduino-router -b --no-pager \| tail` |
| RPC ping | `sudo python3 /tmp/rpc_ping.py`（脚本内容见下） |

RPC ping 脚本（`/tmp/rpc_ping.py`）：

```python
import socket
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.connect("/var/run/arduino-router.sock")
s.sendall(bytes([0x94, 0x00, 0x02, 0xa4]) + b"ping" + bytes([0x90]))
s.settimeout(3)
print(repr(s.recv(4096)))   # 期望包含 b"PONG"
```

> 该脚本需要访问 `/var/run/arduino-router.sock`（root:arduino-router 0660），因此用 sudo 运行。
