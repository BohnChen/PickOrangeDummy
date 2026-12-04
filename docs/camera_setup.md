# 相机驱动部署与验证（2026-12-03，EDL 重刷后重新部署）

> 适用：VENTUNO Q 出厂镜像（Ubuntu 24.04 / ROS 2 Jazzy）重刷后重新部署双相机。
> 两台相机同时在线：Astra Pro Plus（`/camera/*`）+ RealSense D435i（`/d435i/*`）。

---

## 1. RealSense D435i

### 安装（apt，一条命令）

```bash
sudo apt install -y ros-jazzy-realsense2-camera
```

### 启动

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=d435i camera_namespace:=d435i \
  rgb_camera.color_profile:=640x480x30 \
  depth_module.depth_profile:=640x480x30 \
  align_depth.enable:=true
```

### 话题（注意是双层命名空间，与旧配置一致）

| 话题 | 说明 |
|---|---|
| `/d435i/d435i/color/image_raw` | 彩色 |
| `/d435i/d435i/aligned_depth_to_color/image_raw` | 对齐深度 |

### 2026-12-03 实测

- 彩色 ~10 Hz、深度 ~8 Hz（启动初期测量；稳定值待后续标定）
- USB3 直连（Bus 002, 5000M）
- UVC 直采节点：`/dev/video6`（彩色）

---

## 2. Astra Pro Plus（Orbbec）

### 关键前提（历史坑，务必遵守）

**Astra Pro Plus 只支持 OrbbecSDK v1.x + `OrbbecSDK_ROS2` main 分支。**
- apt 的 `ros-jazzy-orbbec-camera` 是 v2 版，**不支持 Astra Pro Plus，装了也没用**；
- `v2-main` 分支同样不支持（OpenNI 协议设备被移除）。

### 安装步骤

```bash
# 1) 依赖
sudo apt install -y libgflags-dev nlohmann-json3-dev \
  ros-jazzy-image-transport ros-jazzy-image-transport-plugins ros-jazzy-compressed-image-transport \
  ros-jazzy-image-publisher ros-jazzy-camera-info-manager ros-jazzy-diagnostic-updater \
  ros-jazzy-diagnostic-msgs ros-jazzy-statistics-msgs ros-jazzy-backward-ros libdw-dev

# 2) 源码（main 分支）+ SDK 预编译包（linux_arm64）
mkdir -p ~/ros2_ws_orbbec/src
cd ~/ros2_ws_orbbec/src
# OrbbecSDK_ROS2 main 分支解压为 OrbbecSDK_ROS2/
# SDK: OrbbecSDK_C_C++_v1.10.37_20260707_3f75820_linux_arm64_release.zip

# 3) 把 SDK 放进 wrapper 期望的位置（CMake 自动找 SDK/lib/arm64）
mkdir -p OrbbecSDK_ROS2/orbbec_camera/SDK
cp -r <SDK解压目录>/SDK/lib <SDK解压目录>/SDK/include OrbbecSDK_ROS2/orbbec_camera/SDK/

# 4) udev 规则
cd OrbbecSDK_ROS2/orbbec_camera/scripts
sudo bash install_udev_rules.sh
sudo udevadm control --reload-rules && sudo udevadm trigger

# 5) 编译（Release）
cd ~/ros2_ws_orbbec
source /opt/ros/jazzy/setup.bash
colcon build --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 启动与话题

```bash
source ~/ros2_ws_orbbec/install/setup.bash
ros2 launch orbbec_camera astra_pro_plus.launch.py
```

| 话题 | 说明 |
|---|---|
| `/camera/color/image_raw` | 彩色 |
| `/camera/depth/image_raw` | 深度 |

### 2026-12-03 实测

- 彩色/深度均正常出流；外参/静态 TF 正常发布
- **已知限制（历史结论）**：Astra 深度近距盲区 <0.6 m（更近直接丢帧为 0），
  避障阈值按 1.2/0.8 m 设计（见 `architecture_v2.md` §11.2）。
- 编译耗时：约 3 分钟（3 包）

---

## 3. 快速自检命令

```bash
# 设备层
lsusb | grep -E "2bc5|8086"        # 2bc5=Orbbec, 8086=RealSense
ls /dev/video*

# ROS 层（先 source 对应工作区）
ros2 topic list | grep -E "camera"
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /d435i/d435i/aligned_depth_to_color/image_raw
```

> 注意：Astra 与 RealSense 同时启动时，RealSense 必须带命名空间（`d435i`），
> 否则两者会撞在 `/camera`。

---

## 4. 已知问题：librealsense ROS 驱动帧率异常（2026-12-04）

- **现象**：`ros-jazzy-realsense2-camera`（v4.59.1 / libRS 2.59.1）帧率暴跌——
  彩色/深度 0.2~3 fps（开 `align_depth` 时更差），偶发 `uvcvideo ... Non-zero status (-71)`；
  重启驱动/相机后时好时坏，不可用。
- **根因**：libRS 的 V4L2 后端读不了 UVC metadata 节点：
  `ERROR ... (backend-v4l2.cpp) Metadata node for uvc device: id- /dev/videoX`。
  同样的硬件用 `v4l2-ctl` 直采完全正常。
- **实测**：`v4l2-ctl` 彩色 + 深度双流同时 **~29 fps**（640x480）。
- **绕过方案**：`scripts/v4l2_pick_test.py`——v4l2-ctl 管道直采 + HSV 检测 + 深度投影 + IK 规划。

### v4l2 直采要点

- 彩色节点：`/dev/video1`（YUYV 640x480）
- 深度节点：`/dev/video0`（Z16 640x480，单位 mm）
- ⚠️ **USB 重新枚举后视频节点号会变**，务必用 `v4l2-ctl --list-devices` 确认
- 用法：`python3 scripts/v4l2_pick_test.py`（规划）/ `--go`（执行）
- 内参（2026-12-04 读取）：
  彩色 fx/fy=606.37/606.46, cx/cy=321.47/238.46；
  深度 fx/fy=388.46, cx/cy=323.07/240.68；
  深度→彩色外参平移 ≈ [0.01467, 0.00003, 0.00047] m

