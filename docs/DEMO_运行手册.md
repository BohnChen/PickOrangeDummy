# 套果 Demo 运行手册（2026-12-04）

> 适用：VENTUNO Q 板子 + Dummy 机械臂（D435i 视觉）+ 小车遥控。
> 本 demo 不控制底盘（遥控器手动开），只在发现稳定橘子时自动套果+倒料。

---

## 1. 开机后启动 demo（3 步）

```bash
ssh ventuno                     # 192.168.2.2
cd ~/01_MyProject/PickOrangeDummy
./scripts/start_demo.sh         # 一键启动（tmux 会话 demo，日志 /tmp/demo.log）
```

- 实时看日志：`tail -f /tmp/demo.log`
- 进入会话：`tmux attach -t demo`（退出：`Ctrl-B` 然后 `d`）
- 停止并收臂：`./scripts/stop_demo.sh`

**启动前检查**（脚本会自动检查机械臂串口；相机在运行时自动识别）：
- 机械臂驱动板电源开、USB-C 数据线插好
- D435i / Astra 的 USB 插好

---

## 2. 电池供电跑一遍

1. **先收工再断电**：`./scripts/stop_demo.sh`（机械臂回 REST + 失能）
2. 关板子：`sudo shutdown -h now`
3. 断开电源适配器，接电池
4. 上电 → 等板子启动（约 1 分钟）→ `ssh ventuno`
5. 启动：`./scripts/start_demo.sh`

> 注意：电池供电时电压可能略低，若相机枚举失败，重新插拔相机 USB 或重跑 `start_demo.sh`。

---

## 3. 演示模式（外接屏 / VNC）

```bash
# VNC 屏幕（远程看；默认）
./scripts/start_visual.sh

# 物理 HDMI 外接屏
DISPLAY=:1024 ./scripts/start_visual.sh
```

会启动三个窗口（tmux `visual` 会话）：
1. **demo**（`--ros` 模式，发布 `/joint_states`）
2. **RViz**：机械臂模型实时跟随（`config/demo.rviz`）
3. **双相机画面（2×2）**：
   - 左上 D435i RGB（叠加柑橘识别框 + base_link 坐标）
   - 右上 D435i 深度（JET 伪彩色，0~1.2m）
   - 左下 Astra RGB
   - 右下 Astra 深度（JET 伪彩色）

> 2×2 需要 Astra 的 Orbbec ROS 驱动（`start_visual.sh` 已自动启动，提供 `/camera/color/image_raw` + `/camera/depth/image_raw`）。
> D435i 两格由 demo（`--ros`）发布；demo 未运行时这两格为空。

> RViz 需要 `robot_state_publisher` + `/joint_states`；demo 的 `--ros` 已内置镜像发布。
> 相机画面是 v4l2 直采（不依赖 librealsense / ROS 相机驱动）。
>
> 注：RViz 里的机械臂模型用的是 **简化碰撞盒网格**（dummyarm_description 的 ATF 特殊 STL
> 无法被 RViz 解析，改用 dummyarm_cad_description 的标准碰撞 STL，scale=0.01）。
> 模型外形是方块近似，但尺寸/关节运动与实际一致。

---

## 4. 套果流程（当前版本）

1. 你遥控开车；目标不稳定时不会触发
2. 停稳后橘子稳定 10 帧（2cm 容差）→ 自动：
   - 先规划（IK，~10-17s）
   - 回 HOME (0,0,90,0,0,当前J6)
   - 套果：罩口越过果心 5cm（速度 25°/s）
   - 带果抬到**倒料预备位**（`config/discharge_pose.json`）
   - **J4 -82° 翻转**
   - **抬升-回落 ×3**（J2 +8°，顺序指令队列）
   - 停 2 秒 → 回 REST
3. 目标从视野消失 2 秒后重新待命（你开去下一颗）

**关键参数**（改完重启 demo 生效）：
| 文件 | 内容 |
|---|---|
| `config/discharge_pose.json` | 倒料预备位关节角、J4 翻转角 -82° |
| `config/j6_blade.json` | 刀片全开参考（-3.52°，仅参考） |
| `scripts/demo_enclosure.py` 顶部 | 套果深度 5cm、抖动幅度/次数、稳定帧数 |

---

## 5. 常见问题

| 现象 | 处理 |
|---|---|
| 机械臂不动、日志显示"指令未生效" | 固件自动失能：脚本会自动 START 重试；连续失败则检查驱动板电源/USB |
| 串口设备消失（`/dev/serial/by-id/*REF*` 没了） | USB 掉线：拔插机械臂 USB-C 数据线（不必断电机电源）；仍不行则驱动板断电重启 |
| 相机画面无输出 | `v4l2-ctl --list-devices` 确认节点；重新插拔相机 USB；脚本会自动按 USB VID 找节点 |
| 套果位置偏 | 检查手眼标定 `config/calibration/2026-12-03_handeye/`（T 会被自动复制到 /tmp/opencode） |
| J6 读数异常 | 断电后 J6 参考重置（上电位置=零点）：按 `docs/safety_and_incidents.md` §8.6 用小步重新定基准 |
| RViz 打不开 | 确认 DISPLAY（`:2`=VNC / `:1024`=HDMI），`echo $DISPLAY` |

---

## 6. 安全底线

- 机械臂动作时人不在工作区；手不碰刀片
- 失能只在 REST 折叠位执行（`stop_demo.sh` 已按此流程）
- 固件 `!START`/`!DISABLE` 回包不可靠，**以关节是否真的动/人的手感为准**
- 急停：驱动板断电（必要时）
