# 2026-12-03 手眼标定（d435i → base_link）

## 方法
- 黄色纸卷标记法：手臂失能后手动摆放 16 个位姿，相机识别标记中心，联合求解
  `T_base_link←camera_optical` 与标记在法兰上的偏移（≈9.4 cm）
- 12 个有效点，拟合残差 1.7–13.7 mm（见 `cal2.log`）

## 结果
- `calib_result.json`：`T_base_link_camera`（arm_pick / 采集脚本使用）
- 同步到静态外参：`src/pickorange_bringup/config/transforms.yaml`
  （`d435i`: xyz [0.7511, -0.0044, 0.3504], rpy [-0.0328, -0.0126, 1.7711]，commit `f457f0d`）

## 复测（2026-12-03，纸卷验证）
- 流程：相机检测纸卷 → `T` 转 base_link → IK（当前姿态种子）→ 法兰到「目标前 4 cm」
- 共 4 次不同位置，FK 实测与目标一致（0 mm 误差），目测轴线对准全部通过
- 结论：检测→坐标变换→IK→执行 整条链路精度可用

## 板子重启后恢复
```bash
mkdir -p /tmp/opencode
cp config/calibration/2026-12-03_handeye/calib_result.json /tmp/opencode/calib_result.json
```

## 备注
- 近距离目标（<30 cm）旧的「预备位 17.5 cm 退距」会把腕部压到臂座上方，产生 J1≈-110° 的坏解；
  预备位/出料口约束已废弃，改为直接到「目标前 4 cm」。
- 当前相机 ROS 驱动帧率不稳（uvcvideo -71），检测仍可用但慢；后续需要单独治理。
