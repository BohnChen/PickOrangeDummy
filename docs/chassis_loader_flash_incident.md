# 新板子出厂 loader 与 core 1.1.0 sketch 不兼容（2026-12-01）

> 现象：烧录 `chassis_v3_sonar` 到**新 VENTUNO Q** 的板载 STM32H5，
> flash 写入 + 校验全部通过，但 MCU 的 USB CDC（`1209:ca01`）**完全不枚举**，
> RouterBridge 连不上，`ping` 报 `method not available`。
> 结论：**出厂 loader 不认 core 1.1.0 编译的 sketch**。把 core 自带的 loader
> 也写进去（配合官方复位序列）后立即恢复。本文记录证据链与必须遵守的烧录步骤。

---

## 1. 现象与时间线

| 时间 | 事件 |
|---|---|
| 2026-12-01 | 新板子首次烧录 `chassis_v3_sonar`：`wrote 116768 bytes` + `verified 116756 bytes`，但 USB 不枚举 |
| 同上 | 重烧一次，结果完全相同（排除偶发） |
| 同上 | 检查 openocd 日志：CPU halt 时 `pc=0x08007dac`（loader 区），写地址 `0x08100000` 与分区表一致 |
| 同上 | 用 core 自带 loader（`firmwares/zephyr-arduino_ventuno_q_stm32h5f5xx.bin`）写 `0x08000000` + 官方复位序列 → **MCU 立即枚举，sketch 正常运行** |

## 2. 根因

1. 烧录脚本（旧版）只写 **sketch**（`0x08100000`），从不写 **loader**（`0x08000000`）。
   旧板子能跑，是因为旧板子的 loader 之前已被更新到与 1.1.0 sketch 兼容的版本；
   新板子的**出厂 loader 版本过旧**，验证 sketch 头失败 → loader 报错、
   USB CDC 不枚举（与 `chassis_loader_red_led_incident.md` 的「3 短闪」同源，
   但这次连灯态都未必出现，因为 loader 直接走失败路径）。
2. 复位序列也应以 core 官方 `flash_sketch.cfg` 为准：
   `resume` + `mww 0x40036400 0xCAFFEEEE` + `mww 0xE000EDF0 0xA05F0000`，
   而非单独的 `SYSRESETREQ`。

## 3. 正确烧录流程（已固化进 `scripts/flash_chassis.sh`）

每次烧录 sketch 的同时：

1. 校验 loader：`flash verify_image <loader> 0x08000000 bin`
2. 校验失败才写：`flash write_image erase <loader> 0x08000000 bin`（loader 取自已安装
   core 的 `~/.arduino15/packages/arduino/hardware/zephyr/1.1.0/firmwares/zephyr-arduino_ventuno_q_stm32h5f5xx.bin`）
3. 官方复位序列：`reset halt` → `resume` → `sleep 100` →
   `mww 0x40036400 0xCAFFEEEE` → `mww 0xE000EDF0 0xA05F0000` → `shutdown`
4. 成功判据不变：`lsusb -d 1209:ca01` 重新枚举

## 4. 以后必须遵守

- **新板子 / 换 core 版本后第一次烧录，必须走 loader 校验+补写**（脚本已自动处理）。
- 只写 sketch 不写 loader 的旧习惯在新板子上必然复现本事故。
- 判断标准：写入校验都过但 USB 不枚举 = 先怀疑 loader/sketch 版本不匹配，
  而不是接线、信号或 sketch 代码。
