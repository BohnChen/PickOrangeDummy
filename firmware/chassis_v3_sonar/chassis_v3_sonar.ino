#include <Arduino.h>
#include <Arduino_RouterBridge.h>
#include <zephyr/drivers/pwm.h>

/* 底盘控制固件 v3.1 —— v3 + 四轮轮速反馈 + 慢速侧向避障转弯
 *
 * v3 基线（相对 v2 只加了「传感器头」，底盘逻辑一行没动）：
 *   底盘 3 路 50Hz PWM：D3 油门 / D5 转向 / D6 档位
 *   舵机 1 路 50Hz PWM：D9   （9G micro servo，500–2500us ↔ 0–180°）
 *   HC-SR04：Trig=D10, Echo=D11
 *
 * v3.1 新增：
 *   1. 轮速反馈：D2/D4/D7/D8 四路脉冲计数（中断），每 200ms 折算 Hz，
 *      RPC `wheel_speeds` 上报 lf/rf/lr/rr。轮子↔引脚映射先按接线约定，
 *      以架空实测为准（哪个轮转哪个数变，就是哪个）。
 *   2. 侧向避障转弯（RPC `sonar_avoid` 开关，默认关）：
 *      慢速前进（0<thr≤30%）时，扫描读数按舵机角分桶（≤82°左 / ≥98°右）；
 *      任一侧 < enter_mm 且比另一侧更近 → 输出固定反方向转向（默认 ±40%），
 *      退出带回差（> exit_mm）。前向刹车（sonar guard）优先级更高。
 *
 * 电平说明（重要）：
 *   HC-SR04 由 +3V3 供电，Echo 输出不会超过 3.3V，因此**不需要分压**。
 *   轮速信号线在接线前必须确认电平 ≤3.3V（5V/12V 需分压），
 *   否则会损坏 MCU 引脚。
 *
 * 为什么不用 pulseIn()：
 *   pulseIn 会阻塞最多 1s，会把 50Hz PWM 帧拉长到失控。
 *   这里用手写的有界轮询（≤12ms），只在「发完一帧之后的空闲窗口」里做，
 *   12ms × 171.5 m/s ÷ 2 ≈ 2.06m 的有效量程，足够补 0.2–2m 的盲区。
 */

// ---------------- 引脚 ----------------
static const int PIN_THR   = D3;
static const int PIN_STEER = D5;
static const int PIN_GEAR  = D6;
static const int PIN_SERVO = D9;
static const int PIN_TRIG  = D10;
static const int PIN_ECHO  = D11;

// 轮速反馈（4 轮霍尔/脉冲信号线）
static const int PIN_WH_LF = D2;   // 左前（映射以架空实测为准）
static const int PIN_WH_RF = D4;   // 右前
static const int PIN_WH_LR = D7;   // 左后
static const int PIN_WH_RR = D8;   // 右后

// ---------------- 常量 ----------------
static const uint16_t US_MIN  = 1000;
static const uint16_t US_MID  = 1500;
static const uint16_t US_MAX  = 2000;
static const uint16_t GEAR_FWD = 1000;
static const uint16_t GEAR_REV = 1500;

static const uint32_t FRAME_US = 20000;
static const uint16_t GAP_US   = 200;

static const uint32_t LEASE_MS      = 300;
static const uint16_t SHIFT_HOLD_MS = 300;
static const int16_t  SLEW_STEP_PCT = 1;
static const int16_t  DEADBAND_PCT  = 3;
static const int16_t  THR_US_PER_PCT = 5;
static const int16_t  STEER_MAX_US   = 400;

// 舵机脉宽范围（9G micro servo）
// 实测（2026-12-01）：2500us 会堵转（嗡嗡声，内部机械止点），
// 上限收到 2350us；下限 500us 实测可正常到左极端。
static const uint16_t SERVO_MIN_US = 500;
static const uint16_t SERVO_MAX_US = 2350;

// 超声
static const uint32_t SONAR_PERIOD_MS  = 200;   // 触发周期
static const uint32_t SONAR_LISTEN_US  = 12000; // 单次最大监听，≈2.06m
static const uint32_t SONAR_TRIG_US    = 10;

// ---------------- 底盘状态 ----------------
static volatile int16_t  g_tgtThr   = 0;
static volatile int16_t  g_tgtSteer = 0;
static volatile uint32_t g_leaseMs  = 0;
static volatile bool     g_leased   = false;

static int16_t  g_outThr   = 0;
static int16_t  g_outSteer = 0;
static int8_t   g_dir      = 0;
static uint32_t g_shiftUntilMs = 0;

static uint32_t g_wdStops   = 0;
static uint32_t g_stopCalls = 0;
static volatile bool g_latched = false;

// ---------------- 传感器头状态 ----------------
static uint16_t g_servoUs = US_MID;      // 1500 = 90°
static int16_t  g_servoAngle = 90;      // 0..180（int8_t 会溢出！）

static bool     g_scanning   = false;
static int16_t  g_scanMin = 0, g_scanMax = 180, g_scanStep = 15;
static uint16_t g_scanDwellMs = 300;
static uint32_t g_nextScanMs = 0;
static int8_t   g_scanDir = 1;                    // 匀速扫描方向
static const uint32_t SCAN_SMOOTH_MS = 30;        // 自动模式：每 30ms 走 1°，≈33°/s 匀速

static bool     g_autoScan = false;     // 默认关闭自动扫描，等待系统主控启动后再统一起动
static bool     g_sonarGuard = true;    // 近距自动停车保护
static uint16_t g_sonarGuardBaseMm = 250;
static uint16_t g_sonarThrPerPct   = 5; // 每 1% 油门增加的刹车距离
static uint32_t g_sonarStops = 0;

static uint32_t g_lastPingMs = 0;
static uint16_t g_sonarMm = 0;
static bool     g_sonarValid = false;
static uint16_t g_sonarRiseUs  = 0;     // 0 = 回波从未拉高
static uint16_t g_sonarWidthUs = 0;     // 回波宽度

// ---------------- 轮速反馈状态 ----------------
static volatile uint32_t g_whCnt[4] = {0, 0, 0, 0};   // 中断累加
static uint32_t g_whLast[4] = {0, 0, 0, 0};
static int32_t  g_whHz[4]   = {0, 0, 0, 0};           // 最近一次折算
static uint32_t g_whSampleMs = 0;
static const uint32_t WH_SAMPLE_MS = 200;

// ---------------- 侧向避障转弯状态 ----------------
static bool     g_avoidOn    = false;     // 默认关，Linux 侧统一开
static uint16_t g_avoidEnterMm = 400;     // 2026-12-01 按需求提到 40cm（防撞墙）
static uint16_t g_avoidExitMm  = 500;
static int16_t  g_avoidSteerPct = 40;
static int16_t  g_avoidSteer  = 0;        // 当前生效的避障转向（0=无）
static uint16_t g_sideLMm = 0, g_sideRMm = 0;   // 0 = 无读数
static uint32_t g_sideLMs = 0, g_sideRMs = 0;   // 上次刷新时间
static const uint32_t SIDE_STALE_MS = 1500;     // 读数保鲜期

static uint32_t nextFrameUs = 0;

// ---------------- 工具 ----------------
static int16_t clampPct(int v) {
  if (v >  100) return  100;
  if (v < -100) return -100;
  return (int16_t)v;
}
static uint16_t clampUs(int32_t v) {
  if (v < (int32_t)US_MIN) return US_MIN;
  if (v > (int32_t)US_MAX) return US_MAX;
  return (uint16_t)v;
}
static int16_t approach(int16_t cur, int16_t tgt, int16_t step) {
  if (cur < tgt) return (int16_t)((tgt - cur <= step) ? tgt : cur + step);
  if (cur > tgt) return (int16_t)((cur - tgt <= step) ? tgt : cur - step);
  return cur;
}

// ---------------- 帧生成（4 路）----------------
static inline void pulse(int pin, uint16_t us) {
  digitalWrite(pin, HIGH);
  delayMicroseconds(us);
  digitalWrite(pin, LOW);
}
static inline void waitFrame() {
  while ((int32_t)(micros() - nextFrameUs) < 0) { /* spin */ }
  nextFrameUs += FRAME_US;
  if ((int32_t)(micros() - nextFrameUs) > 0) nextFrameUs = micros() + FRAME_US;
}
// 注意：舵机走硬件 PWM，不在这里发；发帧只剩 3 路 → 5.1ms，留给超声的窗口更大
// 2026-12-01：发帧进临界区（关中断）。轮速线噪声中断会拉宽脉冲，
// 实测导致油门误动（车轮偶发自转）与转向震荡。帧最长 ~6.2ms，
// 对 ≤200Hz 的轮速信号最多丢 1 个边沿，可接受。
static void sendFrame(uint16_t thrUs, uint16_t steerUs, uint16_t gearUs) {
  noInterrupts();
  pulse(PIN_THR,   thrUs);   delayMicroseconds(GAP_US);
  pulse(PIN_STEER, steerUs); delayMicroseconds(GAP_US);
  pulse(PIN_GEAR,  gearUs);
  interrupts();
}

// ---------------- 超声测距（有界阻塞，只在空闲窗口用）----------------
static void sonarMeasureOnce() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(SONAR_TRIG_US);
  digitalWrite(PIN_TRIG, LOW);

  // 等回波起始（最多 ~1ms，HC-SR04 应答很快）
  uint32_t t0 = micros();
  while (digitalRead(PIN_ECHO) == LOW && (micros() - t0) < 3000) { }
  if (digitalRead(PIN_ECHO) == LOW) {          // 没起来：接线/供电/触发问题
    g_sonarValid = false;
    g_sonarRiseUs = 0;
    g_sonarWidthUs = 0;
    return;
  }
  uint32_t rise = micros();
  g_sonarRiseUs = (uint16_t)(rise - t0);
  while (digitalRead(PIN_ECHO) == HIGH && (micros() - rise) < SONAR_LISTEN_US) { }

  uint32_t width = micros() - rise;
  g_sonarWidthUs = (uint16_t)(width > 65000 ? 65000 : width);
  if (width >= SONAR_LISTEN_US) {             // 超时 = 无回波/太远
    g_sonarValid = false;
    g_sonarMm = 0;
    return;
  }
  // 声速 ≈ 343 m/s → 1cm ≈ 58us（往返），mm = width_us * 343 / 2 / 1000
  uint32_t mm = (width * 343u) / 2000u;
  if (mm < 20 || mm > 2500) {
    g_sonarValid = false;
    g_sonarMm = 0;
  } else {
    g_sonarMm = (uint16_t)mm;
    g_sonarValid = true;
  }
}

// ---------------- 轮速反馈 ----------------
// 轮速线是长信号线，静止时实测有共模噪声突发（四路同时跳 10-15 个计数），
// 既污染里程计，又会打断 50Hz 帧让转向舵机抽动。两道对策：
//   1. ISR 内 2ms 去抖（真实轮速 ≤200Hz，间隔 ≥5ms，噪声多为高频突发）
//   2. sendFrame 关中断发帧（见下）
static const uint32_t WHEEL_DEBOUNCE_MS = 2;

static void isrWhLf() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if ((uint32_t)(now - last) < WHEEL_DEBOUNCE_MS) return;
  last = now;
  g_whCnt[0]++;
}
static void isrWhRf() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if ((uint32_t)(now - last) < WHEEL_DEBOUNCE_MS) return;
  last = now;
  g_whCnt[1]++;
}
static void isrWhLr() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if ((uint32_t)(now - last) < WHEEL_DEBOUNCE_MS) return;
  last = now;
  g_whCnt[2]++;
}
static void isrWhRr() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if ((uint32_t)(now - last) < WHEEL_DEBOUNCE_MS) return;
  last = now;
  g_whCnt[3]++;
}

static void wheelSpeedInit() {
  pinMode(PIN_WH_LF, INPUT_PULLUP);
  pinMode(PIN_WH_RF, INPUT_PULLUP);
  pinMode(PIN_WH_LR, INPUT_PULLUP);
  pinMode(PIN_WH_RR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_WH_LF), isrWhLf, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_WH_RF), isrWhRf, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_WH_LR), isrWhLr, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_WH_RR), isrWhRr, RISING);
  g_whSampleMs = millis();
}

static void wheelSpeedTick(uint32_t nowMs) {
  if ((int32_t)(nowMs - g_whSampleMs) < (int32_t)WH_SAMPLE_MS) return;
  uint32_t el = nowMs - g_whSampleMs;
  g_whSampleMs = nowMs;
  for (int i = 0; i < 4; i++) {
    uint32_t c = g_whCnt[i];
    uint32_t d = c - g_whLast[i];
    g_whLast[i] = c;
    g_whHz[i] = (int32_t)((uint64_t)d * 1000u / el);   // 脉冲/秒
  }
}

// ---------------- 停车 ----------------
static void hardStop();   // 前向声明

// 近距保护：只有前进方向需要（超声波朝前，倒车看不到后面）
static uint16_t sonarGuardMm() {
  int16_t t = (g_outThr < 0) ? (int16_t)(-g_outThr) : g_outThr;
  return (uint16_t)(g_sonarGuardBaseMm + g_sonarThrPerPct * t);
}

static void sonarGuardTick() {
  if (!g_sonarGuard || !g_sonarValid) return;
  if (g_outThr <= 0) return;                       // 只在前进时生效
  if (g_sonarMm < sonarGuardMm()) {
    hardStop();
    g_sonarStops++;
  }
}

static void hardStop() {
  g_leased = false; g_tgtThr = 0; g_tgtSteer = 0;
  g_outThr = 0; g_outSteer = 0; g_dir = 0;
  g_avoidSteer = 0;                       // 停车即退出避障转向
}
static void renewLease(int thr, int steer) {
  g_tgtThr = clampPct(thr); g_tgtSteer = clampPct(steer);
  g_leaseMs = millis() + LEASE_MS; g_leased = true;
}

// ---------------- 控制层 ----------------
static void updateOutputs(uint32_t nowMs) {
  if (g_leased && (int32_t)(nowMs - g_leaseMs) >= 0) { hardStop(); g_wdStops++; }

  int16_t tgtThr   = g_leased ? g_tgtThr   : 0;
  int16_t tgtSteer = g_leased ? g_tgtSteer : 0;

  // 侧向避障转弯覆盖指令转向（只在前进且避障生效时，由 avoidTick 置位）。
  // 2026-12-01 定案：保持指令速度匀速，只提前转向，不做加速。
  if (g_avoidSteer != 0 && g_dir == 1) tgtSteer = g_avoidSteer;

  if (tgtThr   > -DEADBAND_PCT && tgtThr   < DEADBAND_PCT) tgtThr   = 0;
  if (tgtSteer > -DEADBAND_PCT && tgtSteer < DEADBAND_PCT) tgtSteer = 0;

  int8_t wantDir = (tgtThr > 0) ? 1 : ((tgtThr < 0) ? -1 : 0);
  if (wantDir != 0 && g_dir != 0 && wantDir != g_dir &&
      (int32_t)(nowMs - g_shiftUntilMs) >= 0) {
    g_shiftUntilMs = nowMs + SHIFT_HOLD_MS;
    g_dir = 0;
  }
  if (g_dir == 0 && wantDir != 0) {
    if ((int32_t)(nowMs - g_shiftUntilMs) < 0 || g_outThr != 0) tgtThr = 0;
    else g_dir = wantDir;
  }

  g_outThr   = approach(g_outThr,   tgtThr,   SLEW_STEP_PCT);
  g_outSteer = approach(g_outSteer, tgtSteer, SLEW_STEP_PCT);

  int16_t mag = (g_outThr < 0) ? (int16_t)(-g_outThr) : g_outThr;
  int32_t thrUs   = US_MID + (int32_t)mag * THR_US_PER_PCT;
  int32_t steerUs = US_MID + (int32_t)g_outSteer * STEER_MAX_US / 100;
  uint16_t gearUs = (g_outThr < 0) ? GEAR_REV : GEAR_FWD;

  sendFrame(clampUs(thrUs), clampUs(steerUs), gearUs);
}

// ---------------- 舵机 / 扫描 ----------------
// ---- 舵机：走硬件定时器 PWM（TIM4_CH2 = PB7 = D9）----
// 软件 delayMicroseconds 生成舵机脉冲会被中断打断，脉宽抖动 ±tens of us，
// 表现为舵机持续颤抖。改用硬件 PWM 后脉宽由定时器决定，零抖动。
static const struct device *g_servoPwm = DEVICE_DT_GET(DT_NODELABEL(pwm4));
static uint64_t g_servoCycPerSec = 0;
static bool     g_servoHwOk = false;
static bool     g_servoPowered = false;
static uint32_t g_lastServoMoveMs = 0;
static const uint32_t SERVO_IDLE_OFF_MS = 1500;   // 静止这么久就断电，避免 SG90 自激抖动

static void servoInit() {
  analogWrite(PIN_SERVO, 0);      // 让 Arduino core 应用 "arduino" pinctrl 复用
  delay(10);
  if (device_is_ready(g_servoPwm) &&
      pwm_get_cycles_per_sec(g_servoPwm, 2, &g_servoCycPerSec) == 0 &&
      g_servoCycPerSec > 0) {
    g_servoHwOk = true;
  }
}

static void servoWritePulseUs(uint16_t us) {
  if (!g_servoHwOk) {             // 兜底：硬件 PWM 不可用时退回软件脉冲
    pulse(PIN_SERVO, us);
    return;
  }
  uint32_t period = (uint32_t)(g_servoCycPerSec / 50);        // 20ms
  uint64_t pulse  = (uint64_t)g_servoCycPerSec * us / 1000000ULL;
  if (pulse > period) pulse = period;
  pwm_set_cycles(g_servoPwm, 2, period, (uint32_t)pulse, PWM_POLARITY_NORMAL);
  g_servoPowered = true;
}

// 彻底断脉冲：舵机失去保持力矩，控制器不再自激振荡
static void servoPowerOff() {
  if (!g_servoHwOk || !g_servoPowered) return;
  uint32_t period = (uint32_t)(g_servoCycPerSec / 50);
  pwm_set_cycles(g_servoPwm, 2, period, 0, PWM_POLARITY_NORMAL);
  g_servoPowered = false;
}

static void servoWrite(int angleDeg) {
  if (angleDeg < 0)   angleDeg = 0;
  if (angleDeg > 180) angleDeg = 180;
  g_servoAngle = (int16_t)angleDeg;
  g_servoUs = (uint16_t)(SERVO_MIN_US +
      (uint32_t)(SERVO_MAX_US - SERVO_MIN_US) * angleDeg / 180);
  servoWritePulseUs(g_servoUs);
  g_lastServoMoveMs = millis();
}

// 车速越快，扫得越窄 —— 前方采样率优先于侧向信息量
static void autoScanUpdate() {
  if (!g_autoScan) return;
  int16_t t = (g_outThr < 0) ? (int16_t)(-g_outThr) : g_outThr;

  int16_t wantMin, wantMax, wantStep;
  uint16_t wantDwell;

  if (t == 0)          { wantMin = 0;   wantMax = 180; wantStep = 30; wantDwell = 300; }
  else if (t <= 15)    { wantMin = 60;  wantMax = 120; wantStep = 15; wantDwell = 150; }
  else if (t <= 30)    { wantMin = 75;  wantMax = 105; wantStep = 15; wantDwell = 120; }
  else                 { wantMin = 90;  wantMax = 90;  wantStep = 15; wantDwell = 120; }

  if (wantMax <= wantMin) {           // 锁定正前方
    if (g_scanning) { g_scanning = false; servoWrite(90); }
    else if (g_servoAngle != 90 && !g_scanning) servoWrite(90);
    return;
  }
  if (!g_scanning || g_scanMin != wantMin || g_scanMax != wantMax ||
      g_scanStep != wantStep || g_scanDwellMs != wantDwell) {
    g_scanMin = wantMin; g_scanMax = wantMax;
    g_scanStep = wantStep; g_scanDwellMs = wantDwell;
    g_scanning = true; g_nextScanMs = millis();
  }
}

static void scanTick(uint32_t nowMs) {
  if (!g_scanning) return;
  if ((int32_t)(nowMs - g_nextScanMs) < 0) return;
  if (g_autoScan) {
    // 自动模式：匀速来回扫（1°/30ms ≈ 33°/s），平滑无顿挫
    g_nextScanMs = nowMs + SCAN_SMOOTH_MS;
    int16_t a = g_servoAngle + g_scanDir;
    if (a >= g_scanMax) { a = g_scanMax; g_scanDir = -1; }
    else if (a <= g_scanMin) { a = g_scanMin; g_scanDir = 1; }
    servoWrite(a);
  } else {
    // 手动诊断扫描：保持原来的 步进+驻留
    g_nextScanMs = nowMs + g_scanDwellMs;
    int a = g_servoAngle + g_scanStep;
    if (a > g_scanMax) a = g_scanMin;   // 来回扫
    servoWrite(a);
  }
}

// ---------------- 侧向避障转弯 ----------------
// 每次超声读数后按当前舵机角分桶。实测（2026-12-01）舵机角与车体的关系：
//   **0° = 右，90° = 前方，180° = 左**（与早期假设相反，Q24 已解）
// 因此 ≤82° 归右侧、≥98° 归左侧，中间给前向刹车。
static void sideBucketUpdate(uint32_t nowMs) {
  if (!g_sonarValid) return;
  if (g_servoAngle <= 82) {
    g_sideRMm = g_sonarMm; g_sideRMs = nowMs;
  } else if (g_servoAngle >= 98) {
    g_sideLMm = g_sonarMm; g_sideLMs = nowMs;
  }
}

static uint16_t sideFresh(uint16_t mm, uint32_t ts, uint32_t nowMs) {
  if (mm == 0) return 0;
  if ((uint32_t)(nowMs - ts) > SIDE_STALE_MS) return 0;
  return mm;
}

static void avoidTick(uint32_t nowMs) {
  if (!g_avoidOn) { g_avoidSteer = 0; return; }
  // 只在慢速前进时生效（倒车、停车、快速都不介入）
  if (!g_leased || g_dir != 1) { g_avoidSteer = 0; return; }
  if (g_outThr <= 0 || g_outThr > 30) { g_avoidSteer = 0; return; }

  uint16_t l = sideFresh(g_sideLMm, g_sideLMs, nowMs);
  uint16_t r = sideFresh(g_sideRMm, g_sideRMs, nowMs);

  if (g_avoidSteer > 0) {                 // 正在右转躲左侧
    if (l != 0 && l >= g_avoidExitMm) g_avoidSteer = 0;   // 已离开，恢复
    else g_avoidSteer = g_avoidSteerPct;  // 继续右转
    return;
  }
  if (g_avoidSteer < 0) {                 // 正在左转躲右侧
    if (r != 0 && r >= g_avoidExitMm) g_avoidSteer = 0;
    else g_avoidSteer = -g_avoidSteerPct;
    return;
  }

  // 空闲判定：哪侧更近且进入触发带 → 往反方向转
  // （实测 0°=右：右侧障碍应左转、左侧障碍应右转）
  if (l != 0 && l < g_avoidEnterMm && (r == 0 || l < r)) {
    g_avoidSteer = g_avoidSteerPct;       // 左近 → 右转（+ = 右，2026-10-31 实测）
  } else if (r != 0 && r < g_avoidEnterMm && (l == 0 || r < l)) {
    g_avoidSteer = -g_avoidSteerPct;      // 右近 → 左转
  }
}

// ---------------- RPC：底盘 ----------------
static bool rpc_drive(int thr, int steer) {
  if (g_latched) return false;
  renewLease(thr, steer); return true;
}
static bool rpc_forward(int spd) {
  if (g_latched) return false;
  int v = (spd < 0) ? -spd : spd; if (v < 1) v = 1;
  renewLease(v, 0); return true;
}
static bool rpc_back(int spd) {
  if (g_latched) return false;
  int v = (spd < 0) ? -spd : spd; if (v < 1) v = 1;
  renewLease(-v, 0); return true;
}
static bool rpc_turn(int steer) {
  if (g_latched) return false;
  renewLease(0, steer); return true;
}
static bool rpc_stop() { hardStop(); g_stopCalls++; return true; }
static bool rpc_estop() { g_latched = true; hardStop(); g_stopCalls++; return true; }
static bool rpc_arm() { g_latched = false; hardStop(); return true; }
static String rpc_ping() { return String("PONG"); }

static String rpc_status() {
  char buf[160];
  uint32_t left = 0;
  if (g_leased) { int32_t d = (int32_t)(g_leaseMs - millis()); left = (d > 0) ? d : 0; }
  snprintf(buf, sizeof(buf),
           "latched=%d leased=%d left=%lums out=%d/%d dir=%d wd_stops=%lu stops=%lu sonar_stops=%lu servo_pwr=%d",
           g_latched ? 1 : 0, g_leased ? 1 : 0, (unsigned long)left,
           (int)g_outThr, (int)g_outSteer, (int)g_dir,
           (unsigned long)g_wdStops, (unsigned long)g_stopCalls,
           (unsigned long)g_sonarStops, g_servoPowered ? 1 : 0);
  return String(buf);
}

// ---------------- RPC：传感器头 ----------------
static bool rpc_sonar_park(int angle) {
  g_autoScan = false;
  g_scanning = false;
  servoWrite(angle);
  return true;
}
static bool rpc_sonar_scan_start(int amin, int amax, int step, int dwell_ms) {
  if (amin < 0) amin = 0;
  if (amax > 180) amax = 180;
  if (amax <= amin) return false;
  if (step < 1) step = 1;
  if (dwell_ms < 50) dwell_ms = 50;
  g_scanMin = (int16_t)amin; g_scanMax = (int16_t)amax;
  g_scanStep = (int16_t)step; g_scanDwellMs = (uint16_t)dwell_ms;
  g_autoScan = false;
  g_scanning = true; g_nextScanMs = millis();
  return true;
}
static bool rpc_sonar_scan_stop() { g_scanning = false; return true; }

static bool rpc_sonar_auto(int on) {
  g_autoScan = (on != 0);
  if (!g_autoScan) { g_scanning = false; }   // 关自动时必须停扫（2026-12-01 修复）
  g_nextScanMs = millis();
  return true;
}
static bool rpc_sonar_guard(int on, int base_mm, int thr_per_pct) {
  g_sonarGuard = (on != 0);
  if (base_mm > 0)      g_sonarGuardBaseMm = (uint16_t)base_mm;
  if (thr_per_pct >= 0) g_sonarThrPerPct = (uint16_t)thr_per_pct;
  return true;
}
static bool rpc_sonar_avoid(int on, int enter_mm, int exit_mm, int steer_pct) {
  g_avoidOn = (on != 0);
  if (enter_mm > 0)  g_avoidEnterMm = (uint16_t)enter_mm;
  if (exit_mm > enter_mm) g_avoidExitMm = (uint16_t)exit_mm;
  if (steer_pct > 0 && steer_pct <= 100) g_avoidSteerPct = (int16_t)steer_pct;
  if (!g_avoidOn) g_avoidSteer = 0;
  return true;
}
static String rpc_wheel_speeds() {
  char buf[80];
  snprintf(buf, sizeof(buf), "lf=%ld,rf=%ld,lr=%ld,rr=%ld",
           (long)g_whHz[0], (long)g_whHz[1],
           (long)g_whHz[2], (long)g_whHz[3]);
  return String(buf);
}
static String rpc_sonar_info() {
  char buf[160];
  snprintf(buf, sizeof(buf),
           "auto=%d guard=%d base=%u k=%u limit=%u stops=%lu avoid=%d enter=%u exit=%u steer=%d L=%u R=%u",
           g_autoScan ? 1 : 0, g_sonarGuard ? 1 : 0,
           (unsigned)g_sonarGuardBaseMm, (unsigned)g_sonarThrPerPct,
           (unsigned)sonarGuardMm(), (unsigned long)g_sonarStops,
           g_avoidOn ? 1 : 0, (unsigned)g_avoidEnterMm, (unsigned)g_avoidExitMm,
           (int)g_avoidSteerPct, (unsigned)g_sideLMm, (unsigned)g_sideRMm);
  return String(buf);
}

static String rpc_sonar_raw() {
  char buf[100];
  snprintf(buf, sizeof(buf), "rise=%u,width=%u,echo=%d,mm=%u,valid=%d",
           (unsigned)g_sonarRiseUs, (unsigned)g_sonarWidthUs,
           digitalRead(PIN_ECHO) == HIGH ? 1 : 0,
           (unsigned)g_sonarMm, g_sonarValid ? 1 : 0);
  return String(buf);
}

static String rpc_sonar_read() {
  char buf[80];
  snprintf(buf, sizeof(buf), "angle=%d,mm=%u,valid=%d,scan=%d",
           (int)g_servoAngle, (unsigned)g_sonarMm,
           g_sonarValid ? 1 : 0, g_scanning ? 1 : 0);
  return String(buf);
}

// ---------------- 主程序 ----------------
void setup() {
  pinMode(PIN_THR, OUTPUT);   pinMode(PIN_STEER, OUTPUT);
  pinMode(PIN_GEAR, OUTPUT);  pinMode(PIN_SERVO, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT);  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_THR, LOW); digitalWrite(PIN_STEER, LOW);
  digitalWrite(PIN_GEAR, LOW); digitalWrite(PIN_SERVO, LOW);
  digitalWrite(PIN_TRIG, LOW);

  hardStop();
  servoInit();
  servoWrite(90);                 // 传感器头先回正前方
  wheelSpeedInit();
  nextFrameUs = micros();

  // Bridge.begin() 会阻塞等 Linux，期间先发 300ms 中位帧，让底盘最后看到「停」
  for (int i = 0; i < 15; i++) {
    waitFrame();
    sendFrame(US_MID, US_MID, GEAR_FWD);
  }

  Bridge.begin();
  Bridge.provide("drive",   rpc_drive);
  Bridge.provide("forward", rpc_forward);
  Bridge.provide("back",    rpc_back);
  Bridge.provide("turn",    rpc_turn);
  Bridge.provide("stop",    rpc_stop);
  Bridge.provide("estop",   rpc_estop);
  Bridge.provide("arm",     rpc_arm);
  Bridge.provide("ping",    rpc_ping);
  Bridge.provide("status",  rpc_status);

  Bridge.provide("sonar_read",       rpc_sonar_read);
  Bridge.provide("sonar_park",       rpc_sonar_park);
  Bridge.provide("sonar_scan_start", rpc_sonar_scan_start);
  Bridge.provide("sonar_scan_stop",  rpc_sonar_scan_stop);
  Bridge.provide("sonar_raw",        rpc_sonar_raw);
  Bridge.provide("sonar_auto",       rpc_sonar_auto);
  Bridge.provide("sonar_guard",      rpc_sonar_guard);
  Bridge.provide("sonar_avoid",      rpc_sonar_avoid);
  Bridge.provide("sonar_info",       rpc_sonar_info);

  Bridge.provide("wheel_speeds",     rpc_wheel_speeds);

  Monitor.begin(115200);
  Monitor.print("CHASSIS_V3_1_READY lease=300ms trig=D10 echo=D11 servo_hw=");
  Monitor.println(g_servoHwOk ? 1 : 0);
}

void loop() {
  uint32_t now = millis();
  updateOutputs(now);

  sonarGuardTick();
  wheelSpeedTick(now);
  sideBucketUpdate(now);
  avoidTick(now);

  autoScanUpdate();
  scanTick(now);

  // 车停住 + 不扫描 + 已经静止一段时间 → 断脉冲，消除 SG90 自激抖动
  if (g_outThr == 0 && !g_scanning && (uint32_t)(now - g_lastServoMoveMs) > SERVO_IDLE_OFF_MS) {
    servoPowerOff();
  }

  // 超声：只在「本帧发完之后、下一帧到来之前」的有界窗口里测
  if ((int32_t)(now - g_lastPingMs) >= (int32_t)SONAR_PERIOD_MS) {
    g_lastPingMs = now;
    sonarMeasureOnce();
  }

  waitFrame();
}
