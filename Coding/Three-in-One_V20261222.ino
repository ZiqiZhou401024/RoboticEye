#include <Servo.h>
#include <IRremote.h>

// ============================================================
// 三合一控制器 —— 最终运行版（超声波 / 红外遥控 / 摇杆 集成）
// 适用：Arduino UNO (ATmega328P) + IRremote 2.8.0 + Servo
//
// 引脚：
//   A0 摇杆 X（眼球左右）   A1 摇杆 Y（眼皮睁闭）
//   A2 超声波 trig          A3 超声波 echo
//   D12 红外接收头 OUT
//   D4/D8 眼球舵机          D6/D11 眼睑舵机
//   D7/D10 指示 LED
//
// 动作规格：
//   眼球：左 35° → 停 400ms → 右 135° → 停 400ms → 回中 85°，每步 3°/30ms（±50° 对称）
//   眨眼：120° → 0° → 120°，每步 4°/20ms = 200°/s（60 步 ≈ 1.20s）
//   MG996R 手册 0.17s/60°=353°/s(4.8V)、0.14s/60°=429°/s(6V)；200°/s 为 0.57 倍，不超速、不丢步
//   睁眼停留 1.6s / 轮；演示 100 轮（超声波 / 红外 D 共用）
//   红外 B 双眼睑眨眼：同用 120°→0°→120°、4°/20ms = 200°/s，睁眼停 1.6s 循环
//   开机待机，谁触发谁接管：
//     摇杆偏离中位立即接管；X 只动眼球且眼皮保持 120°，Y 只动眼皮，
//     回中位时眼皮回 120° 停留、眼球缓动回中
//     红外 D 启动、B 双眼睑眨眼、A 停止、2 键一键自动续动回正
//     超声波 <10cm 切换启动/停止（回差 3cm + 120ms 稳定防抖 + 60ms 测距间隔）
//   仲裁：五态 owner，同一时刻仅一种方式驱动舵机；摇杆优先级最高
// ============================================================

Servo servo_4, servo_8, servo_6, servo_11;
IRrecv irrecv(12);          // 红外接收头 OUT → D12
decode_results results;

// ---------- 引脚 ----------
const int trigPin   = A2;
const int echoPin   = A3;
const int PIN_VRX   = A0;
const int PIN_VRY   = A1;
const int LED_PIN_1 = 7;
const int LED_PIN_2 = 10;

// ---------- 超声波参数（回差 + 防抖）----------
const long ENTER_DIST_CM     = 10;    // 进入 <10cm 触发 toggle
const long EXIT_DIST_CM      = 13;    // 必须离开 >13cm 才重新武装（回差 3cm）
const unsigned long NEAR_STABLE_MS = 120;  // 近距离需连续稳定 120ms 才认作一次进入
const unsigned long PING_INTERVAL_MS = 60; // HC-SR04 最小触发周期
const unsigned long PING_TIMEOUT_US  = 15000UL; // 15ms 超时（约 255cm，足够判断 10cm）

// ---------- 红外按键编码（IRremote 2.x，兼容两种字节序）----------
#define KEY_D1  0xFF44BB   // D：启动 100 轮自动演示
#define KEY_D2  0xFF22DD
#define KEY_A1  0xFF45BA   // A：停止并回原位
#define KEY_A2  0xFFA25D
#define KEY_B1  0xFF46B9   // B：双眼睑眨眼启动
#define KEY_B2  0xFF629D
#define KEY1    0xFF0CF3   // 1：眨眼一次后回中
#define KEY4    0xFF08F7   // 4：闭眼保持→自动睁开→回中
#define KEY_RESUME 0xFF18E7 // 2：自动续动按钮

// ---------- 摇杆参数 ----------
#define EYE_LEFT   35      // 摇杆控制：眼球最左（以 EYE_CEN 对称）
#define EYE_RIGHT 135      // 摇杆控制：眼球最右（以 EYE_CEN 对称）
#define EYE_CEN    85      // 正视位
#define DEAD_IN    70      // 回中判定死区（窄，511±70）
#define DEAD_OUT  110      // 偏离判定死区（宽，511±110；与 DEAD_IN 形成迟滞，防回弹抖动）
#define EYE_DEMO_L EYE_LEFT   // 自动演示左到位：直接引用摇杆端点，强制与手动组一致
#define EYE_DEMO_R EYE_RIGHT  // 自动演示右到位：直接引用摇杆端点，强制与手动组一致

// ---------- 统一动作参数 ----------
// 以下常量由摇杆 / 红外 / 超声波三通道共用，各通道不再自带端点，避免口径漂移。
const unsigned long PAUSE         = 400;   // 左、右到位后各停 400ms
const unsigned long ROUND_HOLD_MS = 1600;  // 眨眼后睁眼停 1.6s / 轮
const unsigned long CLOSE_HOLD_MS = 1600;  // 4 键闭眼保持 1.6s
const int  LID_OPEN_ANGLE  = 120;          // 睁眼位
const int  LID_CLOSE_ANGLE = 0;            // 闭眼位（到 0° 机械限位，行程 120° 全开全闭）
const unsigned long LID_STEP_MS = 20;      // 每 20ms 走一步：4°/20ms=200°/s 匀速步进平均速率；MG996R 手册 353°/s(4.8V)，为 0.57 倍，不超速
const int  LID_STEP_DEG = 4;               // 每步 4°（配 20ms 节拍 = 200°/s 匀速步进平均速率）
const int  EYE_STEP_DEG = 3;               // 眼球每步 3°
const unsigned long EYE_STEP_MS = 30;      // 眼球每 30ms 走一步
const int  MAX_ROUND = 100;                // 演示 100 轮
const unsigned long JOY_CENTER_DELAY_MS = 300; // 摇杆回中后先缓冲保持，再开始平滑回正
const unsigned long JOY_RELEASE_DEBOUNCE_MS = 180; // 回到中位需连续稳定 180ms 才认作松手（防回弹抖动）

// ---------- 唯一控制者（仲裁，五态）----------
const uint8_t OWNER_NONE        = 0;  // 待机，无人控制
const uint8_t OWNER_ULTRASONIC  = 1;  // Ultrasonic distance：超声波进入 <10cm 启动 100 轮
const uint8_t OWNER_IR_B        = 2;  // IR_B：红外 B 双眼睑眨眼（6/11）
const uint8_t OWNER_IR_D        = 3;  // IR_D：红外 D 启动 100 轮自动演示
const uint8_t OWNER_JOYSTICK    = 4;  // JOYSTICK：摇杆偏离中位手动接管
uint8_t owner = OWNER_NONE;

// ---------- 状态机 ----------
const uint8_t STAGE_IDLE         = 0;
const uint8_t STAGE_BLINK_OPEN   = 1;   // 1 键 / 4 键后半段：睁眼回中
const uint8_t STAGE_BLINK_CLOSE  = 2;   // 4 键：闭眼
const uint8_t STAGE_CLOSED_HOLD  = 3;   // 4 键：闭眼保持
const uint8_t STAGE_UPDOWN       = 4;   // B 键：双眼睑眨眼
const uint8_t STAGE_LOOK_LEFT    = 5;
const uint8_t STAGE_WAIT_L       = 6;
const uint8_t STAGE_LOOK_RIGHT   = 9;
const uint8_t STAGE_WAIT_R       = 10;
const uint8_t STAGE_BACK_CENTER  = 17;
const uint8_t STAGE_BLINK        = 8;
const uint8_t STAGE_ROUND_HOLD   = 19;
const uint8_t STAGE_JOY_CENTER   = 20;  // 摇杆回中后：平滑回正到正视+睁眼

uint8_t  animStage = STAGE_IDLE;
unsigned long stageTimer = 0, smoothTmr = 0, blinkTmr = 0, udTmr = 0;
int  eyeCurrent = EYE_CEN;
int  lidCurrent = LID_OPEN_ANGLE;   // 眼睑当前角度，供回中平滑过渡起点
int  blinkAngle = LID_OPEN_ANGLE, blinkDir = -1;
int  loopCount = 0;
int  udBlinkAngle = LID_OPEN_ANGLE, udBlinkDir = -1;
uint8_t udBlinkCount = 0, udPhase = 0;

// ---------- 超声波边沿检测状态 ----------
bool  usArmed     = true;      // true = 已离开到 >13cm，允许下一次进入触发
bool  usNearNow   = false;     // 当前是否处于回差区间内的「近」
unsigned long usNearSince = 0; // 首次进入近区的时刻
unsigned long lastPingMs  = 0; // 上次测距发起时刻，保证相邻触发沿 >=60ms

// ---------- 摇杆优先级锁与回正缓冲状态 ----------
bool  joyActive   = false;     // 摇杆偏离中位时为 true，独占舵机
uint8_t joyEyeSteps = 0, joyLidSteps = 0; // 回正缓动步数（起步/到位减速）
unsigned long joyInsideSince = 0; // 首次回到中位死区的时刻（回中防抖）
bool  joyResumeGuard = false;  // 续动按钮按下时摇杆仍偏离：待其回中前暂不接管

unsigned long lastIrTime = 0;
const unsigned long irDebounce = 300;

// ---------- 底层动作（4 个舵机：眼球 4/8，眼睑 6/11）----------
void eyeBallWrite(int deg) {
  servo_4.write(deg); servo_8.write(deg);
  eyeCurrent = deg;
}
void eyelidWrite(int deg) {
  servo_6.write(deg); servo_11.write(deg);
  lidCurrent = deg;
}

// ---------- 平滑转眼球（非阻塞，3°/30ms）----------
bool smoothEye(int target, int step, int spd) {
  if (millis() - smoothTmr < (unsigned long)spd) return false;
  smoothTmr = millis();
  if (eyeCurrent < target) {
    eyeCurrent += step;
    if (eyeCurrent > target) eyeCurrent = target;
  } else if (eyeCurrent > target) {
    eyeCurrent -= step;
    if (eyeCurrent < target) eyeCurrent = target;
  }
  eyeBallWrite(eyeCurrent);
  return eyeCurrent == target;
}

// ---------- 平滑转眼睑（非阻塞，4°/20ms = 200°/s，与眨眼同节拍）----------
bool smoothLid(int target) {
  if (millis() - blinkTmr < LID_STEP_MS) return false;
  blinkTmr = millis();
  if (lidCurrent < target) {
    lidCurrent += LID_STEP_DEG;
    if (lidCurrent > target) lidCurrent = target;
  } else if (lidCurrent > target) {
    lidCurrent -= LID_STEP_DEG;
    if (lidCurrent < target) lidCurrent = target;
  }
  eyelidWrite(lidCurrent);
  return lidCurrent == target;
}

// ---------- 缓入缓出步进（起步小步、到位小步，避免生硬跳变）----------
int easeStep(int current, int target, int maxStep, uint8_t &stepCount) {
  int diff = target - current;
  int absd = abs(diff);
  if (absd == 0) return current;
  int step = maxStep;
  if (stepCount < 2) step = 1;                   // 起步缓冲
  else if (stepCount < 4 && step > 2) step = 2;
  if (absd <= 4) step = 1;                       // 到位缓冲
  else if (absd <= 10 && step > 2) step = 2;
  if (step > absd) step = absd;
  stepCount++;
  return current + (diff > 0 ? step : -step);
}

// ---------- 眨眼一次 120°→0°→120°（非阻塞，4°/20ms = 200°/s，60 步 × 20ms ≈ 1.20s）----------
bool blinkOnce() {
  if (millis() - blinkTmr < LID_STEP_MS) return false;
  blinkTmr = millis();
  blinkAngle += blinkDir * LID_STEP_DEG;
  if (blinkAngle <= LID_CLOSE_ANGLE) {
    blinkAngle = LID_CLOSE_ANGLE;
    blinkDir = 1;
  } else if (blinkAngle >= LID_OPEN_ANGLE) {
    blinkAngle = LID_OPEN_ANGLE;
    blinkDir = -1;
    eyelidWrite(LID_OPEN_ANGLE);
    return true;
  }
  eyelidWrite(blinkAngle);
  return false;
}

// ---------- B 键：双眼睑眨眼（与自动演示同参数，驱动 6/11 号）----------
bool udBlinkOnce() {
  if (millis() - udTmr < LID_STEP_MS) return false;
  udTmr = millis();
  udBlinkAngle += udBlinkDir * LID_STEP_DEG;
  if (udBlinkAngle <= LID_CLOSE_ANGLE) {
    udBlinkAngle = LID_CLOSE_ANGLE;
    udBlinkDir = 1;
  } else if (udBlinkAngle >= LID_OPEN_ANGLE) {
    udBlinkAngle = LID_OPEN_ANGLE;
    udBlinkDir = -1;
    eyelidWrite(LID_OPEN_ANGLE);
    return true;
  }
  eyelidWrite(udBlinkAngle);
  return false;
}

void updateUpDown() {
  if (udPhase == 1) {                       // 睁眼保持 1.6 秒后继续下一次双眼睑眨眼
    if (millis() - stageTimer >= ROUND_HOLD_MS) {
      udBlinkCount = 0;
      udPhase = 0;
    }
    return;
  }
  if (udBlinkOnce()) {
    udBlinkCount++;
    if (udBlinkCount >= 1) {
      eyelidWrite(LID_OPEN_ANGLE);
      udPhase = 1;
      stageTimer = millis();
    }
  }
}

void setStage(uint8_t s) {
  animStage = s;
  stageTimer = millis();
}

// 停止全部动作，交还控制权
void stopAll() {
  owner = OWNER_NONE;
  animStage = STAGE_IDLE;
  loopCount = 0;
  smoothTmr = 0;
  blinkTmr  = 0;
  udTmr     = 0;
  blinkAngle = LID_OPEN_ANGLE;
  blinkDir   = -1;
  udBlinkAngle = LID_OPEN_ANGLE;
  udBlinkDir   = -1;
  udBlinkCount = 0;
  udPhase = 0;
  joyEyeSteps = 0;
  joyLidSteps = 0;
  joyInsideSince = 0;
  joyResumeGuard = false;
}

// 谁触发谁接管：先清空其他方式的状态，再交出唯一控制权
void takeOver(uint8_t newOwner) {
  stopAll();
  owner = newOwner;
}

// 启动 100 轮自动演示（who = OWNER_ULTRASONIC 或 OWNER_IR_D）
void startAuto(uint8_t who) {
  takeOver(who);
  // 不瞬间拉回正视/睁眼，从当前角度平滑接续（眼球由 smoothEye 接力，眼睑由 blinkOnce 接力）
  blinkAngle = lidCurrent;
  blinkDir = (lidCurrent <= LID_CLOSE_ANGLE) ? 1 : -1;
  setStage(STAGE_LOOK_LEFT);
}

// 停止并回原位（A 键 / 超声波停止 共用）
void stopAndCenter() {
  stopAll();
  eyeBallWrite(EYE_CEN);
  eyelidWrite(LID_OPEN_ANGLE);
}

// ---------- 自动续动按钮：从当前角度继续未完成的回正（85° / 睁眼 120°）----------
void resumeCenter() {
  // 按下时摇杆若仍偏离中位，下一轮 readJoystick() 会立刻把刚启动的续动打断，
  // 因此先设保护：等摇杆回到死区后自动解除，恢复「随时打断」能力。
  int vx = analogRead(PIN_VRX);
  int vy = analogRead(PIN_VRY);
  bool off = (vx > 511 + DEAD_IN || vx < 511 - DEAD_IN ||
              vy > 511 + DEAD_IN || vy < 511 - DEAD_IN);
  takeOver(OWNER_NONE);            // 清空 owner / 阶段 / 回正步数
  joyActive = false;               // 强制释放摇杆锁
  joyResumeGuard = off;
  joyInsideSince = 0;
  smoothTmr = millis();
  blinkTmr  = millis();
  setStage(STAGE_JOY_CENTER);      // 不瞬间拉回，缓入缓出续动到 85° / 120°
  Serial.println(F("续动按钮：自动回正视 85° / 睁眼 120°"));
}

// ---------- 统一状态机 ----------
void animUpdate() {
  if (joyActive || animStage == STAGE_IDLE) return;   // 摇杆独占时不执行自动动作
  switch (animStage) {
    // 自动演示（100 轮后停止并回原位）
    case STAGE_LOOK_LEFT:   if (smoothEye(EYE_DEMO_L, EYE_STEP_DEG, EYE_STEP_MS)) setStage(STAGE_WAIT_L); break;
    case STAGE_WAIT_L:      if (millis() - stageTimer >= PAUSE) setStage(STAGE_LOOK_RIGHT); break;
    case STAGE_LOOK_RIGHT:  if (smoothEye(EYE_DEMO_R, EYE_STEP_DEG, EYE_STEP_MS)) setStage(STAGE_WAIT_R); break;
    case STAGE_WAIT_R:      if (millis() - stageTimer >= PAUSE) setStage(STAGE_BACK_CENTER); break;
    case STAGE_BACK_CENTER:
      if (smoothEye(EYE_CEN, EYE_STEP_DEG, EYE_STEP_MS)) {
        blinkAngle = LID_OPEN_ANGLE;
        blinkDir = -1;              // 每轮眨眼前强制复位方向
        blinkTmr = millis();
        setStage(STAGE_BLINK);
      }
      break;
    case STAGE_BLINK:
      if (blinkOnce()) { eyelidWrite(LID_OPEN_ANGLE); setStage(STAGE_ROUND_HOLD); }
      break;
    case STAGE_ROUND_HOLD:
      if (millis() - stageTimer >= ROUND_HOLD_MS) {
        loopCount++;
        if (loopCount >= MAX_ROUND) {
          stopAndCenter();
          Serial.println(F("100 轮演示完成，已回原位待机"));
        } else {
          setStage(STAGE_LOOK_LEFT);
        }
      }
      break;

    // B 键：双眼睑眨眼
    case STAGE_UPDOWN: updateUpDown(); break;

    // 1 键 / 4 键后半段：眨眼一次后回中
    case STAGE_BLINK_OPEN:
      if (blinkOnce()) { eyeBallWrite(EYE_CEN); stopAll(); }
      break;

    // 4 键：闭眼 → 保持 → 自动睁开
    case STAGE_BLINK_CLOSE:
      eyelidWrite(LID_CLOSE_ANGLE);
      blinkAngle = LID_CLOSE_ANGLE;
      blinkDir = 1;
      setStage(STAGE_CLOSED_HOLD);
      break;
    case STAGE_CLOSED_HOLD:
      if (millis() - stageTimer >= CLOSE_HOLD_MS) {
        blinkAngle = LID_CLOSE_ANGLE;
        blinkDir = 1;
        blinkTmr = millis();
        setStage(STAGE_BLINK_OPEN);
      }
      break;

    // 摇杆回中后：先缓冲 300ms，再以缓入缓出曲线回 85° / 120°
    case STAGE_JOY_CENTER: {
      if (millis() - stageTimer < JOY_CENTER_DELAY_MS) break;  // 缓冲：保持在松手角度
      bool eyeDone = (eyeCurrent == EYE_CEN);
      bool lidDone = (lidCurrent == LID_OPEN_ANGLE);
      if (!eyeDone && millis() - smoothTmr >= EYE_STEP_MS) {
        smoothTmr = millis();
        eyeBallWrite(easeStep(eyeCurrent, EYE_CEN, EYE_STEP_DEG, joyEyeSteps));
        eyeDone = (eyeCurrent == EYE_CEN);
      }
      if (!lidDone && millis() - blinkTmr >= LID_STEP_MS) {
        blinkTmr = millis();
        eyelidWrite(easeStep(lidCurrent, LID_OPEN_ANGLE, LID_STEP_DEG, joyLidSteps));
        lidDone = (lidCurrent == LID_OPEN_ANGLE);
      }
      if (eyeDone && lidDone) stopAll();
      break;
    }

    default: stopAll(); break;
  }
}

// ---------- 超声波测距（非阻塞调度，60ms 最小间隔，15ms 超时）----------
long getDistance() {
  unsigned long now = millis();
  if (now - lastPingMs < PING_INTERVAL_MS) return -1;  // 未到间隔，沿用上一轮判断
  lastPingMs = now;   // 记录本次触发发起时刻，保证相邻触发沿 >=60ms
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, PING_TIMEOUT_US);
  if (duration == 0) return -1;
  return duration * 0.034 / 2;
}

// ---------- 超声波：进入 <10cm 切换启动 / 停止（回差 + 防抖）----------
void checkHold() {
  if (joyActive) return;              // 优先级锁：摇杆偏离中位期间屏蔽超声波
  long d = getDistance();
  if (d < 0) return;                  // 本次未测距成功，不改变状态

  unsigned long now = millis();
  bool near = (d > 0 && d < ENTER_DIST_CM);

  if (usArmed) {
    if (near) {
      if (!usNearNow) {               // 首次进入近区，开始计时防抖
        usNearNow = true;
        usNearSince = now;
      } else if (now - usNearSince >= NEAR_STABLE_MS) {
        // 稳定进入 <10cm：只判定一次，随后解除武装直到手离开 >13cm
        // toggle：待机才启动；已有任何方式在运行（含红外 / 超声波自己）一次进入即停止。
        usArmed = false;
        if (owner == OWNER_NONE) {
          startAuto(OWNER_ULTRASONIC); // 待机：接管并启动 100 轮
          Serial.println(F("超声波：接管并启动自动演示（100轮）"));
        } else {
          stopAndCenter();            // 运行中（红外 D/B 或超声波自己）：一次进入即停止
          Serial.println(F("超声波：停止并回原位"));
        }
      }
    } else {
      usNearNow = false;              // 未稳定进入，复位计时
    }
  } else {
    // 已触发过：必须离开到 >13cm（回差）才重新武装，防止 10cm 附近抖动二次误停
    if (d > EXIT_DIST_CM) {
      usArmed = true;
      usNearNow = false;
    }
  }

  // LED 指示：仅自动演示（超声波或红外 D 接管）中亮起，其余状态熄灭
  bool autoRunning = (owner == OWNER_ULTRASONIC || owner == OWNER_IR_D);
  digitalWrite(LED_PIN_1, autoRunning ? HIGH : LOW);
  digitalWrite(LED_PIN_2, autoRunning ? HIGH : LOW);
}

// ---------- 摇杆映射（带死区；flip=true 表示上推=小值）----------
int mapStick(int v, int mn, int mx, bool flip) {
  const int mid = 511;
  if (v > mid - DEAD_IN && v < mid + DEAD_IN) return -1;
  int c = (mn + mx) / 2;
  if (!flip) {
    if (v < mid) return map(v, 0,           mid - DEAD_IN, mn, c);
    else         return map(v, mid + DEAD_IN, 1023,        c,  mx);
  } else {
    if (v < mid) return map(v, 0,           mid - DEAD_IN, mx, c);
    else         return map(v, mid + DEAD_IN, 1023,        c,  mn);
  }
}

// ---------- 摇杆：偏离中位立即接管 + 优先级锁（迟滞死区 + 回中防抖）----------
void readJoystick() {
  int vx = analogRead(PIN_VRX);
  int vy = analogRead(PIN_VRY);
  // 迟滞死区：待机（未接管）用宽阈值 DEAD_OUT 抑制弹簧回弹误触发；
  // 接管期间用窄阈值 DEAD_IN 判断回中，使 70~110 成为迟滞带；
  // 回正阶段（STAGE_JOY_CENTER）回弹已被 180ms 防抖滤除且 joyActive 已释放，
  // 同样用窄阈值，保证「再次拨动」能灵敏地随时打断回正。
  int dead = (joyActive || animStage == STAGE_JOY_CENTER) ? DEAD_IN : DEAD_OUT;
  bool xActive = (vx > 511 + dead || vx < 511 - dead);
  bool yActive = (vy > 511 + dead || vy < 511 - dead);
  bool active = (xActive || yActive);
  unsigned long now = millis();

  // 眼球「左 / 中 / 右」操作时冻结眼皮：摇杆 X/Y 电位器存在机械串扰，
  // 只拨 X 也可能让 vy 越过 DEAD_IN=70 死区而误写眼睑舵机；
  // 在 X 偏离中位期间屏蔽 Y 写入，眼皮保持原始睁眼位 120° 全程不动。
  // 单独拨 Y（X 在中位）时眼皮控制照常可用，对角操作以眼球优先。
  if (xActive) yActive = false;

  // 续动按钮按下时摇杆仍偏离：暂不接管，让自动续动先走完启动段；
  // 摇杆一旦回到死区即解除保护，此后任何拨动都能随时打断回正。
  if (joyResumeGuard) {
    if (!active) joyResumeGuard = false;
    else return;
  }

  if (!active) {
    if (joyActive) {
      // 回中防抖：连续稳定 180ms 在死区内才确认松手并启动回正，
      // 避免回弹瞬间越界被误判为「再次拨动」而打断眼皮回正。
      if (!joyInsideSince) joyInsideSince = now;
      else if (now - joyInsideSince >= JOY_RELEASE_DEBOUNCE_MS) {
        joyActive = false;
        joyInsideSince = 0;
        // Y 操作回中位：眼皮归位到原始睁眼位 120° 并停住；
        // 回正阶段 lidDone 天然为 true，只缓动回眼球。
        if (lidCurrent != LID_OPEN_ANGLE) eyelidWrite(LID_OPEN_ANGLE);
        blinkAngle = lidCurrent;
        blinkDir = -1;
        joyEyeSteps = 0;
        joyLidSteps = 0;
        smoothTmr = now;
        blinkTmr  = now;
        setStage(STAGE_JOY_CENTER);
      }
    }
    return;                 // 回中（含防抖等待）期间不干预
  }

  joyInsideSince = 0;       // 又越出死区，回中计时作废
  if (!joyActive) {         // 边沿触发：只在刚偏离中位时接管一次（含打断回正）
    bool wasCentering = (animStage == STAGE_JOY_CENTER);
    takeOver(OWNER_JOYSTICK);                // 清空回正/其他方式状态，独占舵机
    usArmed = true;                          // 复位超声波防抖状态，避免释放后残留误触发
    usNearNow = false;
    digitalWrite(LED_PIN_1, LOW);
    digitalWrite(LED_PIN_2, LOW);
    // X（左/中/右）接管瞬间把眼皮归位到原始睁眼位 120°，
    // 之后整个 X 操作期间不再写眼皮；仅偏离 120° 时写一次，避免每轮重复发脉冲。
    if (xActive && lidCurrent != LID_OPEN_ANGLE) eyelidWrite(LID_OPEN_ANGLE);
    if (wasCentering) Serial.println(F("摇杆：打断回正，重新接管"));
  }
  joyActive = true;                          // 偏离中位期间持续持锁，屏蔽超声波与红外
  if (xActive) {
    int e = mapStick(vx, EYE_LEFT, EYE_RIGHT, false);
    if (e >= 0) eyeBallWrite(e);             // X → 眼球左右
  }
  if (yActive) {
    int l = mapStick(vy, LID_OPEN_ANGLE, LID_CLOSE_ANGLE, true);
    if (l >= 0) eyelidWrite(l);              // Y → 眼皮
  }
}

// ---------- 红外按键 ----------
void readIR() {
  if (!irrecv.decode(&results)) return;
  unsigned long code = results.value;
  // 优先级锁：摇杆持锁时忽略红外；但「自动续动」按钮例外，
  // 用于回正中途轻拨打断后一键恢复自动续动（任何情况都清空接收缓冲）。
  if (joyActive && code != KEY_RESUME) { irrecv.resume(); return; }
  unsigned long now = millis();

  if (code != 0xFFFFFFFF && code != 0 && (now - lastIrTime > irDebounce)) {
    lastIrTime = now;
    switch (code) {
      case KEY_D1: case KEY_D2:
        startAuto(OWNER_IR_D);               // D：接管并启动 100 轮演示
        Serial.println(F("红外D：启动自动演示（100轮）"));
        break;
      case KEY_A1: case KEY_A2:
        stopAndCenter();                     // A：停止并回原位
        Serial.println(F("红外A：停止并回原位"));
        break;
      case KEY_B1: case KEY_B2:
        takeOver(OWNER_IR_B);                // B：双眼睑眨眼启动
        udBlinkAngle = lidCurrent;           // 从当前眼皮角度平滑接续，不瞬跳
        udBlinkDir = (lidCurrent <= LID_CLOSE_ANGLE) ? 1 : -1;
        udBlinkCount = 0;
        udPhase = 0;
        udTmr = millis();
        setStage(STAGE_UPDOWN);
        Serial.println(F("红外B：双眼睑眨眼模式"));
        break;
      case KEY_RESUME:
        resumeCenter();              // 2：一键自动续动回 85° / 120°
        break;
      case KEY1:
        takeOver(OWNER_NONE);
        blinkAngle = LID_OPEN_ANGLE;
        blinkDir = -1;
        blinkTmr = millis();
        setStage(STAGE_BLINK_OPEN);
        break;
      case KEY4:
        takeOver(OWNER_NONE);
        blinkAngle = LID_OPEN_ANGLE;
        blinkDir = -1;
        blinkTmr = millis();
        setStage(STAGE_BLINK_CLOSE);
        break;
      default: break;
    }
  }
  irrecv.resume();        // 必须调用，否则只能收一次
}

// ================= 初始化 =================
void setup() {
  Serial.begin(9600);
  servo_4.attach(4);
  servo_8.attach(8);
  servo_6.attach(6);
  servo_11.attach(11);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  pinMode(LED_PIN_1, OUTPUT);
  pinMode(LED_PIN_2, OUTPUT);

  irrecv.enableIRIn();        // 启动红外接收（IRremote 2.x）
  irrecv.blink13(false);

  eyeBallWrite(EYE_CEN);
  eyelidWrite(LID_OPEN_ANGLE);
  digitalWrite(LED_PIN_1, LOW);
  digitalWrite(LED_PIN_2, LOW);

  delay(500);
  lastPingMs = millis();
  // 开机为待机：需超声波 / 红外 / 摇杆触发
  Serial.println(F("三合一就绪：超声波 / 红外 / 摇杆（开机待机）"));
}

// ================= 主循环 =================
void loop() {
  readJoystick();   // 摇杆（偏离中位立即接管并持锁，回中释放）
  checkHold();      // 超声波（回差 + 防抖，进入 <10cm 切换启动/停止；摇杆持锁时屏蔽）
  readIR();         // 红外（D 启动 / B 双眼睑眨眼 / A 停止；摇杆持锁时屏蔽）
  animUpdate();     // 执行当前动作
}
