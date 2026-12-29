#include <Servo.h>

// ============================================================
// 超声波V1 —— 保留原超声波引脚，动作 = 眼球左右扫动 + 眼睑眨眼
// 引脚（沿用超声波V1.txt 原样）：
//   眼球 servo_4(D4) / servo_8(D8)
//   眼睑 servo_6(D6) / servo_11(D11)
//   超声波 trig=A2 / echo=A3，指示 LED D7 / D10
// 触发规则（toggle：启动/停止共用同一进入条件 <10cm，边沿触发）：
//   待机时手一进入(<10cm) → 立即启动（自动演示 100 轮）
//   动作中手再进入(<10cm) → 立即停止并回原位
//   进入为边沿触发（手离开后再进入才算新一次），无冷却期、无需长按
// 每轮动作（共 100 轮，每轮 1 次眨眼）：
//   眼球平滑左扫(10°)→停400ms→右扫(170°)→停400ms→回中(90°)
//   →眼睑眨眼一次(120°→10°→120°，约 1.47 秒)→睁眼停 3 秒 → 下一轮
// 参数：眨眼每 67ms 走 10°（匹配舵机 0.2s/30° 真实转速）；眼球每 15ms 走 2°；ROUND_HOLD=3000ms
// 原简单动作版已备份为 超声波V1_原简单动作版备份.txt
// ============================================================

Servo servo_4, servo_8, servo_6, servo_11;

const int trigPin = A2;
const int echoPin = A3;
const int LED_PIN_1 = 7;
const int LED_PIN_2 = 10;

const long TOUCH_DIST_CM = 10;

// ==================== 状态机（每轮 1 次眨眼）====================
const uint8_t STAGE_IDLE        = 0;
const uint8_t STAGE_LOOK_LEFT   = 5;
const uint8_t STAGE_WAIT_L      = 6;
const uint8_t STAGE_LOOK_RIGHT  = 9;
const uint8_t STAGE_WAIT_R      = 10;
const uint8_t STAGE_BACK_CENTER = 17;
const uint8_t STAGE_BLINK       = 8;
const uint8_t STAGE_ROUND_HOLD  = 19;   // 眨眼后睁眼保持 3 秒

uint8_t  animStage  = STAGE_IDLE;
unsigned long stageTimer = 0;
const unsigned long PAUSE = 400;
const unsigned long ROUND_HOLD_MS = 3000;   // 眨眼后睁眼停 3 秒
const int  LID_OPEN_ANGLE  = 120;            // 睁眼位 120°（120°→10°→120°）
const int  LID_CLOSE_ANGLE = 10;             // 闭眼位 10°（不完全闭合）
const unsigned long LID_STEP_MS = 67;       // 每 67ms 走一步（匹配舵机 0.2s/30° 真实转速）
const int  LID_STEP_DEG = 10;               // 每步走 10°（单次眨眼 120→10→120 约 1.47 秒）
int  eyeCurrent = 90, blinkAngle = LID_OPEN_ANGLE, loopCount = 0;
const int MAX_ROUND = 100;

unsigned long smoothTmr = 0;
unsigned long blinkTmr  = 0;
int  blinkDir = -1;

// ==================== 超声波遮挡状态 ====================
bool touchActive = false;   // 手是否处于遮挡中（边沿触发用：离开后再进入才算新一次）

// ---------- 底层动作（按超声波V1引脚：眼球 4/8，眼睑 6/11）----------
void eyeBallWrite(int deg) {
  servo_4.write(deg); servo_8.write(deg);
  eyeCurrent = deg;
}
void eyelidWrite(int deg) {
  servo_6.write(deg); servo_11.write(deg);
}

// ---------- 平滑转眼球 ----------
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

// ---------- 眨眼一次（120°→10°→120°，每 67ms 走 10°，约 1.47 秒）----------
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

void setStage(uint8_t s) {
  animStage = s;
  stageTimer = millis();
}

void stopAll() {
  setStage(STAGE_IDLE);
  loopCount  = 0;
  smoothTmr  = 0;
  blinkTmr   = 0;
  blinkDir   = -1;
}

// ---------- 启动 ----------
void startD() {
  loopCount = 0;
  blinkAngle = LID_OPEN_ANGLE;
  blinkDir = -1;
  eyelidWrite(LID_OPEN_ANGLE);
  setStage(STAGE_LOOK_LEFT);
  Serial.println("手进入(<10cm) → 启动：眼球左右扫动+眨眼，100轮");
}

// ---------- 关闭：停止并回原位 ----------
void stopAndCenter() {
  stopAll();
  eyeBallWrite(90);
  eyelidWrite(LID_OPEN_ANGLE);
  blinkAngle = LID_OPEN_ANGLE;
  blinkDir   = -1;
  Serial.println("手再进入(<10cm) → 停止：全部停止并回原位");
}

// ---------- 每轮状态机：左扫→右扫→回中→眨眼→停3秒→下一轮 ----------
void animUpdate() {
  if (animStage == STAGE_IDLE) return;
  switch (animStage) {
    case STAGE_LOOK_LEFT:    if (smoothEye(10, 2, 15))  setStage(STAGE_WAIT_L);  break;
    case STAGE_WAIT_L:       if (millis() - stageTimer >= PAUSE) setStage(STAGE_LOOK_RIGHT); break;
    case STAGE_LOOK_RIGHT:   if (smoothEye(170, 2, 15)) setStage(STAGE_WAIT_R);  break;
    case STAGE_WAIT_R:       if (millis() - stageTimer >= PAUSE) setStage(STAGE_BACK_CENTER); break;
    case STAGE_BACK_CENTER:  if (smoothEye(90, 2, 15)) { blinkAngle = LID_OPEN_ANGLE; setStage(STAGE_BLINK); } break;

    case STAGE_BLINK:
      if (blinkOnce()) {                 // 一次眨眼完成（约 1.47 秒）
        eyelidWrite(LID_OPEN_ANGLE);
        setStage(STAGE_ROUND_HOLD);      // 睁眼停 3 秒
      }
      break;

    case STAGE_ROUND_HOLD:
      if (millis() - stageTimer >= ROUND_HOLD_MS) {
        loopCount++;
        if (loopCount >= MAX_ROUND) {
          stopAll();
          eyelidWrite(LID_OPEN_ANGLE);
        } else {
          setStage(STAGE_LOOK_LEFT);     // 进入下一轮
        }
      }
      break;

    default: stopAll(); break;
  }
}

// ================= 超声波测距 =================
long getDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 30000UL);   // 30ms 超时防阻塞
  return duration * 0.034 / 2;
}

// ================= 触碰检测：进入即触发（启动 / 停止 toggle）=================
void checkHold() {
  long d = getDistance();
  bool near = (d > 0 && d < TOUCH_DIST_CM);   // 启动与停止共用此进入条件（边沿触发）

  if (near && !touchActive) {              // 手刚进入的那一刻，只判定一次
    touchActive = true;
    digitalWrite(LED_PIN_1, HIGH);
    digitalWrite(LED_PIN_2, HIGH);
    Serial.println("检测到手，进入遮挡");
    if (animStage == STAGE_IDLE) {
      startD();                            // 待机：立即启动
    } else {
      stopAndCenter();                     // 动作中：立即停止并回原位
    }
  } else if (!near && touchActive) {       // 手离开：只复位，不判定
    touchActive = false;
    digitalWrite(LED_PIN_1, LOW);
    digitalWrite(LED_PIN_2, LOW);
    Serial.println("手离开");
  }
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

  eyeBallWrite(90);
  eyelidWrite(LID_OPEN_ANGLE);
  digitalWrite(LED_PIN_1, LOW);
  digitalWrite(LED_PIN_2, LOW);

  delay(500);   // 与三合一验证版一致：上电后等 500ms 再进入主循环
  Serial.println("就绪：手进入(<10cm)=启动；手再进入(<10cm)=停止回原位；左扫+右扫+回中+眨眼约1.47秒+停3秒，100轮");
}

// ================= 主循环 =================
void loop() {
  checkHold();
  animUpdate();
}
