#include <Arduino.h>

/* =========================================================
 * ピン定義（元コードそのまま）
 * ========================================================= */

// --- フォトリフレクタ ---
#define PR_1_PIN 23
#define PR_2_PIN 22
#define PR_3_PIN 21
#define PR_4_PIN 19
#define PR_5_PIN 18
#define PR_6_PIN 5
#define PR_7_PIN 35
#define PR_8_PIN 34

const int sensor_pins[8] = {
  PR_1_PIN, PR_2_PIN, PR_3_PIN, PR_4_PIN,
  PR_5_PIN, PR_6_PIN, PR_7_PIN, PR_8_PIN
};

// --- DRV8833 左 ---
const int Motor_L1_F_PIN = 12;
const int Motor_L1_B_PIN = 13;
const int Motor_L2_F_PIN = 14;
const int Motor_L2_B_PIN = 27;
const int CONTROL_PIN_15 = 15;

// --- DRV8833 右 ---
const int Motor_R1_F_PIN = 32;
const int Motor_R1_B_PIN = 33;
const int Motor_R2_F_PIN = 26;
const int Motor_R2_B_PIN = 25;
const int CONTROL_PIN_2 = 2;

/* =========================================================
 * PWM 設定
 * ========================================================= */
const int PWM_FREQ = 20000;
const int PWM_RESOLUTION = 8;
const int MIN_DUTY = 160;
const int MAX_DUTY = 255;

/* =========================================================
 * 制御パラメータ
 * ========================================================= */
const int BASE_SPEED = 245;
const int RIGHT_MOTOR_OFFSET = -10;

const float Kp = 35.0;
const float Kd = 20.0;

/* =========================================================
 * FSM 定義
 * ========================================================= */
enum class TraceState {
  STOP,
  LONG_TERM_LOST,
  SHARP_EDGE,
  SHORT_TERM_LOST,
  NORMAL
};

TraceState currentState = TraceState::NORMAL;

/* =========================================================
 * センサ情報構造体
 * ========================================================= */
struct SensorInfo {
  int s[8];
  int blackCount;
  bool leftEdgeBlack;
  bool rightEdgeBlack;
  float weightedError;
};

/* =========================================================
 * SHARP_EDGE / LOST パラメータ
 * ========================================================= */

// error は概ね -400 ～ +400
const float SHARP_EDGE_ERROR_DELTA_THRESHOLD = 200.0;

// BASE_SPEED(210)より少し弱め
const int SHARP_EDGE_TURN_SPEED = 140;

// 非ブロッキング停止時間
const unsigned long SHARP_EDGE_STOP_MS = 300;

// 完全ロスト時間
const unsigned long LONG_LOST_THRESHOLD_MS = 7000;

/* =========================================================
 * グローバル変数
 * ========================================================= */
float lastValidError = 0.0;
float prevErrorForPD = 0.0;

unsigned long lostStartTime = 0;
unsigned long sharpEdgeEnterTime = 0;

/* =========================================================
 * モーター制御（元コード流用）
 * ========================================================= */
void setMotorSpeed(int pinF, int pinB, int speedValue) {
  if (speedValue == 0) {
    ledcWrite(pinF, 0);
    ledcWrite(pinB, 0);
    return;
  }

  int absSpeed = constrain(abs(speedValue), 0, 255);
  int duty = map(absSpeed, 0, 255, MIN_DUTY, MAX_DUTY);

  if (speedValue > 0) {
    ledcWrite(pinF, duty);
    ledcWrite(pinB, 0);
  } else {
    ledcWrite(pinF, 0);
    ledcWrite(pinB, duty);
  }
}

void drive(int leftSpeed, int rightSpeed) {
  setMotorSpeed(Motor_L1_F_PIN, Motor_L1_B_PIN, leftSpeed);
  setMotorSpeed(Motor_L2_F_PIN, Motor_L2_B_PIN, leftSpeed);

  int adjRight = rightSpeed;
  if (rightSpeed > 0) {
    adjRight += RIGHT_MOTOR_OFFSET;
  }

  setMotorSpeed(Motor_R1_F_PIN, Motor_R1_B_PIN, adjRight);
  setMotorSpeed(Motor_R2_F_PIN, Motor_R2_B_PIN, adjRight);
}

/* =========================================================
 * センサ読み取り
 * ========================================================= */
SensorInfo readSensors() {
  SensorInfo info;
  info.blackCount = 0;
  info.weightedError = 0;

  const int weights[8] = {4, 3, 2, 1, -1, -2, -3, -4};
  long weightedSum = 0;

  for (int i = 0; i < 8; i++) {
    info.s[i] = !digitalRead(sensor_pins[i]);
    if (info.s[i]) {
      weightedSum += weights[i] * 100;
      info.blackCount++;
    }
  }

  info.rightEdgeBlack = info.s[0];
  info.leftEdgeBlack  = info.s[7];

  if (info.blackCount > 0) {
    info.weightedError = weightedSum / info.blackCount;
  }

  return info;
}

/* =========================================================
 * 状態遷移判定（最終版）
 * ========================================================= */
TraceState decideNextState(
  TraceState state,
  const SensorInfo& sensor,
  float errorDelta,
  unsigned long lostDuration
) {
  // --- 強制遷移 ---
  if (sensor.blackCount == 8) {
    return TraceState::STOP;
  }

  if (lostDuration >= LONG_LOST_THRESHOLD_MS) {
    return TraceState::LONG_TERM_LOST;
  }

  // --- SHARP_EDGE 継続 ---
  if (state == TraceState::SHARP_EDGE) {
    if (!sensor.leftEdgeBlack &&
        !sensor.rightEdgeBlack &&
        sensor.blackCount >= 1) {
      return TraceState::NORMAL;
    }
    return TraceState::SHARP_EDGE;
  }

  // --- SHARP_EDGE 進入 ---
  // 右端3つ(0,1,2) または 左端3つ(5,6,7) が同時に黒なら急カーブと判定
  bool isCorner = (sensor.s[0] && sensor.s[1] && sensor.s[2]) || 
                  (sensor.s[5] && sensor.s[6] && sensor.s[7]);

  if ((state == TraceState::NORMAL ||
       state == TraceState::SHORT_TERM_LOST) &&
      isCorner &&
      abs(errorDelta) > SHARP_EDGE_ERROR_DELTA_THRESHOLD) {
    return TraceState::SHARP_EDGE;
  }

  // --- SHORT_TERM_LOST ---
  if (sensor.blackCount == 0) {
    return TraceState::SHORT_TERM_LOST;
  }

  return TraceState::NORMAL;
}

/* =========================================================
 * setup()
 * ========================================================= */
void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 8; i++) {
    pinMode(sensor_pins[i], INPUT);
  }

  int outputPins[] = {
    Motor_L1_F_PIN, Motor_L1_B_PIN, Motor_L2_F_PIN, Motor_L2_B_PIN,
    Motor_R1_F_PIN, Motor_R1_B_PIN, Motor_R2_F_PIN, Motor_R2_B_PIN,
    CONTROL_PIN_15, CONTROL_PIN_2
  };

  for (int pin : outputPins) {
    pinMode(pin, OUTPUT);
  }

  digitalWrite(CONTROL_PIN_15, HIGH);
  digitalWrite(CONTROL_PIN_2, HIGH);

  int pwmPins[] = {
    Motor_L1_F_PIN, Motor_L1_B_PIN, Motor_L2_F_PIN, Motor_L2_B_PIN,
    Motor_R1_F_PIN, Motor_R1_B_PIN, Motor_R2_F_PIN, Motor_R2_B_PIN
  };

  for (int p : pwmPins) {
    ledcAttach(p, PWM_FREQ, PWM_RESOLUTION);
    ledcWrite(p, 0);
  }

  pinMode(0, INPUT_PULLUP);
  while (digitalRead(0) == HIGH) delay(100);

  Serial.println("GO!");
  delay(1000);
}

/* =========================================================
 * loop()
 * ========================================================= */
void loop() {
  SensorInfo sensor = readSensors();

  // ロスト時間管理
  if (sensor.blackCount == 0) {
    if (lostStartTime == 0) lostStartTime = millis();
  } else {
    lostStartTime = 0;
  }

  unsigned long lostDuration =
    (lostStartTime > 0) ? millis() - lostStartTime : 0;

  // error / errorDelta
  float error = sensor.weightedError;
  float errorDelta = 0;

  if (sensor.blackCount > 0) {
    errorDelta = error - lastValidError;
    lastValidError = error;
  } else {
    // センサロスト時はerrorDeltaを0にして急変検知を無効化
    errorDelta = 0;
  }

  TraceState nextState =
    decideNextState(currentState, sensor, errorDelta, lostDuration);

  bool justEnteredSharpEdge =
    (currentState != TraceState::SHARP_EDGE &&
     nextState == TraceState::SHARP_EDGE);

  if (justEnteredSharpEdge) {
    sharpEdgeEnterTime = millis();
  }

  currentState = nextState;

  /* ===== 状態別制御 ===== */

  switch (currentState) {
    case TraceState::STOP:
      drive(0, 0);
      break;

    case TraceState::LONG_TERM_LOST:
      drive(0, 0);
      break;

    case TraceState::SHARP_EDGE:
      if (millis() - sharpEdgeEnterTime < SHARP_EDGE_STOP_MS) {
        drive(0, 0);
        delay(1000);
      } else {
        // 端センサー優先、なければlastValidErrorで判断
        bool turnRight = sensor.rightEdgeBlack || 
                        (!sensor.leftEdgeBlack && lastValidError > 0);
        
        if (turnRight) {
          drive(+SHARP_EDGE_TURN_SPEED, -SHARP_EDGE_TURN_SPEED);
        } else {
          drive(-SHARP_EDGE_TURN_SPEED, +SHARP_EDGE_TURN_SPEED);
        }
      }
      break;

    case TraceState::SHORT_TERM_LOST:
      if (lastValidError > 0) {
        drive(BASE_SPEED + 30, BASE_SPEED - 30);
      } else {
        drive(BASE_SPEED - 30, BASE_SPEED + 30);
      }
      break;

    case TraceState::NORMAL: {
      float d = error - prevErrorForPD;
      prevErrorForPD = error;

      float turn = Kp * error + Kd * d;

      int left  = constrain(BASE_SPEED + turn, -255, 255);
      int right = constrain(BASE_SPEED - turn, -255, 255);

      drive(left, right);
      break;
    }
  }

  delay(2);
}
