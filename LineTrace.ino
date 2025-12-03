#include <Arduino.h>

// --- フォトリフレクタ ピン定義 ---
#define PR_1_PIN 23
#define PR_2_PIN 22
#define PR_3_PIN 21
#define PR_4_PIN 19
#define PR_5_PIN 18
#define PR_6_PIN 5
#define PR_7_PIN 35
#define PR_8_PIN 34

// --- DRV8833 No.1 (左側モーター) ---
const int Motor_L1_F_PIN = 12;
const int Motor_L1_B_PIN = 13;
const int Motor_L2_F_PIN = 14;
const int Motor_L2_B_PIN = 27;
const int CONTROL_PIN_15 = 15; // STBY

// --- DRV8833 No.2 (右側モーター) ---
const int Motor_R1_F_PIN = 32;
const int Motor_R1_B_PIN = 33;
const int Motor_R2_F_PIN = 26;
const int Motor_R2_B_PIN = 25;
const int CONTROL_PIN_2 = 2;   // STBY

// ピン番号配列 (右端:0 ～ 左端:7)
// s[0]が右端(PR_1), s[7]が左端(PR_8)
const int sensor_pins[8] = {PR_1_PIN, PR_2_PIN, PR_3_PIN, PR_4_PIN, PR_5_PIN, PR_6_PIN, PR_7_PIN, PR_8_PIN};

// --- PWM 設定 ---
const int PWM_FREQ = 20000;
const int PWM_RESOLUTION = 8;
const int MIN_DUTY = 160;   
const int MAX_DUTY = 255;

// --- 制御パラメータ (要調整) ---
const int BASE_SPEED = 210; // 基本速度
// ★左寄りを直すための補正値。右モーターが強すぎるならマイナス、弱いならプラスにする
const int RIGHT_MOTOR_OFFSET = -10; 

// PD制御ゲイン (挙動を見て調整してください)
const float Kp = 35.0; // 比例ゲイン（ズレに対する反応の強さ）
const float Kd = 20.0;  // 微分ゲイン（振動を抑えるブレーキ役）

// 変数
float last_error = 0; // 前回の偏差（D制御用）

// --- ロボットの制御用関数 ---

// モーター制御関数
void setMotorSpeed(int pinF, int pinB, int speedValue) {
  if (speedValue == 0) {
    ledcWrite(pinF, 0);
    ledcWrite(pinB, 0);
    return;
  }

  // デューティ比計算
  int absSpeed = constrain(abs(speedValue), 0, 255);
  int duty = 0;
  
  if (absSpeed > 0) {
    duty = map(absSpeed, 0, 255, MIN_DUTY, MAX_DUTY);
  }

  if (speedValue > 0) {
    ledcWrite(pinF, duty);
    ledcWrite(pinB, 0);
  } else {
    ledcWrite(pinF, 0);
    ledcWrite(pinB, duty);
  }
}

void drive(int leftSpeed, int rightSpeed) {
  // 左モーター出力
  setMotorSpeed(Motor_L1_F_PIN, Motor_L1_B_PIN, leftSpeed);
  setMotorSpeed(Motor_L2_F_PIN, Motor_L2_B_PIN, leftSpeed);
  
  // 右モーター出力 (個体差補正を追加)
  int adjRight = rightSpeed;
  if (rightSpeed > 0) {
     // 前進時のみバイアスを適用（または必要に応じて常時適用）
     adjRight += RIGHT_MOTOR_OFFSET; 
  }
  setMotorSpeed(Motor_R1_F_PIN, Motor_R1_B_PIN, adjRight);
  setMotorSpeed(Motor_R2_F_PIN, Motor_R2_B_PIN, adjRight);
}

void setup() {
  Serial.begin(115200);

  // センサーピン設定
  for (int i = 0; i < 8; i++) {
    pinMode(sensor_pins[i], INPUT); 
  }

  // モーターピン出力設定
  int outputPins[] = {
    Motor_L1_F_PIN, Motor_L1_B_PIN, Motor_L2_F_PIN, Motor_L2_B_PIN,
    Motor_R1_F_PIN, Motor_R1_B_PIN, Motor_R2_F_PIN, Motor_R2_B_PIN,
    CONTROL_PIN_15, CONTROL_PIN_2
  };
  
  for(int pin : outputPins) {
    pinMode(pin, OUTPUT);
  }

  // STBY解除
  digitalWrite(CONTROL_PIN_15, HIGH);
  digitalWrite(CONTROL_PIN_2, HIGH);

  // PWM初期化
  int motorPwmPins[] = {
    Motor_L1_F_PIN, Motor_L1_B_PIN, Motor_L2_F_PIN, Motor_L2_B_PIN,
    Motor_R1_F_PIN, Motor_R1_B_PIN, Motor_R2_F_PIN, Motor_R2_B_PIN
  };

  for (int p : motorPwmPins) {
    ledcAttach(p, PWM_FREQ, PWM_RESOLUTION);
    ledcWrite(p, 0);
  }
  
  Serial.println("Robot Ready.");
  delay(1000); 

  pinMode(0, INPUT_PULLUP);
  
  // ボタン待ち
  while (digitalRead(0) == HIGH) {
    delay(100); 
  }

  Serial.println("GO!");
  delay(1000); 
}

void loop() {
  // --- 1. センサー読み取りと位置計算 ---
  int s[8];
  long weighted_sum = 0;
  int sensor_count = 0;
  
  // 各センサーに「重み」をつける
  // 右端(0)をプラス、左端(7)をマイナスとして計算
  // センサー配置: [7][6][5][4] [3][2][1][0]
  // 重み付け:    -4 -3 -2 -1   +1 +2 +3 +4
  int weights[8] = {4, 3, 2, 1, -1, -2, -3, -4};

  for (int i = 0; i < 8; i++) {
    s[i] = !digitalRead(sensor_pins[i]); // 黒=1, 白=0
    if (s[i] == 1) {
      weighted_sum += weights[i] * 100; // 100倍して計算精度を確保
      sensor_count++;
    }
  }

  // --- 2. PD制御計算 ---
  float error = 0;
  
  if (sensor_count > 0) {
    // 重心位置による誤差計算
    error = weighted_sum / sensor_count;
    // ラインを見失ったときのために、前回の誤差方向を記憶しておく
    last_error = error;
  } else {
    // ラインを完全に見失った場合 (sensor_count == 0)
    // 直前の誤差に基づいて最大旋回を継続する（急カーブではみ出した時の対策）
    if (last_error > 0) error = 400; // 右へロスト -> 右旋回継続
    else error = -400;               // 左へロスト -> 左旋回継続
  }

  // PD計算: P(比例項) + D(微分項)
  // errorが正(右寄りのセンサー反応) -> 右へ曲がりたい -> 左モーター上げ、右モーター下げ
  // errorが負(左寄りのセンサー反応) -> 左へ曲がりたい -> 右モーター上げ、左モーター下げ
  
  // D制御用に変化量を取得
  // (注: ループ速度が一定でない簡易実装ではあるが、実用上はこれで機能する)
  static float prev_error_val = 0;
  float d_term = error - prev_error_val;
  prev_error_val = error;

  // 操舵量 (Turn) の計算
  float turn = (Kp * error) + (Kd * d_term);

  // --- 3. モーター速度決定 ---
  int left_speed = BASE_SPEED + turn;
  int right_speed = BASE_SPEED - turn;

  // 値の制限 (MAXスピードを超えないように、また逆回転許容)
  left_speed = constrain(left_speed, -255, 255);
  right_speed = constrain(right_speed, -255, 255);

  drive(left_speed, right_speed);

  // デバッグ用 (遅くなるので本番はコメントアウト)
  // Serial.print("Err:"); Serial.print(error);
  // Serial.print(" L:"); Serial.print(left_speed);
  // Serial.print(" R:"); Serial.println(right_speed);
  
  delay(2); // 計算安定用のごく短いウェイト
}