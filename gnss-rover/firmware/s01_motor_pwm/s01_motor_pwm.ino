/*
  s01_motor_pwm.ino ― 学習ステップ① モーターのPWM制御 (ESP32 + Cytron MDD10A)

  ■ PWM (パルス幅変調) とは
    電圧を「ON/OFF の高速な繰り返し」にして、ONの割合(デューティ比)で平均電圧を変える。
      デューティ 50% → 12V × 0.5 = 平均 約6V 相当 → モーターは約半分の速さ
    周波数 20kHz にすると人の耳に聞こえない (低いと「キーン」と鳴る)。

  ■ MDD10A の使い方 (Sign-Magnitude 方式)
      PWM ピン: 速さ (デューティ比)
      DIR ピン: 回転方向 (HIGH/LOW)

  ■ 安全: 最初は車輪を浮かせた状態 (台の上) で試すこと!

  ESP32 Arduino core 3.x の書き方 (ledcAttach / ledcWrite) を使用。
  core 2.x の場合は ledcSetup + ledcAttachPin に読み替える。
*/

const int PWM_L = 25, DIR_L = 26;   // 左モーター
const int PWM_R = 27, DIR_R = 13;   // 右モーター
const int PWM_FREQ = 20000;         // 20 kHz
const int PWM_BITS = 10;            // 分解能 10bit → 0〜1023
const int PWM_MAX = (1 << PWM_BITS) - 1;

// duty: -1.0(後退最大) 〜 +1.0(前進最大)
void setMotor(int pwmPin, int dirPin, float duty) {
  duty = constrain(duty, -1.0f, 1.0f);
  digitalWrite(dirPin, duty >= 0 ? HIGH : LOW);
  ledcWrite(pwmPin, (int)(fabs(duty) * PWM_MAX));
}

void setup() {
  Serial.begin(115200);
  pinMode(DIR_L, OUTPUT);
  pinMode(DIR_R, OUTPUT);
  ledcAttach(PWM_L, PWM_FREQ, PWM_BITS);
  ledcAttach(PWM_R, PWM_FREQ, PWM_BITS);
  setMotor(PWM_L, DIR_L, 0);
  setMotor(PWM_R, DIR_R, 0);
  Serial.println("シリアルモニタに -100〜100 を入力すると、その%で両輪が回ります");
}

void loop() {
  if (Serial.available()) {
    int pct = Serial.parseInt();          // 例: 30 → 30%
    while (Serial.available()) Serial.read();
    float duty = pct / 100.0f;
    setMotor(PWM_L, DIR_L, duty);
    setMotor(PWM_R, DIR_R, duty);
    Serial.printf("デューティ %d%%  (平均電圧 約 %.1f V)\n", pct, 12.8 * fabs(duty));
  }
}

/* 実験課題
   1. デューティを 0,10,20,…100% と変え、車輪の回転数(rpm)を測ってグラフにする。
      → 何%から回り始めるか (不感帯) ? 回転数はデューティに比例するか?
   2. 左右で同じデューティを与えても回転数が違うのはなぜか? (個体差・摩擦)
      → これが ③ の速度PID制御が必要な理由になる。
*/
