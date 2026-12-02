/*
  s03_speed_pid.ino ― 学習ステップ③ モーター回転速度のPID制御 (左輪のみで学習)

  目標速度 [mm/s] を与えると、エンコーダで測った実速度が目標に近づくように
  PWMデューティを自動調整する。

    誤差 e = 目標速度 − 実速度
    デューティ = フィードフォワード + Kp·e + Ki·∫e dt + Kd·de/dt

  フィードフォワード (FF): 「この速度ならだいたいこのデューティ」という予想値。
    ステップ①の実験 (デューティと回転数の関係) から求める。PIDは残りのずれだけ直せばよい。

  シリアルモニタ (またはシリアルプロッタ) で操作:
    v300     → 目標 300 mm/s
    p0.002   → Kp を変更     i0.01 → Ki を変更     d0 → Kd を変更
  出力: 目標, 実速度, デューティ×1000  (シリアルプロッタでグラフになる)
*/

const int PWM_L = 25, DIR_L = 26;
const int ENC_L_A = 34, ENC_L_B = 35;
const int PWM_FREQ = 20000, PWM_BITS = 10, PWM_MAX = 1023;

const float WHEEL_D_MM = 150.0;          // 車輪直径 (実測値を入れる)
const float COUNTS_PER_REV = 64 * 70;    // 車輪1回転のカウント (ステップ②で実測した値を入れる)
const float MM_PER_COUNT = PI * WHEEL_D_MM / COUNTS_PER_REV;
const float FF_GAIN = 1.0 / 1100.0;      // デューティ / (mm/s)  … 1100mm/s で duty 100% と仮定 (要実測)

float Kp = 0.0015, Ki = 0.010, Kd = 0.0;
float target = 0;                         // 目標速度 [mm/s]

volatile long countL = 0;
volatile uint8_t stateL = 0;
const int8_t QDEC[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};
void IRAM_ATTR isrL() {
  uint8_t s = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  countL += QDEC[(stateL << 2) | s];
  stateL = s;
}

void setMotor(float duty) {
  duty = constrain(duty, -1.0f, 1.0f);
  digitalWrite(DIR_L, duty >= 0 ? HIGH : LOW);
  ledcWrite(PWM_L, (int)(fabs(duty) * PWM_MAX));
}

void setup() {
  Serial.begin(115200);
  pinMode(DIR_L, OUTPUT);
  ledcAttach(PWM_L, PWM_FREQ, PWM_BITS);
  pinMode(ENC_L_A, INPUT); pinMode(ENC_L_B, INPUT);
  attachInterrupt(ENC_L_A, isrL, CHANGE); attachInterrupt(ENC_L_B, isrL, CHANGE);
}

void loop() {
  // ---- コマンド受付 ----
  if (Serial.available()) {
    char c = Serial.read();
    float val = Serial.parseFloat();
    if (c == 'v') target = val;
    if (c == 'p') Kp = val;
    if (c == 'i') Ki = val;
    if (c == 'd') Kd = val;
  }

  // ---- 10ms ごとの制御周期 ----
  static uint32_t tPrev = micros();
  static long cPrev = 0;
  static float integ = 0, ePrev = 0, vFilt = 0;
  uint32_t now = micros();
  if (now - tPrev < 10000) return;
  float dt = (now - tPrev) * 1e-6f;
  tPrev = now;

  noInterrupts(); long c = countL; interrupts();
  float v = (c - cPrev) * MM_PER_COUNT / dt;  // 実速度 [mm/s]
  cPrev = c;
  vFilt += 0.3f * (v - vFilt);                  // ローパスフィルタ (量子化ノイズを減らす)

  float e = target - vFilt;
  float deriv = (e - ePrev) / dt;
  ePrev = e;
  float u = FF_GAIN * target + Kp * e + Ki * (integ + e * dt) + Kd * deriv;
  if (u > -1.0f && u < 1.0f) integ += e * dt;   // アンチワインドアップ
  if (target == 0 && fabs(vFilt) < 5) { u = 0; integ = 0; }   // 停止指令では確実に止める
  setMotor(u);

  static int n = 0;
  if (++n % 5 == 0) Serial.printf("%.0f,%.0f,%.0f\n", target, vFilt, u * 1000);
}

/* 実験課題 (PIDゲイン調整の基本手順)
   1. Ki=0, Kd=0, FF=0 にして Kp だけ増やしていく → 振動し始める Kp を見つける。定常偏差が残ることを確認。
   2. FF を入れると、小さい Kp でも目標に近づくことを確認する。
   3. Ki を少しずつ増やす → 定常偏差が消える。大きすぎると行き過ぎ(オーバーシュート)・振動。
   4. 目標を 0→300mm/s に変えたときの応答をシリアルプロッタで記録し、
      立ち上がり時間・オーバーシュート量・整定時間を比べる。
   5. 車輪に負荷 (手で軽く押さえる・砂の上) をかけても速度が保たれることを確認する。
*/
