/*
  rover_esp32.ino ― 走行用 ESP32 ファームウェア (ステップ①〜③⑦⑩の統合版)

  役割 (リアルタイム性が必要な「下位の制御」):
    - 左右車輪の速度 PID 制御 (100 Hz)
    - エンコーダの計数・走行距離の積算
    - IMU (BNO055) の角速度・方位の取得
    - 非常停止回路の状態監視
    - Raspberry Pi との通信 (USBシリアル 115200bps)
    - ウォッチドッグ: 0.3 秒以上指令が来なければ停止

  通信 (1行1メッセージ、改行で区切る):
    受信  V,<左mm/s>,<右mm/s>
    送信  T,<ms>,<左実速度mm/s>,<右実速度mm/s>,<左累積mm>,<右累積mm>,<方位deg>,<角速度deg/s 右回り+>,<非常停止 0/1>

  ※ このプログラムの停止処理は「ソフトウェアによる停止」。
    人が押す非常停止ボタン・無線停止はリレーでモーター電源そのものを遮断する (docs/06)。
*/

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

// ---------------- ピン割り当て (docs/06 の配線表と一致させる) ----------------
const int PWM_L = 25, DIR_L = 26;
const int PWM_R = 27, DIR_R = 13;
const int ENC_L_A = 34, ENC_L_B = 35;
const int ENC_R_A = 32, ENC_R_B = 33;
const int ESTOP_SENSE = 39;   // フォトカプラでモーター電源(リレー後)を監視。LOW=通電中, HIGH=遮断中 (外付け10kΩプルアップ)
const int LED_STATUS = 2;

// ---------------- 車両パラメータ (実測して書き換える) ----------------
const float WHEEL_D_MM = 150.0;
const float COUNTS_PER_REV = 64 * 70;
const float MM_PER_COUNT = PI * WHEEL_D_MM / COUNTS_PER_REV;
const float FF_GAIN = 1.0 / 1100.0;      // duty / (mm/s)
const float V_LIMIT = 800;               // 指令速度の上限 [mm/s] (安全のため)
const float ACC_LIMIT = 600;             // 加速度の上限 [mm/s^2] (急発進で滑らないように)
const uint32_t CMD_TIMEOUT_MS = 300;

float Kp = 0.0015, Ki = 0.010;

const int PWM_FREQ = 20000, PWM_BITS = 10, PWM_MAX = 1023;
const int8_t QDEC[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};

Adafruit_BNO055 bno(55, 0x28, &Wire);
bool imuOk = false;

// ---------------- 1輪分の制御をまとめた構造体 ----------------
struct Wheel {
  int pwmPin, dirPin;
  volatile long count = 0;
  volatile uint8_t state = 0;
  long cPrev = 0;
  float target = 0;      // 目標速度 (加速度制限後)
  float cmd = 0;         // Pi からの指令
  float v = 0;           // 実速度 (フィルタ後)
  float integ = 0;
  float duty = 0;

  void drive(float d) {
    d = constrain(d, -1.0f, 1.0f);
    duty = d;
    digitalWrite(dirPin, d >= 0 ? HIGH : LOW);
    ledcWrite(pwmPin, (int)(fabs(d) * PWM_MAX));
  }

  void update(float dt, bool enable) {
    noInterrupts(); long c = count; interrupts();
    float vRaw = (c - cPrev) * MM_PER_COUNT / dt;
    cPrev = c;
    v += 0.3f * (vRaw - v);

    // 加速度制限: 目標を少しずつ指令値へ近づける
    float step = ACC_LIMIT * dt;
    target += constrain(cmd - target, -step, step);

    if (!enable) {                         // 停止状態: 出力0・積分リセット
      target = 0; integ = 0; drive(0);
      return;
    }
    float e = target - v;
    float u = FF_GAIN * target + Kp * e + Ki * (integ + e * dt);
    if (u > -1.0f && u < 1.0f) integ += e * dt;
    if (target == 0 && fabs(v) < 5) { u = 0; integ = 0; }
    drive(u);
  }
};

Wheel L{PWM_L, DIR_L}, R{PWM_R, DIR_R};

void IRAM_ATTR isrL() {
  uint8_t s = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  L.count += QDEC[(L.state << 2) | s];
  L.state = s;
}
void IRAM_ATTR isrR() {
  uint8_t s = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  R.count -= QDEC[(R.state << 2) | s];
  R.state = s;
}

uint32_t lastCmdMs = 0;
char buf[64];
int bufLen = 0;

void handleLine(char *line) {
  // "V,300,280" を解析
  if (line[0] == 'V' && line[1] == ',') {
    float vl, vr;
    if (sscanf(line + 2, "%f,%f", &vl, &vr) == 2) {
      L.cmd = constrain(vl, -V_LIMIT, V_LIMIT);
      R.cmd = constrain(vr, -V_LIMIT, V_LIMIT);
      lastCmdMs = millis();
    }
  } else if (line[0] == 'K') {            // 調整用: "K,0.0015,0.01"
    sscanf(line + 2, "%f,%f", &Kp, &Ki);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(DIR_L, OUTPUT); pinMode(DIR_R, OUTPUT);
  ledcAttach(PWM_L, PWM_FREQ, PWM_BITS);
  ledcAttach(PWM_R, PWM_FREQ, PWM_BITS);
  L.drive(0); R.drive(0);
  pinMode(ENC_L_A, INPUT); pinMode(ENC_L_B, INPUT);
  pinMode(ENC_R_A, INPUT); pinMode(ENC_R_B, INPUT);
  attachInterrupt(ENC_L_A, isrL, CHANGE); attachInterrupt(ENC_L_B, isrL, CHANGE);
  attachInterrupt(ENC_R_A, isrR, CHANGE); attachInterrupt(ENC_R_B, isrR, CHANGE);
  pinMode(ESTOP_SENSE, INPUT);
  pinMode(LED_STATUS, OUTPUT);
  Wire.begin(21, 22);
  imuOk = bno.begin(OPERATION_MODE_IMUPLUS);
  if (imuOk) bno.setExtCrystalUse(true);
}

void loop() {
  // ---- 受信 (1文字ずつためて、改行で1行完成) ----
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufLen > 0) { buf[bufLen] = 0; handleLine(buf); bufLen = 0; }
    } else if (bufLen < (int)sizeof(buf) - 1) {
      buf[bufLen++] = c;
    }
  }

  // ---- 100 Hz の制御 ----
  static uint32_t tPrev = micros();
  uint32_t now = micros();
  if (now - tPrev < 10000) return;
  float dt = (now - tPrev) * 1e-6f;
  tPrev = now;

  bool estop = digitalRead(ESTOP_SENSE) == HIGH;             // フォトカプラOFF = モーター電源が切れている
  bool timeout = millis() - lastCmdMs > CMD_TIMEOUT_MS;      // Pi からの指令途絶
  bool enable = !estop && !timeout;
  if (!enable) { L.cmd = 0; R.cmd = 0; }
  L.update(dt, enable);
  R.update(dt, enable);
  digitalWrite(LED_STATUS, enable ? HIGH : (millis() / 250) % 2);   // 停止中は点滅

  // ---- 20 Hz でテレメトリ送信 ----
  static int n = 0;
  if (++n % 5 == 0) {
    float yaw = NAN, rate = 0;
    if (imuOk) {
      sensors_event_t ev;
      bno.getEvent(&ev, Adafruit_BNO055::VECTOR_EULER);
      yaw = ev.orientation.x;
      rate = -bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE).z();   // 右回り+ に変換
    }
    noInterrupts(); long cl = L.count, cr = R.count; interrupts();
    Serial.printf("T,%lu,%.0f,%.0f,%.0f,%.0f,%.2f,%.2f,%d\n", millis(), L.v, R.v,
                  cl * MM_PER_COUNT, cr * MM_PER_COUNT, yaw, rate, estop ? 1 : 0);
  }
}
