/*
  s02_encoder.ino ― 学習ステップ② エンコーダの読み取り

  ■ 2相(A相・B相)インクリメンタルエンコーダ
    モーター軸の磁石とホールセンサで、90°ずれた2つのパルス A, B が出る。

        A: ‾‾|__|‾‾|__|‾‾      A が先に変化 → 正転
        B: _|‾‾|__|‾‾|__|      B が先に変化 → 逆転

    A, B の立ち上がり・立ち下がり全部を数える「4逓倍」で、
    Pololu 37D モーターはモーター軸1回転で 64 カウント。
    ギヤ比 70:1 なら 車輪1回転 = 64 × 70 = 4480 カウント (公称値。実測で確認する!)

  ■ 信号レベルに注意
    エンコーダを 5V で動かすと出力も 5V。ESP32 の入力は 3.3V まで!
    → 抵抗分圧 (10kΩ と 20kΩ) で 3.3V に下げてから入力する。(docs/06 参照)

  ■ 割り込み
    パルスは 1秒に数千回来るので、loop() で見張っていては取りこぼす。
    ピンの変化で自動的に呼ばれる「割り込み関数」で数える。
*/

const int ENC_L_A = 34, ENC_L_B = 35;   // 34,35 は入力専用ピン (内部プルアップなし)
const int ENC_R_A = 32, ENC_R_B = 33;

volatile long countL = 0, countR = 0;   // 割り込みで変わる変数には volatile を付ける
volatile uint8_t stateL = 0, stateR = 0;

// 前回の状態(2bit)と今回の状態(2bit)から、+1 / -1 / 0 を引く表
// 添字 = (前回AB << 2) | 今回AB
const int8_t QDEC[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};

void IRAM_ATTR isrL() {
  uint8_t s = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  countL += QDEC[(stateL << 2) | s];
  stateL = s;
}
void IRAM_ATTR isrR() {
  uint8_t s = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  countR -= QDEC[(stateR << 2) | s];    // 右モーターは左右対称に取り付けるので符号を反転
  stateR = s;
}

void setup() {
  Serial.begin(115200);
  pinMode(ENC_L_A, INPUT); pinMode(ENC_L_B, INPUT);
  pinMode(ENC_R_A, INPUT); pinMode(ENC_R_B, INPUT);
  attachInterrupt(ENC_L_A, isrL, CHANGE); attachInterrupt(ENC_L_B, isrL, CHANGE);
  attachInterrupt(ENC_R_A, isrR, CHANGE); attachInterrupt(ENC_R_B, isrR, CHANGE);
}

void loop() {
  noInterrupts();                 // 読む瞬間に値が変わらないよう、一瞬だけ割り込みを止める
  long l = countL, r = countR;
  interrupts();
  Serial.printf("左 %8ld   右 %8ld\n", l, r);
  delay(200);
}

/* 実験課題
   1. 車輪に印を付け、手でちょうど10回転させてカウントを読む → 1回転あたりのカウント数を求める。
   2. 車輪の直径をノギスで測り、1カウントあたりの移動距離 [mm] を計算する。
        1カウント = π × D / (1回転のカウント数)
   3. 車両を巻尺に沿って5m押して進め、計算距離と比べる。ずれの原因を考える (タイヤの沈み込み・滑り)。
*/
