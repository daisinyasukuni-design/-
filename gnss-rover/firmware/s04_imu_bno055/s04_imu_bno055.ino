/*
  s04_imu_bno055.ino ― 学習ステップ⑦ IMU による車体方位の取得 (BNO055, I2C)

  必要ライブラリ (Arduino IDE ライブラリマネージャで入れる):
    "Adafruit BNO055" と "Adafruit Unified Sensor"

  ■ BNO055 は内部でセンサフュージョン(複数センサの統合)をして角度を出してくれる。
  ■ モード
    NDOF    : 加速度+ジャイロ+地磁気 → 絶対方位 (北基準)。ただしモーターや鉄で狂いやすい!
    IMUPLUS : 加速度+ジャイロのみ  → 相対方位 (起動時の向きが0)。磁気の影響を受けない。
    → このプロジェクトでは IMUPLUS を使い、「北」は GNSS から求める。(rover/heading.py)

  ■ 実験: NDOF と IMUPLUS の両方で、モーターを回したとき方位がどう変わるか比べよう。
         (モーターの近く、鉄板の上、電流を流したとき…)

  ※ Raspberry Pi に BNO055 を I2C 接続すると、クロックストレッチの問題で通信エラーが
     起きやすいことが知られている。そのため IMU は ESP32 に接続する構成にしている。
*/

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

Adafruit_BNO055 bno(55, 0x28, &Wire);   // ADR ピンを HIGH にした場合は 0x29

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);                     // SDA=21, SCL=22
  if (!bno.begin(OPERATION_MODE_IMUPLUS)) {
    Serial.println("BNO055 が見つかりません。配線とアドレスを確認");
    while (1) delay(100);
  }
  bno.setExtCrystalUse(true);
}

void loop() {
  sensors_event_t ev;
  bno.getEvent(&ev, Adafruit_BNO055::VECTOR_EULER);
  imu::Vector<3> gyro = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
  uint8_t sys, g, a, m;
  bno.getCalibration(&sys, &g, &a, &m);
  // ev.orientation.x : 方位 0〜360° (時計回りに増える)
  // gyro.z()        : Z軸まわりの角速度。基板を上向きに付けると「反時計回りが+」
  //                   → プロジェクトの約束 (時計回り+) に合わせて符号を反転して使う
  Serial.printf("方位 %7.2f°  角速度 %7.2f°/s  較正(ジャイロ)=%d\n",
                ev.orientation.x, -gyro.z(), g);
  delay(100);
}

/* 実験課題
   1. 車体を床の上で正確に 90° 回して (床にテープで直角を作る)、表示が 90° 変わるか確認。
      角速度の単位 (deg/s か rad/s か) もこの実験で確かめる。
   2. 10分間静止させて方位がどれだけずれるか (ドリフト) を記録する → ○°/分。
      → この値から、GNSS での補正がどのくらいの頻度で必要か考える。
*/
