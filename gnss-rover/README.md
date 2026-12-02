# GNSSを活用した自律走行模型車（将来：グラウンド用ラインカー）

岐阜県立岐阜工業高校 航空機械工学科 課題研究のための設計資料とプログラム一式。

## 提案の要点（まとめ）

| 項目 | 提案 |
|---|---|
| 測位 | u-blox ZED-F9P×2台による **自前の固定基地局RTK**（月額費用0円）。VRSは比較用、CLASは学習用 |
| 制御 | **Raspberry Pi（Python：経路追従）＋ESP32（C++：車輪速度PID）**。Pixhawk＋ArduPilotは比較・発展課題 |
| 経路追従 | **Pure Pursuit＋積分補正**。PIDは車輪の速度制御に使い、PIDによる操舵も比較用に実装した |
| 車体 | 2輪独立駆動＋後輪キャスター、φ150の車輪、トレッド300mm、全長450mm、設計総重量12kg |
| 方位 | ジャイロとRTKの移動方向による推定（地磁気は使わない）。30万円案ではムービングベースRTK |
| 安全 | 非常停止ボタンと無線停止 → 自己保持回路 → リレーで**モーター電源を物理的に遮断**。さらにソフトウェアでも多重に監視 |
| 予算 | 10万円案（約10.5万）／**20万円案（約20.5万・推奨）**／30万円案（約30.1万）。価格の多くは推定 |
| 設計上の鍵 | **アンテナ＝車軸中心の真上＝白線を落とす位置**。基地局の座標は毎回同じ値に固定する |

## 資料（docs）

| 章 | ファイル | 依頼項目との対応 |
|---|---|---|
| 01 | [設計方針と仕様の見直し](docs/01_設計方針と仕様の見直し.md) | 2・3・13（問題点の指摘、先生への質問） |
| 02 | [GNSS受信機と補正方式](docs/02_GNSS受信機と補正方式.md) | 5 |
| 03 | [制御システム構成](docs/03_制御システム構成.md) | 6 |
| 04 | [車体設計と計算](docs/04_車体設計と計算.md) | 7（トルク・バッテリーの計算） |
| 05 | [部品表BOM](docs/05_部品表BOM.md)（元データ：[bom/bom.csv](bom/bom.csv)） | 8 |
| 06 | [回路と配線](docs/06_回路と配線.md) | 9 |
| 07 | [プログラミング手順](docs/07_プログラミング手順.md) | 10（Pure PursuitとPIDの違い） |
| 08 | [性能評価](docs/08_性能評価.md) | 11 |
| 09 | [開発スケジュール](docs/09_開発スケジュール.md) | 12 |

## プログラム

```
firmware/                ESP32 (Arduino C++, ESP32 core 3.x)
  s01_motor_pwm/         ① PWM
  s02_encoder/           ② エンコーダ
  s03_speed_pid/         ③ 速度PID
  s04_imu_bno055/        ⑦ IMU
  rover_esp32/           走行用の統合版（速度PID・テレメトリ・ウォッチドッグ・非常停止の監視）
python/                  Raspberry Pi (Python 3)
  rover/                 nmea, coord, gnss_reader, heading, geometry, pid, tracker, safety, logger, motor_link, controller
  rover_main.py          実機のメインプログラム
  config.example.json    設定の例
  tools/simulate.py      シミュレータ（実機がなくても試せる）
  tools/plot_run.py      グラフ化
  tools/evaluate.py      誤差の評価（最大・MAE・RMSE・再現性・静止精度・実測値）
  tools/log_static.py    静止測位の記録
  tools/motor_calc.py    トルクとバッテリーの計算
  tests/test_basic.py    基本機能のテスト
bom/                     部品表CSVと合計の計算
```

すぐに試す（PCで、実機は不要）：
```bash
cd python
pip install pyserial matplotlib
python3 tests/test_basic.py
python3 tools/simulate.py --path rectangle --pp_ki 0.3 --out sim_rect.csv
python3 tools/evaluate.py --truth sim_rect.csv
python3 tools/plot_run.py sim_rect.csv
```

## 検証の状況（正直な記載）
- Pythonのコード：テストとシミュレーションで動作を確認した。平面直角座標の変換は、pyproj（EPSG:6675）と0.001mm以内で一致した。
- ESP32のファームウェア：**実機およびESP32用のコンパイラではまだ確認していない**（文法の確認のみ）。最初の書き込み時は、車輪を浮かせて確認すること。
- 実機（GNSS受信機・モーター）との組み合わせ：**未確認**。シリアルポート名、エンコーダの向き、IMUの符号は、実機に合わせて調整が必要。
- 価格：大部分が推定。購入前に必ず確認すること。
