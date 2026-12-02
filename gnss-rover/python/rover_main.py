"""
rover_main.py ― 実機用のメインプログラム（学習ステップ⑪の完成形）

使い方 (Raspberry Pi 上で):
    python3 rover_main.py config.json
    → Ctrl+C で停止 (停止指令を送ってから終了する)

事前準備:
  - config.json の origin_lat/lon に「グラウンドの基準点」の緯度経度を入れる
  - path の種類と寸法を設定する (line / rectangle / circle / csv)
  - 実験は必ず非常停止スイッチと無線停止送信機を持った人が付き添う
"""

import json
import sys
import time

from rover import path as P
from rover.controller import Controller
from rover.gnss_reader import GnssReader
from rover.logger import CsvLogger
from rover.motor_link import MotorLink


def build_path(pc):
    t = pc["type"]
    if t == "line":
        return P.line(pc["start"], pc["end"])
    if t == "rectangle":
        return P.rectangle(pc["origin"], pc["width"], pc["height"], pc.get("heading_deg", 0))
    if t == "circle":
        return P.circle(pc["center"], pc["radius"], pc.get("n", 72), pc.get("start_deg", 0))
    if t == "csv":
        return P.load_csv(pc["file"])
    raise ValueError(t)


def main():
    cfg = json.load(open(sys.argv[1] if len(sys.argv) > 1 else "config.json", encoding="utf-8"))
    legs = build_path(cfg["path"])
    gnss = GnssReader(cfg["gnss_port"], cfg.get("gnss_baud", 115200), cfg.get("correction_url"),
                      log_raw=time.strftime("nmea_%Y%m%d_%H%M%S.txt"))
    motor = MotorLink(cfg["esp32_port"])
    ctrl = Controller(cfg, [list(l) for l in legs])
    stamp = time.strftime("%Y%m%d_%H%M%S")
    log = CsvLogger("run_%s.csv" % stamp)
    # 評価用に、目標経路を保存しておく (tools/evaluate.py が読む)
    json.dump({"origin_lat": cfg["origin_lat"], "origin_lon": cfg["origin_lon"], "legs": legs},
              open("run_%s_path.json" % stamp, "w"))

    print("RTK Fix を待っています…")
    while True:
        g = gnss.get()
        if g and g["fix"] == 4:
            break
        motor.stop()
        time.sleep(0.2)
    print("Fix しました。3秒後に走行開始します。")
    for _ in range(15):
        motor.stop()
        time.sleep(0.2)

    period = 0.1
    t_prev = time.monotonic()
    try:
        while True:
            t_next = t_prev + period
            now = time.monotonic()
            dt, t_prev = now - t_prev, now
            vl, vr, row = ctrl.step(now, dt, gnss.get(), motor.get())
            motor.send(vl, vr)
            log.write(**row)
            if ctrl.latched:
                print("停止:", ctrl.latch_reason)
                break
            if ctrl.state == "DONE":
                print("ミッション完了")
                break
            time.sleep(max(0.0, t_next - time.monotonic()))
    except KeyboardInterrupt:
        print("手動停止")
    finally:
        for _ in range(5):
            motor.stop()
            time.sleep(0.05)
        log.close()


if __name__ == "__main__":
    main()
