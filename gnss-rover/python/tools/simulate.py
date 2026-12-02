"""
simulate.py ― 実機がなくても経路追従を試せるシミュレータ

実機と同じ Controller を使い、車体の動き・GNSSの誤差・ジャイロのずれを計算で作り出す。
PIDゲインや先読み距離を変えて、雨の日でも教室で実験できる。

使い方:
    python3 tools/simulate.py --path rectangle --steer pure_pursuit --lookahead 0.6
    python3 tools/simulate.py --path line --steer pid --kp_y 1.5 --kp_h 2.0
    → sim_*.csv ができる。 tools/plot_run.py と tools/evaluate.py で解析する。

模擬している現象 (値はすべて「仮定」。実測して合わせ込むのも良い課題になる):
  - 車輪速度の応答遅れ (時定数 0.15s)          ← ESP32の速度PIDの結果を簡略化したもの
  - 左右車輪の滑り・径の差 (±2%)               ← 直進してもわずかに曲がる原因
  - RTK測位の誤差 (標準偏差 8mm), 5Hz更新, 遅れ 0.1s
  - ジャイロのバイアス (0.2°/s) とノイズ
"""

import argparse
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from rover import path as P                           # noqa: E402
from rover.controller import Controller               # noqa: E402
from rover.logger import CsvLogger                    # noqa: E402


def run(args):
    rnd = random.Random(args.seed)
    cfg = {
        "origin_lat": 35.43, "origin_lon": 136.76, "tread_m": 0.30,
        "speed_mps": args.speed, "steer": args.steer, "lookahead_m": args.lookahead,
        "kp_y": args.kp_y, "kp_h": args.kp_h, "ki_y": args.ki_y, "pp_ki": args.pp_ki,
        "safety": {"max_cte_m": 1.0, "geofence": [-50, 50, -50, 80]},
    }
    legs = {"line": P.line((0, 0), (0, args.length)),
            "rectangle": P.rectangle((0, 0), 5, 10),
            "circle": P.circle((5, 5), 5, start_deg=-90)}[args.path]
    import json
    json.dump({"origin_lat": cfg["origin_lat"], "origin_lon": cfg["origin_lon"], "legs": legs},
              open(args.out.replace(".csv", "_path.json"), "w"))
    ctrl = Controller(cfg, [list(l) for l in legs])
    enu = ctrl.enu

    # 真の状態: 始点の少し手前・少し横、向きは少しずれている
    x, y, h = 0.15, -2.0, math.radians(4.0)
    vl = vr = 0.0
    slip_l = 1 + rnd.uniform(-0.02, 0.02)
    slip_r = 1 + rnd.uniform(-0.02, 0.02)
    gyro_bias = math.radians(0.2)
    tau = 0.15
    phys_dt = 0.01
    gnss_hist = []          # 遅れを表現するための履歴
    gnss = None
    cmd = (0.0, 0.0)
    t = 0.0
    next_gnss = 0.0
    log = CsvLogger(args.out)
    truth = open(args.out.replace(".csv", "_truth.csv"), "w")
    truth.write("time_s,east,north\n")

    while t < args.tmax:
        # --- 物理 (100Hz) ---
        for _ in range(10):
            vl += (cmd[0] - vl) * phys_dt / tau
            vr += (cmd[1] - vr) * phys_dt / tau
            v = (vl * slip_l + vr * slip_r) / 2
            w = (vl * slip_l - vr * slip_r) / cfg["tread_m"]     # 右旋回+
            x += v * math.sin(h) * phys_dt
            y += v * math.cos(h) * phys_dt
            h += w * phys_dt
            t += phys_dt
            gnss_hist.append((t, x, y))
        truth.write("%.2f,%.4f,%.4f\n" % (t, x, y))
        # --- GNSS (5Hz, 0.1s遅れ, 8mmの誤差) ---
        if t >= next_gnss - 1e-9:
            next_gnss += 0.2
            old = [s for s in gnss_hist if s[0] <= t - 0.1 + 1e-9]
            tt, gx, gy = old[-1] if old else (t, x, y)
            gx += rnd.gauss(0, 0.008)
            gy += rnd.gauss(0, 0.008)
            lat, lon = enu.to_latlon(gx, gy)
            gnss = {"t": t, "lat": lat, "lon": lon, "fix": 4, "sats": 20, "hdop": 0.6, "age": 1.0}
            gnss_hist = gnss_hist[-50:]
        telem = {"t": t, "vl": vl, "vr": vr, "estop": 0,
                 "yaw_rate": (vl * slip_l - vr * slip_r) / cfg["tread_m"] + gyro_bias + rnd.gauss(0, 0.005)}
        # --- 制御 (10Hz) ---
        cmd_l, cmd_r, row = ctrl.step(t, 0.1, gnss, telem)
        cmd = (cmd_l, cmd_r)
        row["time_s"] = "%.2f" % t
        log.write(**row)
        if ctrl.state == "DONE" or ctrl.latched:
            break
    log.close()
    truth.close()
    print("終了: 状態=%s 時刻=%.1fs %s → %s" % (ctrl.state, t,
          getattr(ctrl, "latch_reason", "") if ctrl.latched else "", args.out))
    return ctrl


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--path", default="rectangle", choices=["line", "rectangle", "circle"])
    ap.add_argument("--length", type=float, default=10.0)
    ap.add_argument("--steer", default="pure_pursuit", choices=["pure_pursuit", "pid"])
    ap.add_argument("--lookahead", type=float, default=0.6)
    ap.add_argument("--kp_y", type=float, default=1.5)
    ap.add_argument("--kp_h", type=float, default=2.0)
    ap.add_argument("--ki_y", type=float, default=0.0)
    ap.add_argument("--pp_ki", type=float, default=0.0, help="Pure Pursuit の積分補正ゲイン")
    ap.add_argument("--speed", type=float, default=0.3)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--tmax", type=float, default=300)
    ap.add_argument("--out", default="sim_run.csv")
    run(ap.parse_args())
