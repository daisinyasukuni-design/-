"""
evaluate.py ― 走行誤差の評価（性能評価: 最大横偏差・平均絶対偏差・RMSE・再現性）

使い方:
  ■ 走行評価 (1回または複数回)
     python3 tools/evaluate.py run_A.csv run_B.csv ...
       → 各 CSV と同じ名前の *_path.json (目標経路) を自動で読む
       → 経路追従中 (state=TRACK) の行だけを評価する

  ■ 静止測位の評価 (単独測位 と RTK の比較)
     python3 tools/evaluate.py --static static_single.csv static_rtk.csv

  ■ 実測値(巻尺で測った横ずれ)の評価
     python3 tools/evaluate.py --manual manual.csv     (列: station_m, offset_mm)

評価指標 (e_i = 各時刻の横偏差, N = データ数):
  最大横偏差   max|e_i|               … 一番大きくずれた所。白線ならここが目立つ
  平均絶対偏差 MAE = Σ|e_i| / N        … 平均的なずれの大きさ
  RMSE         √(Σ e_i² / N)          … 大きなずれをより重く評価する
  平均偏差     Σ e_i / N               … 片側に偏っているか (アンテナ取付位置のずれ等の手がかり)
  95%値        |e| を小さい順に並べて95%の位置の値
"""

import argparse
import csv
import json
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from rover.coord import LocalENU                      # noqa: E402
from rover.geometry import cross_track_error          # noqa: E402


def metrics(errs):
    if not errs:
        raise SystemExit("評価できるデータがありません (state=TRACK の行がない)")
    a = sorted(abs(e) for e in errs)
    n = len(errs)
    return {
        "N": n,
        "max_mm": 1000 * a[-1],
        "mae_mm": 1000 * sum(a) / n,
        "rmse_mm": 1000 * math.sqrt(sum(e * e for e in errs) / n),
        "bias_mm": 1000 * sum(errs) / n,
        "p95_mm": 1000 * a[min(n - 1, int(0.95 * n))],
    }


def nearest_cte(legs, p):
    """全レグの全区間の中で最も近い区間に対する横偏差"""
    best = None
    for leg in legs:
        for i in range(len(leg) - 1):
            cte, along = cross_track_error(leg[i], leg[i + 1], p)
            L = math.dist(leg[i], leg[i + 1])
            if -0.05 <= along <= L + 0.05:
                if best is None or abs(cte) < abs(best[0]):
                    best = (cte, along)
    return best


def load_run(fn):
    rows = list(csv.DictReader(open(fn, encoding="utf-8")))
    meta = json.load(open(fn.replace(".csv", "_path.json")))
    return rows, meta


def evaluate_run(fn, use_truth=False):
    rows, meta = load_run(fn)
    legs = meta["legs"]
    pts = [(float(r["east"]), float(r["north"])) for r in rows if r["state"] == "TRACK" and r["east"]]
    if use_truth:      # シミュレーションでは「真の位置」でも評価できる
        tr = list(csv.DictReader(open(fn.replace(".csv", "_truth.csv"))))
        times = {r["time_s"] for r in rows if r["state"] == "TRACK"}
        pts = [(float(r["east"]), float(r["north"])) for r in tr if "%.2f" % float(r["time_s"]) in times]
    errs = []
    for p in pts:
        b = nearest_cte(legs, p)
        if b:
            errs.append(b[0])
    return metrics(errs), errs


def evaluate_static(fn):
    """静止測位: 平均位置からのばらつき"""
    rows = list(csv.DictReader(open(fn, encoding="utf-8")))
    lat = [float(r["lat"]) for r in rows if r["lat"]]
    lon = [float(r["lon"]) for r in rows if r["lon"]]
    enu = LocalENU(statistics.mean(lat), statistics.mean(lon))
    en = [enu.to_en(a, b) for a, b in zip(lat, lon)]
    d = sorted(math.hypot(e, n) for e, n in en)
    se = statistics.pstdev([e for e, _ in en])
    sn = statistics.pstdev([n for _, n in en])
    return {"N": len(d), "σ東_mm": 1000 * se, "σ北_mm": 1000 * sn,
            "CEP50_mm": 1000 * d[len(d) // 2], "R95_mm": 1000 * d[int(0.95 * (len(d) - 1))],
            "2DRMS_mm": 2000 * math.sqrt(se ** 2 + sn ** 2)}


def show(name, m):
    print("%-28s " % name + "  ".join("%s=%.1f" % (k, v) if isinstance(v, float) else "%s=%d" % (k, v)
                                       for k, v in m.items()))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--static", action="store_true")
    ap.add_argument("--manual", action="store_true")
    ap.add_argument("--truth", action="store_true", help="シミュレーションの真値で評価")
    a = ap.parse_args()

    if a.static:
        for f in a.files:
            show(os.path.basename(f), evaluate_static(f))
    elif a.manual:
        for f in a.files:
            rows = list(csv.DictReader(open(f, encoding="utf-8")))
            show(os.path.basename(f), metrics([float(r["offset_mm"]) / 1000 for r in rows]))
    else:
        all_m = []
        for f in a.files:
            m, _ = evaluate_run(f, a.truth)
            all_m.append(m)
            show(os.path.basename(f), m)
        if len(all_m) >= 2:
            # 再現性: 各回のRMSE・平均偏差のばらつき
            r = [m["rmse_mm"] for m in all_m]
            b = [m["bias_mm"] for m in all_m]
            print("再現性: RMSE 平均%.1fmm 標準偏差%.1fmm / 平均偏差のばらつき(標準偏差) %.1fmm" % (
                statistics.mean(r), statistics.stdev(r), statistics.stdev(b)))
