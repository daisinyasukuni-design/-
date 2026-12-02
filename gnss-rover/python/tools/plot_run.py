"""
plot_run.py ― 走行軌跡と誤差のグラフ化（学習ステップ⑬）

使い方:  python3 tools/plot_run.py run_20270510_101500.csv  [他の走行CSV ...]
         → 同じ名前の .png ができる

グラフ:
  左上: 目標経路(黒) と 走行軌跡(色)   ※縦横の縮尺を同じにすること! (形がゆがんで見えないように)
  右上: 横偏差の時間変化 [mm]  (±100mm, ±50mm の目標線つき)
  左下: 推定方位 [deg]
  右下: 左右車輪の 指令速度 と 実速度  (内側ループのPIDがうまく追従しているか)
"""

import csv
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from evaluate import nearest_cte  # noqa: E402


def f(r, k):
    try:
        return float(r[k])
    except (ValueError, KeyError):
        return None


def plot(files):
    fig, ax = plt.subplots(2, 2, figsize=(12, 9))
    meta = json.load(open(files[0].replace(".csv", "_path.json")))
    for leg in meta["legs"]:
        ax[0, 0].plot([p[0] for p in leg], [p[1] for p in leg], "k-", lw=1.5,
                      label="目標経路" if leg is meta["legs"][0] else None)
    for fn in files:
        rows = list(csv.DictReader(open(fn, encoding="utf-8")))
        name = os.path.basename(fn)
        t = [f(r, "time_s") for r in rows]
        e = [f(r, "east") for r in rows]
        n = [f(r, "north") for r in rows]
        ax[0, 0].plot(e, n, ".-", ms=2, lw=0.8, label=name)
        tr = [(f(r, "time_s"), (f(r, "east"), f(r, "north"))) for r in rows
              if r["state"] == "TRACK" and r["east"]]
        cte = [(tt, nearest_cte(meta["legs"], p)) for tt, p in tr]
        ax[0, 1].plot([c[0] for c in cte if c[1]], [1000 * c[1][0] for c in cte if c[1]], ".", ms=2,
                      label=name)
        ax[1, 0].plot(t, [f(r, "heading_deg") for r in rows], lw=0.8, label=name)
        ax[1, 1].plot(t, [f(r, "cmd_vl") for r in rows], "--", lw=0.8, label="左 指令")
        ax[1, 1].plot(t, [f(r, "meas_vl") for r in rows], lw=0.8, label="左 実測")
        ax[1, 1].plot(t, [f(r, "cmd_vr") for r in rows], "--", lw=0.8, label="右 指令")
        ax[1, 1].plot(t, [f(r, "meas_vr") for r in rows], lw=0.8, label="右 実測")
    ax[0, 0].set_aspect("equal")
    ax[0, 0].set(xlabel="東 [m]", ylabel="北 [m]", title="走行軌跡")
    for lim, c in ((100, "r"), (50, "orange")):
        ax[0, 1].axhline(lim, color=c, lw=0.8, ls=":")
        ax[0, 1].axhline(-lim, color=c, lw=0.8, ls=":")
    ax[0, 1].set(xlabel="時間 [s]", ylabel="横偏差 [mm] (右が+)", title="経路からの横偏差")
    ax[1, 0].set(xlabel="時間 [s]", ylabel="方位 [deg] (北0・時計回り)", title="推定方位")
    ax[1, 1].set(xlabel="時間 [s]", ylabel="車輪速度 [m/s]", title="車輪速度 (指令と実測)")
    for a in ax.flat:
        a.grid(True, alpha=0.3)
        a.legend(fontsize=7)
    fig.tight_layout()
    out = files[0].replace(".csv", ".png")
    fig.savefig(out, dpi=120)
    print("保存:", out)


if __name__ == "__main__":
    # 日本語フォント (Raspberry Pi OS なら: sudo apt install fonts-ipaexfont)
    for font in ("IPAexGothic", "Noto Sans CJK JP", "Yu Gothic", "MS Gothic"):
        try:
            matplotlib.font_manager.findfont(font, fallback_to_default=False)
            plt.rcParams["font.family"] = font
            break
        except Exception:
            pass
    plot(sys.argv[1:])
