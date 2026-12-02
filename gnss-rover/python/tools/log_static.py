"""
log_static.py ― 静止測位の記録 (単独測位 と RTK の精度比較実験用)

    python3 tools/log_static.py 600 static_rtk.csv tcp://192.168.10.2:2101   (RTK, 10分)
    python3 tools/log_static.py 600 static_single.csv                         (補正なし, 10分)
    python3 tools/evaluate.py --static static_single.csv static_rtk.csv

アンテナは三脚などで固定し、2つの測定は同じ場所・なるべく近い時間帯に行う
(衛星の配置が変わると結果が変わるため)。
"""

import csv
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from rover.gnss_reader import GnssReader   # noqa: E402

seconds = float(sys.argv[1])
out = sys.argv[2]
url = sys.argv[3] if len(sys.argv) > 3 else None
r = GnssReader(correction_url=url)
w = csv.writer(open(out, "w", newline="", encoding="utf-8"))
w.writerow(["time_s", "lat", "lon", "alt", "fix", "sats", "hdop", "age"])
t0 = time.monotonic()
last = None
while time.monotonic() - t0 < seconds:
    g = r.get()
    if g and g["t"] != last:
        last = g["t"]
        w.writerow(["%.2f" % (g["t"] - t0), "%.9f" % g["lat"], "%.9f" % g["lon"], g["alt"],
                    g["fix"], g["sats"], g["hdop"], g["age"]])
    time.sleep(0.02)
print("保存:", out)
