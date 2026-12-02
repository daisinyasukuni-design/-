"""
logger.py ― 走行記録の CSV 保存（学習ステップ⑫）

1行 = 1制御周期 (0.1秒)。Excel でもそのまま開ける。
後で tools/plot_run.py や tools/evaluate.py でグラフ化・評価する。
"""

import csv
import time

COLUMNS = ["time_s", "lat", "lon", "east", "north", "fix", "sats", "hdop", "age",
           "heading_deg", "yaw_rate_dps", "cmd_vl", "cmd_vr", "meas_vl", "meas_vr",
           "state", "leg", "cte", "safe", "reason"]


class CsvLogger:
    def __init__(self, filename):
        self.f = open(filename, "w", newline="", encoding="utf-8")
        self.w = csv.DictWriter(self.f, fieldnames=COLUMNS, extrasaction="ignore")
        self.w.writeheader()
        self.t0 = time.monotonic()
        self.n = 0

    def write(self, **row):
        row.setdefault("time_s", round(time.monotonic() - self.t0, 3))
        self.w.writerow(row)
        self.n += 1
        if self.n % 10 == 0:
            self.f.flush()      # 1秒ごとにファイルへ書き出す (電源断でも記録が残るように)

    def close(self):
        self.f.close()
