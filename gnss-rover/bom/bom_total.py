"""部品表 bom.csv から予算パターン別の合計を計算する:  python3 bom/bom_total.py"""
import csv
import os
from collections import defaultdict

rows = list(csv.DictReader(open(os.path.join(os.path.dirname(__file__), "bom.csv"), encoding="utf-8")))
for plan in ("10万", "20万", "30万"):
    by_cat = defaultdict(int)
    for r in rows:
        by_cat[r["区分"]] += int(r["単価(円・税込)"]) * int(r["数量_" + plan])
    total = sum(by_cat.values())
    print("%s円案: 合計 %s円  (%s)" % (plan, format(total, ","),
          ", ".join("%s %s" % (k, format(v, ",")) for k, v in by_cat.items() if v)))
