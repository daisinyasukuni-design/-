"""
path.py ― 走行経路(ウェイポイント)の作成と読み込み（学習ステップ⑪）

経路は「レグ(leg)」のリストで表します。
  - 1つのレグ = 折れ線 (点の並び)。レグの中は止まらずに連続走行する。
  - レグとレグの間では、いったん停止してその場旋回 (超信地旋回) する。
    → 四角形の角をきれいに出せる。白線引きで重要。
"""

import csv
import math


def line(p0, p1):
    """2点間の直線 (1レグ)"""
    return [[tuple(p0), tuple(p1)]]


def rectangle(origin, width, height, heading_deg=0.0):
    """四角形 (4レグ)。origin を起点に、heading 方向へ height、右へ width。時計回り。"""
    h = math.radians(heading_deg)
    fwd = (math.sin(h), math.cos(h))          # 前方の単位ベクトル (east, north)
    right = (math.cos(h), -math.sin(h))       # 右方向の単位ベクトル
    o = origin
    p1 = (o[0] + fwd[0] * height, o[1] + fwd[1] * height)
    p2 = (p1[0] + right[0] * width, p1[1] + right[1] * width)
    p3 = (o[0] + right[0] * width, o[1] + right[1] * width)
    pts = [tuple(o), p1, p2, p3, tuple(o)]
    return [[pts[i], pts[i + 1]] for i in range(4)]


def circle(center, radius, n=72, start_deg=0.0, clockwise=True):
    """円 (1レグ)。n 角形で近似する。n=72 なら 5° ごと。
    半径 r の円を n 角形で近似したときの最大誤差 = r(1-cos(π/n))  (r=5m, n=72 で約 4.8mm)"""
    pts = []
    for i in range(n + 1):
        a = math.radians(start_deg) + (2 * math.pi * i / n) * (1 if clockwise else -1)
        pts.append((center[0] + radius * math.sin(a), center[1] + radius * math.cos(a)))
    return [pts]


def load_csv(filename):
    """CSV から経路を読む。列: leg, east, north  (leg 番号が変わるとレグの区切り)"""
    legs, cur, cur_id = [], [], None
    with open(filename, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if cur_id is not None and row["leg"] != cur_id:
                legs.append(cur)
                cur = []
            cur_id = row["leg"]
            cur.append((float(row["east"]), float(row["north"])))
    if cur:
        legs.append(cur)
    return legs


def leg_length(leg):
    return sum(math.dist(leg[i], leg[i + 1]) for i in range(len(leg) - 1))
