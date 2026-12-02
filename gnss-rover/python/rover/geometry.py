"""
geometry.py ― 方位誤差・横偏差の計算（学習ステップ⑧⑨）

座標と角度の約束 (このプロジェクト全体で統一):
  - 位置   : (east, north) [m]   東が +x, 北が +y
  - 方位角 : heading [rad]  真北=0, 時計回りが + (東=+π/2)
             ※コンパス・航空機と同じ。数学の角度(東=0, 反時計回り)とは違うので注意!
"""

import math


def wrap_pi(a: float) -> float:
    """角度を -π〜+π に収める。
    例: 目標 350°, 現在 10° の誤差は 340° ではなく -20° と考えたい。"""
    return (a + math.pi) % (2 * math.pi) - math.pi


def bearing(p_from, p_to) -> float:
    """点 p_from から p_to を見た方位角 [rad] (真北0・時計回り)。
    atan2(東の差, 北の差) の順番に注意 (数学の atan2(y, x) と引数の意味が逆)。"""
    de = p_to[0] - p_from[0]
    dn = p_to[1] - p_from[1]
    return math.atan2(de, dn)


def heading_error(target_heading: float, current_heading: float) -> float:
    """方位誤差 [rad]。正なら『右に曲がるべき』。"""
    return wrap_pi(target_heading - current_heading)


def cross_track_error(a, b, p):
    """線分 A→B に対する点 P の横偏差 [m] と進行距離 [m] を返す。

    横偏差 (cross-track error): 経路の右側にいれば +, 左側なら −
    進行距離 (along-track)     : A から経路に沿って何 m 進んだか

    計算: ベクトル AB と AP の外積・内積を使う
        外積 (AB × AP) / |AB| = 符号付きの距離  (右手系では左が+なので符号を反転)
        内積 (AB · AP) / |AB| = AB 方向への射影
    """
    abx, aby = b[0] - a[0], b[1] - a[1]
    apx, apy = p[0] - a[0], p[1] - a[1]
    length = math.hypot(abx, aby)
    if length < 1e-9:
        return math.hypot(apx, apy), 0.0
    cross = abx * apy - aby * apx       # 左にいると正
    dot = abx * apx + aby * apy
    return -cross / length, dot / length


def distance(p, q) -> float:
    return math.hypot(q[0] - p[0], q[1] - p[1])
