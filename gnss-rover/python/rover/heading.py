"""
heading.py ― 車体方位の推定（学習ステップ⑦）

■ なぜ方位が難しいか
  - GNSS は「位置」しか分からない。止まっていると向きが分からない。
  - 地磁気センサ(電子コンパス)は、モーターの磁石・鉄のフレーム・電流で大きく狂う。
    (数十度ずれることも珍しくない) → このプロジェクトでは原則使わない。
  - ジャイロ(角速度センサ)は短時間は正確だが、積分すると少しずつずれる(ドリフト)。

■ そこで「相補フィルタ」で組み合わせる
  1) ジャイロの角速度を積分して方位を更新する (速い動きに強い)
  2) まっすぐ走っているときは、RTK位置の移動方向(進行方位)で少しずつ補正する (長期的に正確)
     heading ← heading + k * (GNSS進行方位 − heading)

  ※ 前提: GNSSアンテナを駆動輪の車軸中心の真上に置く。
     (車軸の前後にずらすと、旋回中にアンテナの移動方向と車体の向きがずれる)

  発展: アンテナ2本の「ムービングベースRTK」なら停止中でも方位が直接分かる (30万円案)。
"""

import math
from .geometry import wrap_pi


class HeadingEstimator:
    def __init__(self, gain=0.15, min_dist=0.25, max_turn_rate=0.1):
        self.heading = None          # [rad] 真北0・時計回り+ (未初期化なら None)
        self.gain = gain             # GNSS補正の強さ (0〜1)
        self.min_dist = min_dist     # この距離 [m] 以上動いたら進行方位を計算
        self.max_turn_rate = max_turn_rate  # [rad/s] これ以下なら「直進中」とみなす
        self.anchor = None           # 進行方位計算の始点

    def predict(self, yaw_rate, dt):
        """ジャイロ: yaw_rate [rad/s] 右回り+ を積分"""
        if self.heading is not None:
            self.heading = wrap_pi(self.heading + yaw_rate * dt)

    def correct(self, pos, rtk_fixed, yaw_rate, moving_forward):
        """RTK位置で補正。pos=(east, north)"""
        if not rtk_fixed or not moving_forward or abs(yaw_rate) > self.max_turn_rate:
            self.anchor = None       # 条件を満たさないときは始点をリセット
            return
        if self.anchor is None:
            self.anchor = pos
            return
        de, dn = pos[0] - self.anchor[0], pos[1] - self.anchor[1]
        if math.hypot(de, dn) < self.min_dist:
            return
        course = math.atan2(de, dn)
        if self.heading is None:
            self.heading = course    # 最初の直進で初期化
        else:
            self.heading = wrap_pi(self.heading + self.gain * wrap_pi(course - self.heading))
        self.anchor = pos
