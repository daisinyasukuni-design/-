"""
coord.py  ― 緯度経度 → 平面座標 の変換（学習ステップ⑥）

GNSS受信機が出力するのは「緯度・経度」（角度）です。
しかし車を制御するには「メートル単位の平面座標」が必要です。
(例: 「目標まで東へ 2.3 m、北へ 5.1 m」)

このファイルには2つの方法を用意しています。

  方法1: 局所平面近似 (LocalENU)
        - 基準点の近くでは地球を平面とみなす簡単な方法
        - 数百 m 以内ならグラウンドで使うには十分な精度
        - 高校数学（三角比・弧度法）で理解できる  ← まずこちらで学ぶ

  方法2: 平面直角座標系 (国土地理院の公式な方法, ガウス・クリューゲル投影)
        - 測量で正式に使われる座標。岐阜県は「第VII系」
        - 計算式は複雑だが、国土地理院の計算サイトと照合して検証できる
        - 注意: 測量では X が北、Y が東 （数学の x, y と逆!）

どちらの関数も、制御プログラムで使いやすいように
(east, north) [m] の順（数学の x, y と同じ向き）で返します。
"""

import math

# ---- GRS80 楕円体 (日本測地系2011 = JGD2011 で使用) ----
A_GRS80 = 6378137.0            # 長半径 [m]
F_GRS80 = 1 / 298.257222101    # 扁平率
E2_GRS80 = F_GRS80 * (2 - F_GRS80)  # 第一離心率の2乗

# 平面直角座標系の原点 (度)。岐阜県は第VII系。
# 出典: 国土交通省告示「平面直角座標系」
JPRCS_ORIGINS = {
    6: (36.0, 136.0 + 0 / 60),          # 第VI系: 京都・大阪・福井・滋賀・三重・奈良・和歌山
    7: (36.0, 137.0 + 10 / 60),         # 第VII系: 石川・富山・岐阜・愛知
    8: (36.0, 138.0 + 30 / 60),         # 第VIII系: 新潟・長野・山梨・静岡
}


class LocalENU:
    """方法1: 基準点まわりの局所平面近似 (East-North)。

    考え方:
      - 北方向の 1度 は 子午線曲率半径 M を使って  M * (π/180) [m]
      - 東方向の 1度 は 卯酉線曲率半径 N と cos(緯度) を使って  N*cos(φ) * (π/180) [m]
      (地球が完全な球なら M = N = 約6371 km)
    """

    def __init__(self, lat0_deg: float, lon0_deg: float):
        self.lat0 = lat0_deg
        self.lon0 = lon0_deg
        phi = math.radians(lat0_deg)
        w = math.sqrt(1 - E2_GRS80 * math.sin(phi) ** 2)
        self.M = A_GRS80 * (1 - E2_GRS80) / w ** 3   # 子午線曲率半径
        self.N = A_GRS80 / w                           # 卯酉線曲率半径
        self.cos_phi0 = math.cos(phi)

    def to_en(self, lat_deg: float, lon_deg: float):
        """緯度経度[度] → (east, north)[m]"""
        north = math.radians(lat_deg - self.lat0) * self.M
        east = math.radians(lon_deg - self.lon0) * self.N * self.cos_phi0
        return east, north

    def to_latlon(self, east: float, north: float):
        """(east, north)[m] → 緯度経度[度] (経路を地図に表示するときに使う)"""
        lat = self.lat0 + math.degrees(north / self.M)
        lon = self.lon0 + math.degrees(east / (self.N * self.cos_phi0))
        return lat, lon


def jprcs_from_latlon(lat_deg: float, lon_deg: float, zone: int = 7, m0: float = 0.9999):
    """方法2: 平面直角座標系 (JGD2011)。

    国土地理院「平面直角座標への換算」の計算式 (河瀬和重 2011 の方法) をそのまま実装。
    戻り値: (east, north) [m]  ※測量の (Y, X) に相当
    """
    lat0, lon0 = JPRCS_ORIGINS[zone]
    phi = math.radians(lat_deg)
    lam = math.radians(lon_deg)
    phi0 = math.radians(lat0)
    lam0 = math.radians(lon0)

    n = F_GRS80 / (2 - F_GRS80)  # 第三扁平率
    # 子午線弧長の係数 A0〜A5
    A = [
        1 + n ** 2 / 4 + n ** 4 / 64,
        -3 / 2 * (n - n ** 3 / 8 - n ** 5 / 64),
        15 / 16 * (n ** 2 - n ** 4 / 4),
        -35 / 48 * (n ** 3 - 5 / 16 * n ** 5),
        315 / 512 * n ** 4,
        -693 / 1280 * n ** 5,
    ]
    alpha = [
        None,
        n / 2 - 2 / 3 * n ** 2 + 5 / 16 * n ** 3 + 41 / 180 * n ** 4 - 127 / 288 * n ** 5,
        13 / 48 * n ** 2 - 3 / 5 * n ** 3 + 557 / 1440 * n ** 4 + 281 / 630 * n ** 5,
        61 / 240 * n ** 3 - 103 / 140 * n ** 4 + 15061 / 26880 * n ** 5,
        49561 / 161280 * n ** 4 - 179 / 168 * n ** 5,
        34729 / 80640 * n ** 5,
    ]
    k = m0 * A_GRS80 / (1 + n)
    A_bar = k * A[0]
    S_phi0 = k * (A[0] * phi0 + sum(A[j] * math.sin(2 * j * phi0) for j in range(1, 6)))

    c = 2 * math.sqrt(n) / (1 + n)
    t = math.sinh(math.atanh(math.sin(phi)) - c * math.atanh(c * math.sin(phi)))
    t_bar = math.sqrt(1 + t * t)
    lc = math.cos(lam - lam0)
    ls = math.sin(lam - lam0)
    xi = math.atan2(t, lc)
    eta = math.atanh(ls / t_bar)

    x = A_bar * (xi + sum(alpha[j] * math.sin(2 * j * xi) * math.cosh(2 * j * eta) for j in range(1, 6))) - S_phi0
    y = A_bar * (eta + sum(alpha[j] * math.cos(2 * j * xi) * math.sinh(2 * j * eta) for j in range(1, 6)))
    return y, x  # (east, north)


if __name__ == "__main__":
    # 動作確認: 岐阜市付近の2点（数値は例）
    lat_a, lon_a = 35.4300000, 136.7600000
    lat_b, lon_b = 35.4300900, 136.7601100   # 北へ約10m、東へ約10m
    enu = LocalENU(lat_a, lon_a)
    print("局所平面近似  :", ["%.3f" % v for v in enu.to_en(lat_b, lon_b)])
    ea, na = jprcs_from_latlon(lat_a, lon_a)
    eb, nb = jprcs_from_latlon(lat_b, lon_b)
    print("平面直角座標  : A=(%.3f, %.3f)  B-A=(%.3f, %.3f)" % (ea, na, eb - ea, nb - na))
