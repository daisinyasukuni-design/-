"""
nmea.py ― NMEA 文の解析（学習ステップ⑤）

GNSS受信機は、次のような「文字の行」を1秒に何回も送ってきます。

  $GNGGA,023015.00,3525.80000,N,13645.60000,E,4,12,0.55,15.2,M,37.6,M,1.0,0000*50

  カンマ(,)で区切られた各項目の意味 (GGA文):
    [1] 023015.00   UTC時刻 02時30分15.00秒 (日本時間は+9時間)
    [2] 3525.80000  緯度  35度 25.80000分   ← 「度」と「分」が連結されている!
    [3] N           北緯
    [4] 13645.60000 経度 136度 45.60000分
    [5] E           東経
    [6] 4           測位品質 0=無効 1=単独 2=DGPS 4=RTK Fix 5=RTK Float
    [7] 12          使用衛星数
    [8] 0.55        HDOP (水平精度低下率: 小さいほど衛星配置が良い)
    [9] 15.2        アンテナ高 (平均海面から) [m]
    [13] 1.0        補正データの経過時間 (age of differential) [s]
    *6A             チェックサム ($と*の間の全文字のXOR)

  ※ 緯度 3525.80000 は 「35 + 25.80000/60 = 35.43度」 であって 35.258度 ではない。
    これは生徒が最もよく間違えるポイントです。
"""

from dataclasses import dataclass
from typing import Optional

FIX_NAMES = {0: "無効", 1: "単独測位", 2: "DGPS/SBAS", 4: "RTK Fix", 5: "RTK Float", 6: "推測航法"}


def checksum_ok(line: str) -> bool:
    """チェックサムを計算し、受信データが壊れていないか確認する。"""
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return False
    body, given = line[1:].split("*", 1)
    calc = 0
    for ch in body:
        calc ^= ord(ch)          # 1文字ずつ排他的論理和(XOR)
    try:
        return calc == int(given[:2], 16)
    except ValueError:
        return False


def dm_to_deg(dm: str, hemi: str) -> Optional[float]:
    """'度分'形式 (ddmm.mmmm / dddmm.mmmm) を 度 に変換する。"""
    if not dm:
        return None
    v = float(dm)
    deg = int(v // 100)          # 上の桁が「度」
    minutes = v - deg * 100      # 下2桁+小数が「分」
    d = deg + minutes / 60.0
    return -d if hemi in ("S", "W") else d


@dataclass
class GGA:
    time_utc: str
    lat: Optional[float]
    lon: Optional[float]
    fix: int
    num_sats: int
    hdop: float
    alt: float
    age: Optional[float]   # 補正データの経過時間 [s]


@dataclass
class RMC:
    time_utc: str
    valid: bool
    lat: Optional[float]
    lon: Optional[float]
    speed_mps: float       # 対地速度 [m/s]
    course_deg: Optional[float]  # 進行方向 (真北から時計回り) [度]


def _f(s, default=0.0):
    try:
        return float(s)
    except ValueError:
        return default


def parse(line: str):
    """1行のNMEA文を解析して GGA / RMC オブジェクトを返す。対象外や異常なら None。"""
    if not checksum_ok(line):
        return None
    fields = line.strip().split("*")[0].split(",")
    kind = fields[0][3:]          # "$GNGGA" → "GGA" (先頭2文字は衛星システム: GP/GN/GA...)
    if kind == "GGA" and len(fields) >= 14:
        return GGA(
            time_utc=fields[1],
            lat=dm_to_deg(fields[2], fields[3]),
            lon=dm_to_deg(fields[4], fields[5]),
            fix=int(_f(fields[6], 0)),
            num_sats=int(_f(fields[7], 0)),
            hdop=_f(fields[8], 99.9),
            alt=_f(fields[9], 0.0),
            age=_f(fields[13], None) if fields[13] else None,
        )
    if kind == "RMC" and len(fields) >= 9:
        return RMC(
            time_utc=fields[1],
            valid=(fields[2] == "A"),
            lat=dm_to_deg(fields[3], fields[4]),
            lon=dm_to_deg(fields[5], fields[6]),
            speed_mps=_f(fields[7]) * 0.514444,   # ノット → m/s
            course_deg=_f(fields[8], None) if fields[8] else None,
        )
    return None


def make_sentence(body: str) -> str:
    """テスト用: 本文からチェックサム付きのNMEA文を作る。"""
    c = 0
    for ch in body:
        c ^= ord(ch)
    return "$%s*%02X" % (body, c)


if __name__ == "__main__":
    s = make_sentence("GNGGA,023015.00,3525.80000,N,13645.60000,E,4,12,0.55,15.2,M,37.6,M,1.0,0000")
    print(s)
    g = parse(s)
    print(g, FIX_NAMES[g.fix])
