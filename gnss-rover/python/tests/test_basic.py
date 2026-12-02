"""
基本機能のテスト:  cd python && python3 -m pytest tests  (または python3 tests/test_basic.py)
プログラムを改造したら、壊れていないかこれで確認する。
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from rover import nmea                                  # noqa: E402
from rover.coord import LocalENU, jprcs_from_latlon     # noqa: E402
from rover.geometry import cross_track_error, bearing, wrap_pi  # noqa: E402


def test_nmea_gga():
    s = nmea.make_sentence("GNGGA,023015.00,3525.80000,N,13645.60000,E,4,12,0.55,15.2,M,37.6,M,1.0,0000")
    g = nmea.parse(s)
    assert abs(g.lat - 35.43) < 1e-9 and abs(g.lon - 136.76) < 1e-9
    assert g.fix == 4 and g.num_sats == 12 and g.age == 1.0
    assert nmea.parse(s[:-2] + "00") is None        # チェックサム不一致は捨てる


def test_jprcs_against_pyproj_values():
    # 期待値は pyproj (EPSG:6668→EPSG:6675, 第VII系) で計算したもの
    e, n = jprcs_from_latlon(35.43, 136.76, zone=7)
    assert abs(n - (-63161.3352)) < 0.001 and abs(e - (-36925.0119)) < 0.001
    e, n = jprcs_from_latlon(36.0, 137.0 + 10 / 60, zone=7)
    assert abs(e) < 1e-6 and abs(n) < 1e-6           # 原点は (0, 0)


def test_local_enu_roundtrip():
    enu = LocalENU(35.43, 136.76)
    lat, lon = enu.to_latlon(12.345, -6.789)
    e, n = enu.to_en(lat, lon)
    assert abs(e - 12.345) < 1e-6 and abs(n + 6.789) < 1e-6


def test_cross_track_sign():
    a, b = (0, 0), (0, 10)               # 北向きの経路
    cte, along = cross_track_error(a, b, (0.1, 5))
    assert abs(cte - 0.1) < 1e-9 and abs(along - 5) < 1e-9   # 東(右)にいれば +
    cte, _ = cross_track_error(a, b, (-0.2, 5))
    assert cte < 0


def test_bearing_and_wrap():
    assert abs(bearing((0, 0), (1, 0)) - math.pi / 2) < 1e-9   # 東 = 90°
    assert abs(wrap_pi(math.radians(350)) - math.radians(-10)) < 1e-9


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("OK", name)
