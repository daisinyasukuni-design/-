"""
safety.py ― 測位異常・通信途絶時の安全停止（学習ステップ⑭）

ソフトウェアによる停止は「第2の防御線」です。
第1の防御線は、ソフトウェアに頼らずモーター電源を切る非常停止回路(ハードウェア)です。
  (docs/06_回路配線.md 参照)

ここでチェックする項目 (どれか1つでも異常なら STOP):
  1. GNSS データが一定時間届かない           (受信機の故障・ケーブル外れ)
  2. RTK Fix でない状態が一定時間続く          (Float/単独測位では数十cm〜数mずれる)
  3. 補正データが古い (age が大きい)           (基地局との通信途絶)
  4. ESP32 からのテレメトリが途絶              (USBケーブル外れ・ESP32停止)
  5. 横偏差が大きすぎる                       (制御が破綻している)
  6. 走行許可エリア(ジオフェンス)の外に出た
  7. ハードウェア非常停止が押されている        (ESP32が検出して報告)
  8. 障害物センサが近くに物体を検出
"""

import time
from dataclasses import dataclass


@dataclass
class SafetyConfig:
    gnss_timeout_s: float = 0.6
    nofix_timeout_s: float = 1.0
    max_corr_age_s: float = 5.0
    telem_timeout_s: float = 0.5
    max_cte_m: float = 0.5
    geofence: tuple = (-60.0, 60.0, -60.0, 60.0)   # east_min, east_max, north_min, north_max [m]
    min_obstacle_m: float = 0.6


class SafetyMonitor:
    def __init__(self, cfg: SafetyConfig = SafetyConfig()):
        self.cfg = cfg
        self.last_fix_ok = time.monotonic()
        self.reason = ""

    def check(self, now, gnss, telem, pos, cte, obstacle_m=None):
        """全項目を確認し、(安全か, 理由) を返す。 gnss/telem は辞書 (無ければ None)。"""
        c = self.cfg
        if gnss is None or now - gnss["t"] > c.gnss_timeout_s:
            return self._ng("GNSSデータ途絶")
        if gnss["fix"] == 4:
            self.last_fix_ok = now
        elif now - self.last_fix_ok > c.nofix_timeout_s:
            return self._ng("RTK Fix喪失 (fix=%d)" % gnss["fix"])
        if gnss.get("age") is not None and gnss["age"] > c.max_corr_age_s:
            return self._ng("補正データが古い (%.1fs)" % gnss["age"])
        if telem is None or now - telem["t"] > c.telem_timeout_s:
            return self._ng("ESP32通信途絶")
        if telem.get("estop", 0):
            return self._ng("ハードウェア非常停止")
        if abs(cte) > c.max_cte_m:
            return self._ng("横偏差過大 (%.2fm)" % cte)
        e_min, e_max, n_min, n_max = c.geofence
        if not (e_min <= pos[0] <= e_max and n_min <= pos[1] <= n_max):
            return self._ng("ジオフェンス外")
        if obstacle_m is not None and obstacle_m < c.min_obstacle_m:
            return self._ng("障害物 %.2fm" % obstacle_m)
        self.reason = ""
        return True, ""

    def _ng(self, why):
        self.reason = why
        return False, why
