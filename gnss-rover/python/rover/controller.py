"""
controller.py ― 自律走行の「頭脳」部分 (実機とシミュレータで共通)

1周期 (0.1秒) ごとに次を行う:
  1. GNSS の緯度経度 → 平面座標 (east, north)
  2. ジャイロ + GNSS で方位を推定
  3. 安全チェック (異常なら停止して以後は走らない = ラッチ)
  4. ミッション (方位初期化 → 向き合わせ → 経路追従 …) から左右車輪速度を計算
  5. 記録用の1行を作る
"""

import math

from .coord import LocalENU
from .heading import HeadingEstimator
from .safety import SafetyMonitor, SafetyConfig
from .tracker import Mission, PurePursuit, PIDSteer, wheel_speeds


class Controller:
    def __init__(self, cfg, legs):
        self.cfg = cfg
        self.enu = LocalENU(cfg["origin_lat"], cfg["origin_lon"])
        self.heading = HeadingEstimator()
        if cfg.get("steer", "pure_pursuit") == "pure_pursuit":
            steer = PurePursuit(lookahead=cfg.get("lookahead_m", 0.6), ki=cfg.get("pp_ki", 0.0))
        else:
            steer = PIDSteer(kp_y=cfg.get("kp_y", 1.5), kp_h=cfg.get("kp_h", 2.0),
                             ki_y=cfg.get("ki_y", 0.0), kd_y=cfg.get("kd_y", 0.0))
        self.mission = Mission(legs, steer, speed=cfg.get("speed_mps", 0.3),
                               tread=cfg["tread_m"])
        self.safety = SafetyMonitor(SafetyConfig(**cfg.get("safety", {})))
        self.latched = False      # 一度でも異常が出たら停止したまま
        self.init_start = None    # 方位初期化の直進開始点
        self.state = "INIT"

    def step(self, now, dt, gnss, telem, obstacle_m=None):
        pos = None
        if gnss:
            pos = self.enu.to_en(gnss["lat"], gnss["lon"])
        yaw_rate = telem["yaw_rate"] if telem else 0.0
        v_meas = (telem["vl"] + telem["vr"]) / 2 if telem else 0.0
        self.heading.predict(yaw_rate, dt)
        if pos:
            self.heading.correct(pos, gnss["fix"] == 4, yaw_rate, v_meas > 0.08)

        cte = self.mission.last["cte"] if self.state != "INIT" else 0.0
        ok, why = self.safety.check(now, gnss, telem, pos or (0, 0), cte, obstacle_m)
        if not ok:
            self.latched = True
            self.latch_reason = why

        vl = vr = 0.0
        if not self.latched:
            if self.state == "INIT":
                # 方位が分からないので、まず前へ真っすぐ (最大2m) 走って GNSS で向きを知る
                if self.init_start is None:
                    self.init_start = pos
                if self.heading.heading is not None and math.dist(pos, self.init_start) > 1.0:
                    self.state = "MISSION"
                    self.mission.add_approach(pos)
                elif math.dist(pos, self.init_start) > 2.0:
                    self.latched, self.latch_reason = True, "方位初期化失敗"
                else:
                    vl, vr = wheel_speeds(0.2, 0.0, self.cfg["tread_m"])
            if self.state == "MISSION":
                pose = (pos[0], pos[1], self.heading.heading)
                vl, vr = self.mission.step(pose, dt)
                if self.mission.state == "DONE":
                    self.state = "DONE"

        hd = self.heading.heading
        row = {
            "lat": "%.9f" % gnss["lat"] if gnss else "", "lon": "%.9f" % gnss["lon"] if gnss else "",
            "east": "%.4f" % pos[0] if pos else "", "north": "%.4f" % pos[1] if pos else "",
            "fix": gnss["fix"] if gnss else "", "sats": gnss["sats"] if gnss else "",
            "hdop": gnss["hdop"] if gnss else "", "age": gnss.get("age") if gnss else "",
            "heading_deg": "%.2f" % math.degrees(hd) if hd is not None else "",
            "yaw_rate_dps": "%.2f" % math.degrees(yaw_rate),
            "cmd_vl": "%.3f" % vl, "cmd_vr": "%.3f" % vr,
            "meas_vl": "%.3f" % telem["vl"] if telem else "", "meas_vr": "%.3f" % telem["vr"] if telem else "",
            "state": self.state if self.state != "MISSION" else self.mission.state,
            "leg": self.mission.leg_idx, "cte": "%.4f" % cte,
            "safe": 0 if self.latched else 1,
            "reason": getattr(self, "latch_reason", "") if self.latched else "",
        }
        return vl, vr, row
