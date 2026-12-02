"""
tracker.py ― 経路追従 (Pure Pursuit / PID操舵) とミッション管理（学習ステップ⑧⑨⑩⑪）

■ 制御は「階層(カスケード)」になっている
   [外側ループ 10Hz, Raspberry Pi]  経路追従: 「どれだけ曲がるか」= 角速度 ω を決める
        ↓ 左右の車輪速度 vL, vR
   [内側ループ 100Hz, ESP32]       車輪速度PID: 「指令どおりの回転速度」を出す

■ Pure Pursuit (純追跡法)
   経路上で、車から距離 Ld (先読み距離) だけ先の点を「追いかける」。
   車がその点を通る円弧に沿って進むとすると、円弧の曲率は
        κ = 2 * y_L / Ld²      (y_L : 先読み点の、車から見た横方向距離)
   角速度は ω = v * κ 。 Ld が小さいと敏感(振動しやすい)、大きいと滑らか(角を内側にショートカット)。
   PIDのような「ゲイン調整」がほぼ Ld だけで済むのが長所。

■ PID操舵 (比較用)
   ω = Kp_y * (−横偏差) + Kp_h * (方位誤差) + Ki・Kd …
   考え方は直感的だが、ゲイン2つ以上の調整が必要。生徒は両方試して比較する。

■ 左右独立駆動の運動学
   vL = v + ω * W/2,  vR = v − ω * W/2   (W: トレッド=左右車輪の間隔, ω>0 で右旋回)
"""

import math
from .geometry import wrap_pi, bearing, cross_track_error
from .pid import PID


def wheel_speeds(v, omega, tread):
    """車体の速度 v[m/s], 角速度 ω[rad/s] (右旋回+) → 左右車輪速度 [m/s]"""
    return v + omega * tread / 2, v - omega * tread / 2


class PolylineFollower:
    """1本の折れ線(レグ)に沿って走る。進んだ区間を記憶し、逆戻りしないようにする。"""

    def __init__(self, pts):
        self.pts = pts
        self.seg = 0

    def project(self, p):
        """現在位置 p を折れ線に投影。(区間番号, 横偏差, 区間内の進行距離) を返す"""
        best = None
        # 現在の区間と、その先2区間だけを見る (遠くの区間に飛び移らないため)
        for i in range(self.seg, min(self.seg + 3, len(self.pts) - 1)):
            cte, along = cross_track_error(self.pts[i], self.pts[i + 1], p)
            seg_len = math.dist(self.pts[i], self.pts[i + 1])
            last = (i == len(self.pts) - 2)
            a = max(0.0, along) if last else min(max(0.0, along), seg_len)
            # 区間上の最近点との距離で比較
            ux = (self.pts[i + 1][0] - self.pts[i][0]) / seg_len
            uy = (self.pts[i + 1][1] - self.pts[i][1]) / seg_len
            q = (self.pts[i][0] + ux * a, self.pts[i][1] + uy * a)
            d = math.dist(q, p)
            if best is None or d < best[0] - 1e-6:
                best = (d, i, cte, along)
        _, i, cte, along = best
        self.seg = i
        return i, cte, along

    def lookahead_point(self, i, along, ld):
        """区間 i の進行距離 along から、経路に沿って ld 先の点。終点を越えたら延長線上。"""
        remain = ld
        a = max(0.0, along)
        while True:
            p0, p1 = self.pts[i], self.pts[i + 1]
            L = math.dist(p0, p1)
            if a + remain <= L or i == len(self.pts) - 2:
                t = (a + remain) / L
                return (p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t)
            remain -= (L - a)
            a = 0.0
            i += 1

    def remaining(self, i, along):
        """終点までの残り距離 [m]"""
        r = math.dist(self.pts[i], self.pts[i + 1]) - along
        for k in range(i + 1, len(self.pts) - 1):
            r += math.dist(self.pts[k], self.pts[k + 1])
        return r


class PurePursuit:
    """ki > 0 にすると「横偏差の積分」で補正を加える (Pure Pursuit + I制御)。
    左右の車輪径の差や滑りで、まっすぐ走らせても一定方向にずれ続ける (定常偏差) のを消す。"""

    def __init__(self, lookahead=0.6, ki=0.0):
        self.ld = lookahead
        self.ki = ki
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def omega(self, pose, v, follower, dt=0.1):
        x, y, hdg = pose
        i, cte, along = follower.project((x, y))
        tx, ty = follower.lookahead_point(i, along, self.ld)
        # 先読み点を車体座標に変換: 横方向成分 y_L (右が+)
        alpha = wrap_pi(bearing((x, y), (tx, ty)) - hdg)   # 車の正面から見た先読み点の角度
        dist = math.hypot(tx - x, ty - y)
        y_l = dist * math.sin(alpha)
        kappa = 2.0 * y_l / max(dist, 1e-3) ** 2
        if self.ki > 0:
            self.integral = max(-0.5, min(0.5, self.integral + (-cte) * dt))   # 積分値に上限
        return v * kappa + self.ki * self.integral, cte, i, along


class PIDSteer:
    def __init__(self, kp_y=1.5, kp_h=2.0, ki_y=0.0, kd_y=0.0):
        self.kp_h = kp_h
        self.pid_y = PID(kp_y, ki_y, kd_y, -1.0, 1.0)

    def reset(self):
        self.pid_y.reset()

    def omega(self, pose, v, follower, dt=0.1):
        x, y, hdg = pose
        i, cte, along = follower.project((x, y))
        p0, p1 = follower.pts[i], follower.pts[i + 1]
        h_err = wrap_pi(bearing(p0, p1) - hdg)
        # 右にずれている(cte>0)なら左へ(ω<0)
        w = self.pid_y.update(-cte, dt) + self.kp_h * h_err
        return w, cte, i, along


class Mission:
    """レグを順番に実行する状態機械。
       状態: ALIGN(その場旋回で向きを合わせる) → TRACK(経路追従) → 次のレグ … → DONE
    """

    def __init__(self, legs, steer, speed=0.3, tread=0.30, align_tol_deg=3.0,
                 max_turn_rate=1.0):
        self.legs = legs
        self.steer = steer
        self.speed = speed
        self.tread = tread
        self.align_tol = math.radians(align_tol_deg)
        self.max_w = max_turn_rate
        self.leg_idx = 0
        self.state = "ALIGN"
        self.follower = PolylineFollower(legs[0])
        self.align_pid = PID(1.5, 0.0, 0.0, -0.8, 0.8)
        self.last = {"cte": 0.0, "seg": 0, "along": 0.0}
        self.has_approach = False

    def add_approach(self, pos, min_dist=0.3):
        """現在地が最初のレグの始点から離れていれば、始点へ向かう「接近レグ」を先頭に追加する"""
        start = self.legs[0][0]
        if math.dist(pos, start) > min_dist:
            self.legs.insert(0, [tuple(pos), tuple(start)])
            self.follower = PolylineFollower(self.legs[0])
            self.has_approach = True

    def step(self, pose, dt):
        """現在の姿勢 (east, north, heading) → 左右車輪速度 [m/s]"""
        if self.state == "DONE":
            return 0.0, 0.0
        x, y, hdg = pose
        f = self.follower
        if self.state == "ALIGN":
            target = bearing(f.pts[0], f.pts[1])
            err = wrap_pi(target - hdg)
            if abs(err) < self.align_tol:
                # 始点へ向かう接近レグは評価対象外にするため別の名前にする
                self.state = "APPROACH" if (self.has_approach and self.leg_idx == 0) else "TRACK"
                if hasattr(self.steer, "reset"):
                    self.steer.reset()
                return 0.0, 0.0
            w = self.align_pid.update(err, dt)
            w = math.copysign(max(abs(w), 0.15), w)        # 静止摩擦に負けない最小旋回速度
            return wheel_speeds(0.0, w, self.tread)

        # TRACK / APPROACH
        w, cte, i, along = self.steer.omega(pose, self.speed, f, dt)
        remain = f.remaining(i, along)
        self.last = {"cte": cte, "seg": i, "along": along}
        if remain <= 0.0:
            self.leg_idx += 1
            if self.leg_idx >= len(self.legs):
                self.state = "DONE"
            else:
                self.follower = PolylineFollower(self.legs[self.leg_idx])
                self.state = "ALIGN"
                self.align_pid.reset()
            return 0.0, 0.0
        v = self.speed
        if remain < 0.5:                                    # 終点手前で減速
            v = max(0.08, self.speed * remain / 0.5)
        w = max(-self.max_w, min(self.max_w, w * v / self.speed))
        return wheel_speeds(v, w, self.tread)
