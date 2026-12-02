"""
pid.py ― PID 制御器 (Python版。ESP32側の C++ 版と同じ考え方)

  操作量 u = Kp*e + Ki*∫e dt + Kd*de/dt

  P (比例): 今のずれに比例して修正する。大きすぎると振動する。
  I (積分): ずれが残り続けると少しずつ修正を強める。定常偏差を消す。大きすぎると行き過ぎる。
  D (微分): ずれの変化が速いとブレーキをかける。振動を抑えるがノイズに弱い。

実用上の工夫:
  - 出力制限 (u_min〜u_max)        : モーターに無理な指令を出さない
  - アンチワインドアップ             : 出力が制限に張り付いている間は積分を止める
  - 微分は「測定値」の変化から計算  : 目標値が急に変わったときの跳ね(微分キック)を防ぐ
"""


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, u_min=-1e9, u_max=1e9):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.u_min, self.u_max = u_min, u_max
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_meas = None

    def update(self, error, dt, measurement=None):
        """error: 目標 - 現在値 / dt: 前回からの経過時間[s] / measurement: 微分用の測定値(任意)"""
        if dt <= 0:
            return 0.0
        # 微分項 (測定値があればそちらを使う)
        d = 0.0
        if measurement is not None:
            if self.prev_meas is not None:
                d = -(measurement - self.prev_meas) / dt
            self.prev_meas = measurement
        u_unsat = self.kp * error + self.ki * (self.integral + error * dt) + self.kd * d
        u = max(self.u_min, min(self.u_max, u_unsat))
        if u == u_unsat:               # 飽和していないときだけ積分する (アンチワインドアップ)
            self.integral += error * dt
        return u
