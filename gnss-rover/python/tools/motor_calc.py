"""
motor_calc.py ― モーターの必要トルクとバッテリー容量の計算 (docs/04 の計算を再現する)

    python3 tools/motor_calc.py                 (標準条件)
    python3 tools/motor_calc.py --mass 15 --crr 0.12 --slope 5

条件を変えて「何が効いているか」を生徒自身が確かめられるようにしている。
"""

import argparse
import math

g = 9.81

ap = argparse.ArgumentParser()
ap.add_argument("--mass", type=float, default=12.0, help="車両総質量 [kg]")
ap.add_argument("--crr", type=float, default=0.10, help="転がり抵抗係数 (舗装0.02 / 締まった土0.05 / 砂・柔らかい土0.10〜0.15)")
ap.add_argument("--slope", type=float, default=5.0, help="登坂角度 [deg]")
ap.add_argument("--acc", type=float, default=0.5, help="加速度 [m/s^2]")
ap.add_argument("--v", type=float, default=0.5, help="最高走行速度 [m/s]")
ap.add_argument("--wheel_d", type=float, default=0.150, help="車輪直径 [m]")
ap.add_argument("--n_drive", type=int, default=2, help="駆動輪の数")
ap.add_argument("--sf", type=float, default=2.0, help="安全率")
ap.add_argument("--eta", type=float, default=0.6, help="モーター+ギヤの総合効率")
ap.add_argument("--p_elec", type=float, default=9.0, help="電子機器の消費電力 [W] (Pi5≈5, GNSS≈1, ESP32≈0.5, 無線等)")
ap.add_argument("--hours", type=float, default=1.0, help="連続運転時間 [h]")
ap.add_argument("--v_batt", type=float, default=12.8, help="バッテリー公称電圧 [V]")
ap.add_argument("--dod", type=float, default=0.8, help="使ってよい容量の割合 (放電深度)")
a = ap.parse_args()

r = a.wheel_d / 2
th = math.radians(a.slope)
F_roll = a.crr * a.mass * g * math.cos(th)
F_slope = a.mass * g * math.sin(th)
F_acc = a.mass * a.acc
F_total = F_roll + F_slope + F_acc
T_wheel = F_total * r / a.n_drive
T_design = T_wheel * a.sf
rpm = a.v / (math.pi * a.wheel_d) * 60

print("■ 走行抵抗 (質量 %.1f kg)" % a.mass)
print("  転がり抵抗 F1 = Crr·m·g·cosθ = %.2f N" % F_roll)
print("  登坂抵抗   F2 = m·g·sinθ     = %.2f N  (θ=%.1f°)" % (F_slope, a.slope))
print("  加速抵抗   F3 = m·a          = %.2f N  (a=%.2f m/s²)" % (F_acc, a.acc))
print("  合計 F = %.2f N" % F_total)
print("■ 車輪1個あたりのトルク T = F·r / 駆動輪数 = %.3f N·m  → 安全率%.1f で %.2f N·m (%.1f kgf·cm)" % (
    T_wheel, a.sf, T_design, T_design / g * 100))
print("■ 必要回転数  n = v / (π·D) × 60 = %.1f rpm  (v=%.2f m/s, D=%.0f mm)" % (rpm, a.v, a.wheel_d * 1000))
print("  → 制御の余裕を考え、無負荷回転数は %.0f rpm 以上のモーターを選ぶ" % (rpm * 1.5))

# 平地を一定速度で走るときの電力 (平均)
v_avg = a.v * 0.7   # 停止・旋回を含めた平均速度の仮定
P_mech_flat = F_roll * v_avg
P_motor = P_mech_flat / a.eta
P_total = P_motor + a.p_elec
E = P_total * a.hours
cap_Wh = E / a.dod
print("■ 消費電力 (平地・平均速度 %.2f m/s と仮定)" % v_avg)
print("  走行の機械的動力 = F1·v = %.1f W → モーター入力 = %.1f W (効率%.0f%%)" % (P_mech_flat, P_motor, a.eta * 100))
print("  電子機器 %.1f W → 合計 %.1f W" % (a.p_elec, P_total))
print("■ バッテリー容量: %.1f h 運転 → %.1f Wh / 放電深度%.0f%% → %.1f Wh 以上 = %.1f Ah (%.1f V)" % (
    a.hours, E, a.dod * 100, cap_Wh, cap_Wh / a.v_batt, a.v_batt))
print("  ※坂道・砂地・低温(冬の朝)では消費が増え容量が減る。実測した電流で必ず確かめること。")
