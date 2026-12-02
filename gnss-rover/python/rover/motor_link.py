"""
motor_link.py ― Raspberry Pi ⇔ ESP32 の通信（学習ステップ⑩）

通信方式: USBシリアル 115200bps, 1行1メッセージの文字列 (人が読めるので学習・デバッグしやすい)

  Pi → ESP32 (10Hz):   V,<左輪速度mm/s>,<右輪速度mm/s>\n       例: V,300,280
  ESP32 → Pi (20Hz):   T,<ms>,<左実速度>,<右実速度>,<左累積mm>,<右累積mm>,<方位deg>,<角速度deg/s>,<非常停止>\n

  ESP32 側は「0.3秒以上 V 指令が来なければモーター停止」(ウォッチドッグ) を持つ。
  → Pi のプログラムが止まっても、車は暴走しない。
"""

import math
import threading
import time

import serial


class MotorLink:
    def __init__(self, port="/dev/ttyUSB0", baud=115200):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.lock = threading.Lock()
        self.telem = None
        threading.Thread(target=self._rx, daemon=True).start()

    def send(self, v_left, v_right):
        """左右の車輪速度 [m/s] を送る"""
        self.ser.write(b"V,%d,%d\n" % (round(v_left * 1000), round(v_right * 1000)))

    def stop(self):
        self.send(0.0, 0.0)

    def _rx(self):
        while True:
            line = self.ser.readline().decode("ascii", errors="ignore").strip()
            p = line.split(",")
            if len(p) == 9 and p[0] == "T":
                try:
                    with self.lock:
                        self.telem = {
                            "t": time.monotonic(),
                            "vl": float(p[2]) / 1000, "vr": float(p[3]) / 1000,
                            "dl": float(p[4]) / 1000, "dr": float(p[5]) / 1000,
                            "yaw": math.radians(float(p[6])),
                            "yaw_rate": math.radians(float(p[7])),
                            "estop": int(p[8]),
                        }
                except ValueError:
                    pass

    def get(self):
        with self.lock:
            return dict(self.telem) if self.telem else None
