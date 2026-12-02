"""
gnss_reader.py ― GNSS受信機からのデータ読み取りと補正データの転送（学習ステップ④）

接続: ZED-F9P ボード ─USBケーブル→ Raspberry Pi  (/dev/ttyACM0 として見える)

  受信機 → Pi : NMEA文 (位置)        ← このプログラムで読む
  Pi → 受信機 : RTCM3 (補正データ)   ← 基地局やVRSから受け取ったものを書き込む

補正データの入手方法 (どれか1つ):
  - 自前の基地局     : 基地局側で  str2str -in serial://ttyACM0:115200 -out tcpsvr://:2101
                        (RTKLIB の str2str。基地局のPiで実行) → ここでは tcp://基地局IP:2101 を指定
  - VRS (NTRIP)      : ntrip://ユーザー:パスワード@サーバー:ポート/マウントポイント
                        (契約した配信事業者から提供される情報を入れる)

  ※ RTCM の書き込みと NMEA の読み取りを同じシリアルポートで同時に行うので、
     この1つのプログラムで両方を担当する (2つのプログラムで同じポートを開くと失敗する)。
"""

import base64
import socket
import threading
import time
from urllib.parse import urlparse

import serial   # pip install pyserial

from . import nmea


class GnssReader:
    def __init__(self, port="/dev/ttyACM0", baud=115200, correction_url=None, log_raw=None):
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.lock = threading.Lock()
        self.latest = None          # 最新の測位結果 (辞書)
        self.rmc = None
        self.correction_url = correction_url
        self.corr_bytes = 0          # 受信した補正データ量 (通信状態の確認用)
        self.raw = open(log_raw, "a") if log_raw else None
        self.running = True
        threading.Thread(target=self._read_loop, daemon=True).start()
        if correction_url:
            threading.Thread(target=self._correction_loop, daemon=True).start()

    # ---------- NMEA 読み取り ----------
    def _read_loop(self):
        while self.running:
            line = self.ser.readline().decode("ascii", errors="ignore").strip()
            if not line.startswith("$"):
                continue
            if self.raw:
                self.raw.write("%.3f,%s\n" % (time.time(), line))
            msg = nmea.parse(line)
            if isinstance(msg, nmea.GGA) and msg.lat is not None:
                with self.lock:
                    self.latest = {"t": time.monotonic(), "lat": msg.lat, "lon": msg.lon,
                                   "fix": msg.fix, "sats": msg.num_sats, "hdop": msg.hdop,
                                   "alt": msg.alt, "age": msg.age, "utc": msg.time_utc}
            elif isinstance(msg, nmea.RMC):
                with self.lock:
                    self.rmc = msg

    def get(self):
        with self.lock:
            return dict(self.latest) if self.latest else None

    # ---------- 補正データ (RTCM3) 転送 ----------
    def _correction_loop(self):
        u = urlparse(self.correction_url)
        while self.running:
            try:
                s = socket.create_connection((u.hostname, u.port), timeout=5)
                if u.scheme == "ntrip":
                    # NTRIP v1 のリクエスト。VRSでは自分の概略位置(GGA)を送る必要がある。
                    auth = base64.b64encode(("%s:%s" % (u.username, u.password)).encode()).decode()
                    req = ("GET %s HTTP/1.0\r\nUser-Agent: NTRIP school-rover/1.0\r\n"
                           "Authorization: Basic %s\r\n\r\n" % (u.path, auth))
                    s.sendall(req.encode())
                    head = s.recv(1024)
                    if b"200" not in head.split(b"\r\n")[0]:
                        raise ConnectionError("NTRIP応答エラー: %r" % head[:40])
                last_gga = 0
                s.settimeout(5)
                while self.running:
                    data = s.recv(4096)
                    if not data:
                        raise ConnectionError("切断")
                    self.ser.write(data)            # 受信機へそのまま書き込む
                    self.corr_bytes += len(data)
                    if u.scheme == "ntrip" and time.monotonic() - last_gga > 10:
                        g = self.get()
                        if g:
                            s.sendall((self._gga_sentence(g) + "\r\n").encode())
                        last_gga = time.monotonic()
            except (OSError, ConnectionError) as e:
                print("[補正] 再接続します:", e)
                time.sleep(2)

    @staticmethod
    def _gga_sentence(g):
        """VRS サーバーへ送る概略位置の GGA 文を作る"""
        def dm(v, is_lat):
            d = int(abs(v))
            m = (abs(v) - d) * 60
            return ("%02d%08.5f" if is_lat else "%03d%08.5f") % (d, m)
        body = "GPGGA,%s,%s,%s,%s,%s,1,%02d,%.1f,%.1f,M,0.0,M,," % (
            g["utc"], dm(g["lat"], True), "N" if g["lat"] >= 0 else "S",
            dm(g["lon"], False), "E" if g["lon"] >= 0 else "W", g["sats"], g["hdop"], g["alt"])
        return nmea.make_sentence(body)


if __name__ == "__main__":
    # 単体テスト: 受信機をつないで実行すると、1秒ごとに状態を表示する
    import sys
    url = sys.argv[1] if len(sys.argv) > 1 else None
    r = GnssReader(correction_url=url)
    while True:
        time.sleep(1)
        g = r.get()
        if g:
            print("%s  %.8f %.8f  %s  衛星%d  HDOP%.2f  補正受信%dB" % (
                g["utc"], g["lat"], g["lon"], nmea.FIX_NAMES.get(g["fix"], g["fix"]),
                g["sats"], g["hdop"], r.corr_bytes))
        else:
            print("データ待ち…")
