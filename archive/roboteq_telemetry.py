#!/usr/bin/env python3
# pip install pyserial pynput
"""
Roboteq SBL2360T: sürüş + sürekli telemetri (enkoder, RPM, akım, voltaj, bayraklar)
+ diferansiyel odometri + CSV loglama.

Telemetri iki modda çalışır:
  1) STREAM : Roboteq "Query History" özelliği. Sorgular bir kez tanımlanır,
              "# nn" ile sürücü her nn ms'de bir sorguyu kendisi gönderir.
  2) POLL   : PC her sorguyu kendisi sorar (yedek mod, stream çalışmazsa otomatik devreye girer).

Kullanım:
  python roboteq_telemetry.py --port COM8
  python roboteq_telemetry.py --port /dev/ttyUSB0 --log run1.csv
  python roboteq_telemetry.py --poll          # stream'i zorla kapat
  python roboteq_telemetry.py --no-keys       # sadece oku (motor komutu gönderme)
"""
import argparse
import csv
import math
import re
import threading
import time
from dataclasses import dataclass, field

import serial

# =====================  AYARLAR  =====================
PORT = "COM8"
BAUD = 115200                 # cpr: RSBR=0 -> 115200

# --- .cpr dosyasından ---
ENC_PPR = 1024                # EPPR (her iki kanal)
MAX_RPM = 2865                # MXRPM; MMOD=1 (closed loop speed) iken !G 1000 = bu RPM

# --- ROBOTUN (BİLİNMİYOR, ölç/gir) ---
GEAR_RATIO = 1.0              # motor mili devri / tekerlek devri (direkt tahrik ise 1.0)
WHEEL_RADIUS = 0.10           # m
TRACK_WIDTH = 0.50            # m (sol-sağ tekerlek orta noktaları arası)

# --- Kanal eşleme (önceki koddaki SWAP_MOTORS=True'ya göre: ch1=sağ, ch2=sol) ---
LEFT_CH, RIGHT_CH = 2, 1
ENC_SIGN = {1: 1, 2: 1}       # ileri giderken x azalıyorsa ilgili kanalı -1 yap

# --- Telemetri ---
# Stream modunda hepsi TEK bir döngüde sırayla gönderilir (round-robin).
# Her sorgu: 1 / (len(STREAM_QUERIES) * STREAM_INTERVAL_MS) Hz ile gelir.
STREAM_QUERIES = ["C", "S", "A", "FM", "FF", "V", "T"]
STREAM_INTERVAL_MS = 5        # 7 sorgu x 5 ms = ~28 Hz her biri, ~2.5 KB/s
POLL_FAST = ["C", "S"]        # poll modunda her turda
POLL_SLOW = ["A", "FM", "FF", "V", "T"]   # poll modunda her SLOW_EVERY turda bir
POLL_HZ = 40
SLOW_EVERY = 10
USE_RELATIVE_COUNTS = False   # True: "CR" kullan (okununca sıfırlanan fark sayacı)

# --- Sürüş (eski kodla aynı) ---
MAX_CMD = 200                 # -1000..1000 (MMOD=1 ise 200 -> ~573 RPM)
TURN_FACTOR = 0.5
CMD_HZ = 20                   # RWD=1000 ms olduğu için >=2 Hz şart; 20 Hz rahat
# =====================================================

COUNTS_PER_WHEEL_REV = ENC_PPR * 4 * GEAR_RATIO       # x4 quadrature (bench'te doğrula!)
METERS_PER_COUNT = 2 * math.pi * WHEEL_RADIUS / COUNTS_PER_WHEEL_REV
COUNT_QUERY = "CR" if USE_RELATIVE_COUNTS else "C"

# Bayrak isimleri (bit0 = en düşük). Roborun+ ile karşılaştırarak doğrula.
FAULT_BITS = ["Overheat", "Overvoltage", "Undervoltage", "ShortCircuit",
              "EStop", "MotorSensorSetupFault", "MosfetFailure", "DefaultConfig"]
MOTOR_STATUS_BITS = ["AmpsLimitActive", "MotorStalled", "LoopError", "SafetyStop",
                     "FwdLimit", "RevLimit", "AmpsTrigger"]

LINE_RE = re.compile(r"^([A-Z]{1,4})=(-?\d+(?::-?\d+)*)$")


def decode_bits(value, names):
    return [n for i, n in enumerate(names) if value & (1 << i)]


def wrap32(d):
    """int32 sayaç taşmasına dayanıklı fark."""
    return (d + 2**31) % 2**32 - 2**31


@dataclass
class State:
    t: float = 0.0
    x: float = 0.0
    y: float = 0.0
    th: float = 0.0
    v: float = 0.0            # m/s (S sorgusundan)
    w: float = 0.0            # rad/s
    counts: tuple = (0, 0)    # ham sayaç (ch1, ch2)
    rpm: tuple = (0, 0)       # motor mili RPM (ch1, ch2)
    amps: tuple = (0.0, 0.0)  # A  (?A, 0.1 A biriminde varsayıldı -> doğrula)
    volts: tuple = ()         # ?V ham: (dahili*10, batarya*10, 5V mV) -> doğrula
    temps: tuple = ()         # °C
    fault_flags: int = 0
    motor_flags: tuple = (0, 0)
    ages: dict = field(default_factory=dict)   # sorgu -> son güncelleme zamanı


class Roboteq:
    def __init__(self, port, baud, log_path=None, serial_obj=None):
        self.ser = serial_obj or serial.Serial(port, baud, timeout=0.02, write_timeout=0.2)
        self._wlock = threading.Lock()
        self._slock = threading.Lock()
        self._stop = threading.Event()
        self.state = State()
        self._prev_counts = None
        self.mode = None
        self.stats = {"lines": 0, "bad": 0, "acks": 0, "nacks": 0}
        self._log = None
        self._csv = None
        if log_path:
            self._log = open(log_path, "w", newline="")
            self._csv = csv.writer(self._log)
            self._csv.writerow(["t_host", "query", "values"])
        self._rx = threading.Thread(target=self._reader, daemon=True)

    # ---------- düşük seviye ----------
    def _send(self, text):
        with self._wlock:
            self.ser.write((text + "\r").encode())

    def open(self):
        time.sleep(0.3)
        self._send("")                 # satır senkronu
        time.sleep(0.05)
        self._send("^ECHOF 1")         # echo kapat (RAM'de; kalıcı değil)
        time.sleep(0.05)
        self._send("#")                # önceki oturumdan kalan otomatik gönderimi durdur
        time.sleep(0.05)
        self._send("# C")              # geçmiş tamponunu temizle
        time.sleep(0.05)
        self.ser.reset_input_buffer()
        self._rx.start()

    def close(self):
        self._stop.set()
        try:
            self._send("#")
            self.stop_motors()
        except Exception:
            pass
        time.sleep(0.1)
        self.ser.close()
        if self._log:
            self._log.close()

    # ---------- komutlar ----------
    def drive(self, ch, value):
        self._send(f"!G {ch} {int(max(-1000, min(1000, value)))}")

    def stop_motors(self):
        for _ in range(3):
            self.drive(1, 0)
            self.drive(2, 0)
            time.sleep(0.02)

    def reset_counters(self):
        self._send("!C 1 0")
        self._send("!C 2 0")
        self._prev_counts = None

    # ---------- telemetri başlatma ----------
    def start_stream(self):
        self._send("#")
        time.sleep(0.05)
        self._send("# C")
        time.sleep(0.05)
        for q in [COUNT_QUERY if q == "C" else q for q in STREAM_QUERIES]:
            self._send(f"?{q}")
            time.sleep(0.02)
        self._send(f"# {STREAM_INTERVAL_MS}")
        self.mode = "STREAM"

    def start_poll(self):
        self._send("#")
        time.sleep(0.05)
        self._send("# C")
        self.mode = "POLL"
        threading.Thread(target=self._poll_loop, daemon=True).start()

    def start_telemetry(self, force_poll=False):
        if not force_poll:
            self.start_stream()
            t0 = time.time()
            while time.time() - t0 < 1.5:
                if self.state.ages.get("S") or self.state.ages.get("CR"):
                    return self.mode
                time.sleep(0.05)
            print("[uyarı] Stream verisi gelmedi, POLL moduna geçiliyor.")
        self.start_poll()
        return self.mode

    def _poll_loop(self):
        period = 1.0 / POLL_HZ
        n = 0
        fast = [COUNT_QUERY if q == "C" else q for q in POLL_FAST]
        while not self._stop.is_set():
            t0 = time.time()
            for q in fast:
                self._send(f"?{q}")
            if n % SLOW_EVERY == 0:
                for q in POLL_SLOW:
                    self._send(f"?{q}")
            n += 1
            time.sleep(max(0.0, period - (time.time() - t0)))

    # ---------- okuyucu thread ----------
    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:
                print(f"[seri hata] {e}")
                break
            if not chunk:
                continue
            buf += chunk
            # Roboteq satırları '\r' ile biter
            while True:
                idx = min([i for i in (buf.find(b"\r"), buf.find(b"\n")) if i >= 0], default=-1)
                if idx < 0:
                    break
                line, buf = buf[:idx].strip(), buf[idx + 1:]
                if line:
                    self._handle_line(line.decode(errors="ignore"))
            if len(buf) > 256:      # çöp birikmesin
                buf = b""

    def _handle_line(self, line):
        self.stats["lines"] += 1
        if line == "+":
            self.stats["acks"] += 1
            return
        if line == "-":
            self.stats["nacks"] += 1
            return
        m = LINE_RE.match(line)
        if not m:
            self.stats["bad"] += 1
            return
        name, vals = m.group(1), [int(x) for x in m.group(2).split(":")]
        now = time.monotonic()
        if self._csv:
            self._csv.writerow([f"{now:.4f}", name, ":".join(map(str, vals))])
        with self._slock:
            s = self.state
            s.ages[name] = now
            s.t = now
            if name in ("C", "CR") and len(vals) >= 2:
                self._on_counts(name, vals, now)
            elif name == "S" and len(vals) >= 2:
                s.rpm = (vals[0], vals[1])
                self._on_speed()
            elif name == "A":
                s.amps = tuple(v / 10.0 for v in vals[:2])
            elif name == "V":
                s.volts = tuple(vals)
            elif name == "T":
                s.temps = tuple(vals)
            elif name == "FF":
                s.fault_flags = vals[0]
            elif name == "FM" and len(vals) >= 2:
                s.motor_flags = (vals[0], vals[1])

    # ---------- odometri ----------
    def _on_counts(self, name, vals, now):
        s = self.state
        if name == "C":
            s.counts = (vals[0], vals[1])
            if self._prev_counts is None:
                self._prev_counts = s.counts
                return
            d1 = wrap32(s.counts[0] - self._prev_counts[0])
            d2 = wrap32(s.counts[1] - self._prev_counts[1])
            self._prev_counts = s.counts
        else:                         # CR: zaten fark
            d1, d2 = vals[0], vals[1]
            s.counts = (s.counts[0] + d1, s.counts[1] + d2)
        d = {1: d1 * ENC_SIGN[1], 2: d2 * ENC_SIGN[2]}
        dl = d[LEFT_CH] * METERS_PER_COUNT
        dr = d[RIGHT_CH] * METERS_PER_COUNT
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / TRACK_WIDTH
        s.x += ds * math.cos(s.th + dth / 2.0)
        s.y += ds * math.sin(s.th + dth / 2.0)
        s.th = (s.th + dth + math.pi) % (2 * math.pi) - math.pi

    def _on_speed(self):
        s = self.state
        rpm = {1: s.rpm[0] * ENC_SIGN[1], 2: s.rpm[1] * ENC_SIGN[2]}
        k = 2 * math.pi * WHEEL_RADIUS / 60.0 / GEAR_RATIO
        vl, vr = rpm[LEFT_CH] * k, rpm[RIGHT_CH] * k
        s.v = (vl + vr) / 2.0
        s.w = (vr - vl) / TRACK_WIDTH

    def snapshot(self):
        with self._slock:
            return State(**{**self.state.__dict__, "ages": dict(self.state.ages)})


# ---------------- klavye sürüşü ----------------
def run_keyboard(rb, no_keys):
    from pynput import keyboard
    pressed, running = set(), [True]

    def on_press(key):
        if key == keyboard.Key.esc:
            running[0] = False
            return False
        try:
            pressed.add(key.char.lower())
        except AttributeError:
            pass

    def on_release(key):
        try:
            pressed.discard(key.char.lower())
        except AttributeError:
            pass

    if not no_keys:
        keyboard.Listener(on_press=on_press, on_release=on_release).start()
    clamp = lambda v: max(-1.0, min(1.0, v))
    period, last_print = 1.0 / CMD_HZ, 0.0
    print("WASD: sürüş | R: odometri sıfırla | Esc: çıkış")

    while running[0]:
        t0 = time.time()
        if not no_keys:
            thr = ("w" in pressed) - ("s" in pressed)
            trn = ("d" in pressed) - ("a" in pressed)
            if "r" in pressed:
                rb.reset_counters()
                with rb._slock:
                    rb.state.x = rb.state.y = rb.state.th = 0.0
            if thr:
                trn *= TURN_FACTOR
            left, right = clamp(thr + trn), clamp(thr - trn)
            cmd = {LEFT_CH: left * MAX_CMD, RIGHT_CH: right * MAX_CMD}
            rb.drive(1, cmd[1])
            rb.drive(2, cmd[2])
        if time.time() - last_print > 0.1:
            s = rb.snapshot()
            vbat = f"{s.volts[1] / 10:.1f}V" if len(s.volts) > 1 else "-"
            print(f"\r[{rb.mode}] cnt={s.counts} rpm={s.rpm} I={s.amps} Vbat={vbat} "
                  f"T={s.temps} x={s.x:.2f} y={s.y:.2f} th={math.degrees(s.th):.1f}° "
                  f"v={s.v:.2f} w={s.w:.2f} FF={decode_bits(s.fault_flags, FAULT_BITS)} "
                  f"FM={[decode_bits(f, MOTOR_STATUS_BITS) for f in s.motor_flags]} "
                  f"bad={rb.stats['bad']}   ", end="")
            last_print = time.time()
        time.sleep(max(0.0, period - (time.time() - t0)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=PORT)
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--log", default=None, help="ham telemetriyi CSV'ye yaz")
    ap.add_argument("--poll", action="store_true", help="stream yerine poll kullan")
    ap.add_argument("--no-keys", action="store_true", help="motor komutu gönderme, sadece oku")
    a = ap.parse_args()

    rb = Roboteq(a.port, a.baud, a.log)
    rb.open()
    print("Telemetri modu:", rb.start_telemetry(force_poll=a.poll))
    try:
        run_keyboard(rb, a.no_keys)
    except KeyboardInterrupt:
        pass
    finally:
        rb.close()
        print("\nDurdu, port kapandı.")


if __name__ == "__main__":
    main()