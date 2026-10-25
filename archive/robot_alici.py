"""Robot tarafi: UDP'den gelen komutlari Roboteq'e iletir. Guvenli varsayilan = DUR.

Calistirma:  python robot_alici.py --allow-ip 192.168.137.98
             python robot_alici.py --dry-run          (seri porta dokunmaz)

Hiz hesabi sirasi: kol (-1..1) -> kare egrisi -> donus yumusatma -> karistirma -> olcek
(normal veya turbo) -> yon ayarlari -> HARD_LIMIT kirpma -> ivme sinirlama -> HARD_LIMIT kirpma.
"""
import argparse
import math
import select
import signal
import socket
import sys
import time

import agvproto

# ---------- AYARLAR ----------
SERIAL_PORT = "/dev/ttyS3"  # Roboteq her zaman COM4'e bagli
BAUD = 115200
BASE_MAX_SPEED = 200        # normal maksimum (-1000..1000 olcegi)
BOOST_FACTOR = 2.0          # L2 basili iken maksimum hiz carpani
HARD_LIMIT = 400            # MUTLAK UST SINIR: hicbir kosulda motora bundan buyuk deger gitmez
TURN_FACTOR = 0.5
INVERT_M1 = False
INVERT_M2 = False
SWAP_MOTORS = True
LOOP_HZ = 50
TIMEOUT = 0.25              # sn: bu surede gecerli paket gelmezse ANINDA DUR
ARM_THRESHOLD = 50          # silahlanmak icin |gaz|,|donus| bundan kucuk olmali (kol notr)
ACCEL_PER_LOOP = 16         # dongu basi maks. hiz artisi (50 Hz'de 800 birim/sn)
DECEL_PER_LOOP = 60         # dongu basi maks. hiz azalisi (kol birakilinca/turbo kapaninca)
# -----------------------------

assert 0 < BASE_MAX_SPEED * BOOST_FACTOR <= HARD_LIMIT <= 1000, "hiz ayarlari tutarsiz"
assert 0 < ACCEL_PER_LOOP <= DECEL_PER_LOOP


def clamp(v, lo, hi):
    if v != v:                       # NaN -> 0
        return 0.0
    return max(lo, min(hi, v))


def shape(x):
    """Kare egrisi: kucuk kol hareketi hassas, tam itiste tam hiz. Isaret korunur."""
    x = clamp(x, -1.0, 1.0)
    return math.copysign(x * x, x)


def targets(throttle, turn, boost):
    """Kol degerlerinden (-1..1) hedef motor hizlari (M1, M2). |sonuc| <= HARD_LIMIT garanti."""
    t = shape(throttle)
    u = shape(turn)
    u *= 1.0 - (1.0 - TURN_FACTOR) * abs(t)    # hizliyken donus yumusar
    left = clamp(t + u, -1.0, 1.0)
    right = clamp(t - u, -1.0, 1.0)
    if SWAP_MOTORS:
        left, right = right, left
    scale = min(BASE_MAX_SPEED * (BOOST_FACTOR if boost else 1.0), HARD_LIMIT)
    m1 = left * scale * (-1 if INVERT_M1 else 1)
    m2 = right * scale * (-1 if INVERT_M2 else 1)
    return clamp(m1, -HARD_LIMIT, HARD_LIMIT), clamp(m2, -HARD_LIMIT, HARD_LIMIT)


def ramp(out, target):
    """Bir dongude out'u target'a dogru ilerlet. Hizlanma ACCEL, yavaslama/yon degisimi DECEL ile sinirli."""
    out = clamp(out, -HARD_LIMIT, HARD_LIMIT)
    target = clamp(target, -HARD_LIMIT, HARD_LIMIT)
    if out != 0 and target * out < 0:          # ters yone gecis: once sifira in
        new = out - math.copysign(min(abs(out), DECEL_PER_LOOP), out)
    elif abs(target) < abs(out):               # yavaslama
        new = out + clamp(target - out, -DECEL_PER_LOOP, DECEL_PER_LOOP)
    else:                                      # hizlanma (veya sabit)
        new = out + clamp(target - out, -ACCEL_PER_LOOP, ACCEL_PER_LOOP)
    return clamp(new, -HARD_LIMIT, HARD_LIMIT)


class Motor:
    def __init__(self, dry):
        self.dry = dry
        self.ser = None
        self.last = (None, None)
        if not dry:
            import serial
            self.ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.02)
            time.sleep(0.5)
            self.ser.write(b"\r\r")

    def set(self, m1, m2):
        m1 = int(clamp(m1, -HARD_LIMIT, HARD_LIMIT))   # son savunma hatti
        m2 = int(clamp(m2, -HARD_LIMIT, HARD_LIMIT))
        if self.dry:
            if (m1, m2) != self.last:
                print(f"[dry] M1={m1} M2={m2}", flush=True)
            self.last = (m1, m2)
            return
        self.ser.write(f"!G 1 {m1}\r".encode())
        self.ser.write(f"!G 2 {m2}\r".encode())
        self.ser.reset_input_buffer()
        self.last = (m1, m2)

    def stop(self):
        try:
            self.set(0, 0)
        except Exception:
            pass

    def close(self):
        for _ in range(3):
            self.stop()
            time.sleep(0.03)
        if self.ser:
            self.ser.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--udp-port", type=int, default=agvproto.DEFAULT_PORT)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--allow-ip", help="Sadece bu IP'den gelen paketleri kabul et")
    ap.add_argument("--dry-run", action="store_true", help="Seri porta yazma, sadece logla")
    args = ap.parse_args()

    key = agvproto.load_key()
    motor = Motor(args.dry_run)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.bind, args.udp_port))
    sock.setblocking(False)

    def _bye(signum, frame):
        raise KeyboardInterrupt
    for s in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(s, _bye)

    print(f"Dinleniyor UDP {args.bind}:{args.udp_port} | seri: "
          f"{'DRY-RUN' if args.dry_run else SERIAL_PORT} | normal={BASE_MAX_SPEED} "
          f"turbo={BASE_MAX_SPEED * BOOST_FACTOR:.0f} sert-limit={HARD_LIMIT} | timeout={TIMEOUT}s", flush=True)

    last_seq = -1
    last_rx = 0.0           # son GECERLI paket zamani
    armed = False
    cmd_t = cmd_u = 0.0     # istenen (-1..1, dogrusal kol)
    cmd_boost = False
    out1 = out2 = 0.0       # uygulanan motor hizlari
    state = "BEKLE"
    dt = 1.0 / LOOP_HZ
    try:
        while True:
            r, _, _ = select.select([sock], [], [], dt)
            while r:                               # kuyruktaki tum paketleri bosalt
                try:
                    data, addr = sock.recvfrom(256)
                except BlockingIOError:
                    break
                if args.allow_ip and addr[0] != args.allow_ip:
                    continue
                pkt = agvproto.unpack(key, data)
                if pkt is None:
                    continue                      # imza/format/sürüm hatali: sessizce at
                seq, enable, boost, t, u = pkt
                if seq <= last_seq:
                    continue                      # tekrar/eski paket
                last_seq = seq
                last_rx = time.monotonic()
                if not enable:
                    armed = False
                    cmd_t = cmd_u = 0.0
                    cmd_boost = False
                elif not armed:
                    cmd_t = cmd_u = 0.0           # silahlanana kadar komut yok sayilir
                    cmd_boost = False
                    if abs(t) < ARM_THRESHOLD and abs(u) < ARM_THRESHOLD:
                        armed = True
                else:
                    cmd_t, cmd_u, cmd_boost = t / 1000.0, u / 1000.0, boost
                r, _, _ = select.select([sock], [], [], 0)

            link_ok = (time.monotonic() - last_rx) < TIMEOUT
            if not link_ok or not armed:
                # baglanti yok / surus kapali / silahsiz: ANINDA dur, rampa yok
                if not link_ok:
                    armed = False
                cmd_t = cmd_u = 0.0
                cmd_boost = False
                out1 = out2 = 0.0
                new_state = "BAGLANTI YOK-DURDU" if not link_ok else "SILAHSIZ"
            else:
                tgt1, tgt2 = targets(cmd_t, cmd_u, cmd_boost)
                out1, out2 = ramp(out1, tgt1), ramp(out2, tgt2)
                if cmd_t or cmd_u:
                    new_state = "TURBO" if cmd_boost else "SURUS"
                else:
                    new_state = "HAZIR"
            if new_state != state:
                print(f"[{time.strftime('%H:%M:%S')}] {new_state}", flush=True)
                state = new_state

            motor.set(out1, out2)
    except KeyboardInterrupt:
        print("\nKapaniyor...", flush=True)
    except Exception as e:
        print(f"HATA: {type(e).__name__}: {e}", file=sys.stderr, flush=True)
        raise
    finally:
        motor.close()
        sock.close()
        print("Durdu, port kapandi.", flush=True)


if __name__ == "__main__":
    main()
