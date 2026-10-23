"""AGV UDP protokolu (iki tarafta ortak). Paket = 20 bayt govde + 16 bayt HMAC-SHA256 kirpilmis.

Govde: magic 'AGV1'(4) | surum u8 | bayraklar u8 | sira u64 (ms, artan) | gaz i16 | donus i16 | rezerv u16
Bayraklar: bit0 = ENABLE (surus acik), bit1 = BOOST (turbo, L2). gaz/donus: -1000..1000 (dogrusal kol degeri).
"""
import hashlib
import hmac
import os
import struct

MAGIC = b"AGV1"
VERSION = 2
FLAG_ENABLE = 1
FLAG_BOOST = 2
BODY = struct.Struct("!4sBBQhhH")      # 4+1+1+8+2+2+2 = 20 bayt
MAC_LEN = 16
PACKET_LEN = BODY.size + MAC_LEN
DEFAULT_PORT = 5005
KEY_PATH = os.path.expanduser("~/.agv_key")   # shared secret; never part of the repo


def load_key(path=KEY_PATH):
    with open(path, "rb") as f:
        key = f.read().strip()
    if len(key) < 32:
        raise SystemExit(f"Anahtar cok kisa: {path}")
    return key


def _mac(key, body):
    return hmac.new(key, body, hashlib.sha256).digest()[:MAC_LEN]


def pack(key, seq, enable, throttle, turn, boost=False):
    t = max(-1000, min(1000, int(throttle)))
    u = max(-1000, min(1000, int(turn)))
    flags = (FLAG_ENABLE if enable else 0) | (FLAG_BOOST if (boost and enable) else 0)
    body = BODY.pack(MAGIC, VERSION, flags, seq, t, u, 0)
    return body + _mac(key, body)


def unpack(key, data):
    """Gecerliyse (seq, enable, boost, gaz, donus), degilse None doner."""
    if len(data) != PACKET_LEN:
        return None
    body, mac = data[:BODY.size], data[BODY.size:]
    if not hmac.compare_digest(mac, _mac(key, body)):
        return None
    magic, ver, flags, seq, t, u, _ = BODY.unpack(body)
    if magic != MAGIC or ver != VERSION or abs(t) > 1000 or abs(u) > 1000:
        return None
    enable = bool(flags & FLAG_ENABLE)
    return seq, enable, bool(flags & FLAG_BOOST) and enable, t, u
