# Hace tramas de APRS, AIS y RS41, las ensucia y mira cuantas lee test_deco. Uso: test_deco.py test_deco.exe
import math, struct, subprocess, sys
import numpy as np
from concurrent.futures import ThreadPoolExecutor
EXE = str(__import__("pathlib").Path(sys.argv[1]).resolve()); FS = 250000; r0 = np.random.default_rng(3)
def x25(d):
    c = 0xFFFF
    for x in d:
        c ^= x
        for _ in range(8): c = c >> 1 ^ 0x8408 if c & 1 else c >> 1
    return struct.pack("<H", c ^ 0xFFFF)
def hdlc(d, pre):
    f = [0, 1, 1, 1, 1, 1, 1, 0]; b = pre + f; u = 0
    for x in d + x25(d):
        for i in range(8):
            q = x >> i & 1; b.append(q); u = u + 1 if q else 0
            if u == 5: b.append(0); u = 0
    b += f + [0] * 4; n, s = [], 1
    for q in b: s ^= not q; n.append(int(s))
    return n
def nrz(b, bd, n=None): t = np.arange(int(len(b) * FS / bd)); return 2.0 * np.array(b)[np.minimum((t * bd / FS).astype(int), len(b) - 1)] - 1
def gauss(x, bt, bd): s = FS * math.sqrt(math.log(2)) / (2 * math.pi * bt * bd); t = np.arange(-int(3 * s), int(3 * s) + 1); g = np.exp(-t * t / 2 / s / s); return np.convolve(x, g / g.sum(), "same")
fm = lambda f: np.exp(2j * np.pi * np.cumsum(f) / FS)
def aprs(k):
    dr = lambda s, n, e: bytes(ord(c) << 1 for c in s.ljust(6)) + bytes([0x60 | n << 1 | e]); inf = f"!4030.00N/00330.00W>prueba numero {k} con texto"
    d = dr("APRS", 0, 0) + dr("N0CALL", 9, 0) + dr("WIDE1", 1, 1) + b"\x03\xf0" + inf.encode(); b = np.array(hdlc(d, [0, 1, 1, 1, 1, 1, 1, 0] * 30)); t = np.arange(int(len(b) * FS / 1200)); v = b[np.minimum((t * 1200 / FS).astype(int), len(b) - 1)]
    f = np.where(v, 1200, 2200); a = np.sin(2 * np.pi * np.cumsum(f) / FS) * np.where((v == 1) | (k % 2 == 0), 1, 1.7); return fm(a * 2500 + r0.uniform(-500, 500)), f"N0CALL-9>APRS,WIDE1-1:{inf}".encode().hex()
def ais(k):
    d = bytes(r0.integers(0, 256, 21).tolist()); return fm(gauss(nrz(hdlc(d, [0, 1] * 12), 9600), .4, 9600) * 2400 + (25000 if k % 2 else -25000) + r0.uniform(-400, 400)), d.hex()
M = [0x96,0x83,0x3E,0x51,0xB1,0x49,0x08,0x98,0x32,0x05,0x59,0x0E,0xF9,0x44,0xC6,0x26,0x21,0x60,0xC2,0xEA,0x79,0x5D,0x6D,0xA1,0x54,0x69,0x47,0x0C,0xDC,0xE8,0x5C,0xF1,0xF7,0x76,0x82,0x7F,0x07,0x99,0xA2,0x2C,0x93,0x7C,0x30,0x63,0xF5,0x10,0x2E,0x61,0xD0,0xBC,0xB4,0xB6,0x06,0xAA,0xF4,0x23,0x78,0x6E,0x3B,0xAE,0xBF,0x7B,0x4C,0xC1]
def ccitt(d):
    c = 0xFFFF
    for x in d:
        c ^= x << 8
        for _ in range(8): c = (c << 1 ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return struct.pack("<H", c)
def rs41(k):
    b = bytearray(r0.integers(0, 256, 320).tolist()); b[:8] = bytes.fromhex("8635f44093df1a60"); la, lo, h = math.radians(40.5), math.radians(-3.25), 1000.0 * k + 500
    N = 6378137 / math.sqrt(1 - .00669437999014 * math.sin(la) ** 2); X = (N + h) * math.cos(la) * math.cos(lo); Y = (N + h) * math.cos(la) * math.sin(lo); Z = (N * (1 - .00669437999014) + h) * math.sin(la); v = [5 * math.cos(la) * math.cos(lo), 5 * math.cos(la) * math.sin(lo), 5 * math.sin(la)]
    def pon(p, t, d): b[p:p + len(d) + 4] = bytes([t, len(d)]) + d + ccitt(d)
    pon(0x39, 0x79, struct.pack("<H", k) + b"T1234567" + bytes(30)); pon(0x112, 0x7B, struct.pack("<iii3h3B", round(X * 100), round(Y * 100), round(Z * 100), *(round(q * 100) for q in v), 9, 5, 10))
    w = bytes(x ^ M[i % 64] for i, x in enumerate(b)); bits = [0, 1] * 160 + [x >> i & 1 for x in w for i in range(8)]; return fm(gauss(nrz(bits, 4800), .5, 4800) * 2400 + r0.uniform(-800, 800)), f"RS41 T1234567  40.5000 -3.2500  {h:.0f} m  +5.0 m/s  0 km/h".encode().hex()
def prueba(a):
    nom, cual, hace, snr, n = a; x, ds = [], []
    for k in range(n): o, d = hace(k); x += [np.zeros(int(r0.integers(3000, 12000)), complex), o]; ds.append(d)
    x = np.concatenate(x + [np.zeros(9000, complex)]); g = np.random.default_rng(int(snr * 7) + cual); am = 30; sg = am * 10 ** (-snr / 20) * math.sqrt(FS / 12500 / 2); x = x * am + sg * (g.normal(size=len(x)) + 1j * g.normal(size=len(x)))
    iq = np.empty(2 * len(x)); iq[::2], iq[1::2] = x.real, x.imag; o = subprocess.run([EXE, str(cual)], input=np.clip(np.round(iq + 127.4), 0, 255).astype(np.uint8).tobytes(), capture_output=True).stdout.decode().splitlines(); le = [l.split()[-1] for l in o]
    return f"{nom} SNR {snr} en 12,5 kHz: {sum(d in le for d in ds)}/{n}  falsas {sum(l not in ds for l in le)}  {bytes.fromhex(le[0]) if le and cual != 3 else le[:1]}", sum(d in le for d in ds) >= n - 1, snr
mal = 0
for t in [(n, c, h, s, 12) for n, c, h in (("APRS", 2, aprs), ("AIS ", 3, ais), ("RS41", 4, rs41)) for s in (25, 17, 12)]: txt, ok, s = prueba(t); print(txt, flush=True); mal += not ok and s >= 17
print("RESULTADO:", "MAL" if mal else "BIEN")
