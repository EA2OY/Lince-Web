# Hace tramas LoRa (modulador aparte, escrito desde gr-lora_sdr), las ensucia y mira cuantas lee test_lora. Uso: test_lora.py test_lora.exe
import subprocess, sys
import numpy as np
from concurrent.futures import ThreadPoolExecutor
EXE = str(__import__("pathlib").Path(sys.argv[1]).resolve())
def crc(d):
    c = 0
    for x in d[:-2]:
        c ^= x << 8
        for _ in range(8): c = ((c << 1) ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return c ^ d[-1] ^ d[-2] << 8
def simbolos(d, sf, cr, ldro):
    w, s = [], 0xFF
    for _ in d: w.append(s); s = (s << 1 | (s >> 7 ^ s >> 5 ^ s >> 4 ^ s >> 3) & 1) & 255
    nib = []
    for x, y in zip(d, w): nib += [(x ^ y) & 15, (x ^ y) >> 4]
    k = crc(d); nib += [k & 15, k >> 4 & 15, k >> 8 & 15, k >> 12]
    b = lambda v: [int(c) for c in format(v, "04b")]          # el de mas peso primero
    h0, h1, h2 = len(d) >> 4, len(d) & 15, cr << 1 | 1; A, B, C = b(h0), b(h1), b(h2)
    c4 = A[0] ^ A[1] ^ A[2] ^ A[3]; c3 = A[0] ^ B[0] ^ B[1] ^ B[2] ^ C[3]; c2 = A[1] ^ B[0] ^ B[3] ^ C[0] ^ C[2]; c1 = A[2] ^ B[1] ^ B[3] ^ C[1] ^ C[2] ^ C[3]; c0 = A[3] ^ B[2] ^ C[0] ^ C[1] ^ C[2] ^ C[3]
    nib = [h0, h1, h2, c4, c3 << 3 | c2 << 2 | c1 << 1 | c0] + nib; out = []; i = 0
    while i < len(nib):
        prim = i == 0; c = 4 if prim else cr; red = prim or ldro; n = sf - 2 if red else sf; L = 4 + c; cw = []
        for v in (nib[i:i + n] + [0] * n)[:n]:
            m, j, k2, l = b(v); q = [l, k2, j, m] + ([l ^ k2 ^ j ^ m] if c == 1 else [l ^ k2 ^ j, k2 ^ j ^ m, l ^ k2 ^ m, l ^ j ^ m][:c]); cw.append(q)
        i += n
        for a in range(L):
            z = [cw[(a - j - 1) % n][a] for j in range(n)]
            if red: z += [sum(z) % 2, 0]
            v = int("".join(map(str, z)), 2); g = v
            for j in range(1, sf): g ^= v >> j
            out.append((g + 1) % (1 << sf))
    return out
def onda(sim, sf, bw, sync, fs, cfo, ppm, pre=8, t0=0.0):
    N = 1 << sf; bwt = bw * (1 + ppm * 1e-6); T = N / bwt; tr = [(s, 0) for s in [0] * pre + [(sync >> 4) * 8, (sync & 15) * 8]] + [(0, 1), (0, 1), (0, 2)] + [(s, 0) for s in sim]
    dur = sum(T / 4 if q == 2 else T for _, q in tr); n = int((dur + t0) * fs) + 1; t = np.arange(n) / fs - t0; x = np.zeros(n, complex); ini = 0.0; fase = 0.0
    for s, q in tr:
        D = T / 4 if q == 2 else T; m = (t >= ini) & (t < ini + D); u = (t[m] - ini) * bwt                    # u en chips
        f = lambda u: (u * u / (2 * N) + (s / N - .5) * u - np.maximum(0, u - (N - s))) if q == 0 else -(u * u / (2 * N) - .5 * u)
        x[m] = np.exp(2j * np.pi * (f(u) + fase)); fase += float(f(np.array([D * bwt]))[0]) % 1; ini += D
    return x * np.exp(2j * np.pi * cfo * t)
def prueba(nom, fs, bw, sf, cr, sync, rf, snr, n=12, largo=40, ppm=8, pre=8, sem=1):
    r = np.random.default_rng(sem); ldro = (1 << sf) / bw >= .016; z, ds = [], []
    for _ in range(n):
        d = list(map(int, r.integers(0, 256, largo))); e = r.uniform(-ppm, ppm); ds.append(bytes(d).hex())
        z += [np.zeros(int(r.integers(2000, 9000)), complex), onda(simbolos(d, sf, cr, ldro), sf, bw, sync, fs, e * 1e-6 * rf, e, pre, r.uniform(0, 1) / fs)]
    z.append(np.zeros(int(fs * (1 << sf) / bw * 4), complex)); x = np.concatenate(z); am = 12.0; sg = am * 10 ** (-snr / 20) * np.sqrt(fs / bw / 2)      # snr en el ancho de LoRa
    if sg > 30: am, sg = am * 30 / sg, 30
    x = x * am + sg * (r.normal(size=len(x)) + 1j * r.normal(size=len(x))); iq = np.empty(2 * len(x)); iq[::2], iq[1::2] = x.real, x.imag
    o = subprocess.run([EXE, str(fs), str(bw), str(sf), hex(sync), str(int(rf))], input=np.clip(np.round(iq + 127.4), 0, 255).astype(np.uint8).tobytes(), capture_output=True).stdout.decode().splitlines()
    le = [l.split()[-1] for l in o if l.startswith("MSG")]; ok = sum(d in le for d in ds); return f"{nom:24} SNR {snr:6.1f}  {ok}/{n}  falsas {sum(l not in ds for l in le)}  {o[-1] if o else '?'}  {next((l[:42] for l in o if l.startswith('MSG')), '')}", ok, n, snr
L = (("LongFast 250k SF11", 300000, 250000, 11, 1, 0x2B, 869.525e6, -17.5, 16), ("MeshCore 62k5 SF8 CR8", 300000, 62500, 8, 4, 0x12, 869.618e6, -10, 16), ("LoRa APRS 125k SF12", 300000, 125000, 12, 1, 0x12, 433.775e6, -20, 8), ("MediumFast 250k SF9", 300000, 250000, 9, 1, 0x2B, 869.525e6, -12.5, 16), ("ShortFast 250k SF7", 300000, 250000, 7, 1, 0x2B, 869.525e6, -7.5, 16), ("LongSlow 125k SF12 CR8", 300000, 125000, 12, 4, 0x2B, 869.525e6, -20, 16), ("LongMod 125k SF11 CR8", 300000, 125000, 11, 4, 0x2B, 869.525e6, -17.5, 16))
tr = [(nom, fs, bw, sf, cr, sy, rf, m + d, 6 if sf == 12 else 12, 40, 8, pr) for nom, fs, bw, sf, cr, sy, rf, m, pr in L for d in (30, 4, 1)]
mal = 0
with ThreadPoolExecutor(8) as ex:
    for (txt, ok, n, s), a in zip(ex.map(lambda a: prueba(*a), tr), tr):
        print(txt, flush=True); d = s - next(l[7] for l in L if l[0] == a[0]); mal += ok < n - 1 if d >= 4 else 0
print("RESULTADO:", "MAL" if mal else "BIEN")
