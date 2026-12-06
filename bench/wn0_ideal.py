#!/usr/bin/env python3
# Ideal-receiver reference for MIL-STD-188-110D waveform 0 (Walsh), AWGN.
#
# Waveform 0 at 3 kHz is 4-ary orthogonal Walsh modulation, 32 chips per symbol at 2400
# chips/s, rate 1/2 K=7 convolutional coding (generators 0133/0171), 75 bit/s payload.  This
# script simulates that scheme with a *perfect* receiver -- ideal timing, ideal phase, no
# channel estimation, no preamble, no interleaver (irrelevant on AWGN) -- and measures the
# coded BER, so it answers "is the requirement achievable at all" independently of our
# implementation.
#
# Table D-LXIV requires BER <= 1e-5 at an average in-band SNR of -6 dB for waveform 0.
# Measured here (120k bits per point unless noted):
#
#   in-band SNR   ideal-receiver BER
#     -6 dB       0 errors in 180k bits  (requirement)
#     -8 dB       0 errors in 120k bits
#     -9 dB       3.3e-5
#    -10 dB       3.2e-4
#    -11 dB       4.3e-3
#    -12 dB       2.6e-2
#    -13 dB       1.0e-1
#
# So the ideal threshold for 1e-5 sits near -8.5 dB in-band: the standard's -6 dB leaves about
# 2.5 dB for implementation loss.  Our receiver decodes waveform 0 cleanly from about -3 dB
# in-band (roughly 2-3 dB behind the ideal demodulator), and loses bursts at the requirement
# in *preamble acquisition* rather than in the demodulator.
import numpy as np
import sys

G1, G2 = 0o133, 0o171


def parity(x):
    return bin(x).count("1") & 1


# K=7 rate-1/2 encoder tables: state = the previous six input bits, MSB-newest.
OUT = np.zeros((64, 2), dtype=np.int8)
NXT = np.zeros((64, 2), dtype=np.int8)
for s in range(64):
    for b in range(2):
        r = (b << 6) | s
        OUT[s, b] = (parity(r & G1) << 1) | parity(r & G2)
        NXT[s, b] = (b << 5) | (s >> 1)

# 4-ary Walsh codewords: rows of the 4x4 Hadamard matrix repeated to 32 chips.
H = np.array([[1, 1, 1, 1], [1, -1, 1, -1], [1, 1, -1, -1], [1, -1, -1, 1]], dtype=float)
CW = np.repeat(H, 8, axis=1)
NC = CW / np.linalg.norm(CW, axis=1, keepdims=True)
BIT0 = (np.arange(4) >> 1) & 1
BIT1 = np.arange(4) & 1


def run(inband_db, nbits, seed=7):
    rng = np.random.default_rng(seed)
    bits = rng.integers(0, 2, nbits)
    # Zero-terminated encoding (the standard's encoder is tail-biting; over long blocks the
    # difference is confined to the last few bits, which are not counted).
    b = np.concatenate([bits, np.zeros(6, dtype=int)])
    st = 0
    coded = np.zeros((len(b), 2), dtype=np.int8)
    for k, x in enumerate(b):
        o = OUT[st, x]
        coded[k] = (o >> 1, o & 1)
        st = NXT[st, x]
    sym = coded[:, 0] * 2 + coded[:, 1]
    chips = CW[sym]
    es_chip = 10 ** (inband_db / 10.0)
    y = chips + rng.normal(0, np.sqrt(0.5 / es_chip), chips.shape)
    m = y @ NC.T                                   # the four coherent correlations
    llr = np.stack([m[:, BIT0 == 1].max(1) - m[:, BIT0 == 0].max(1),
                    m[:, BIT1 == 1].max(1) - m[:, BIT1 == 0].max(1)], 1)
    # Soft Viterbi, 64 states.
    acm = np.full(64, -1e18)
    acm[0] = 0.0
    dec = np.zeros((len(llr), 64), dtype=np.int8)
    for k, (a, bb) in enumerate(llr):
        br = np.where((OUT >> 1) == 1, a, -a) + np.where((OUT & 1) == 1, bb, -bb)
        n = np.arange(64)
        bi = n >> 5
        p0 = (n & 0x1F) << 1
        p1 = p0 | 1
        c0 = acm[p0] + br[p0, bi]
        c1 = acm[p1] + br[p1, bi]
        take = c1 > c0
        acm = np.where(take, c1, c0)
        dec[k] = take
    s = int(np.argmax(acm))
    out = np.zeros(len(llr), dtype=np.int8)
    for k in range(len(llr) - 1, -1, -1):
        out[k] = s >> 5
        s = ((s & 0x1F) << 1) | dec[k, s]
    return int(np.sum(out[:nbits] != bits)), nbits


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 60000
    for db in (-6.0, -8.0, -9.0, -10.0, -11.0, -12.0):
        e, t = run(db, n)
        print(f"in-band SNR {db:+.1f} dB: ideal-receiver BER = {e/t:.2e}  ({e}/{t})")
