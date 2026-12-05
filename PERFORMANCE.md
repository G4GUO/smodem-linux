# Measured performance against the HF channel models

Baseline measurement taken 2026-12-05, at the point where the equaliser and the receive
path were first exercised against simulated HF channels.  It is a starting line, not a
passing result: on the two-path models the modem is two to four orders of magnitude short
of the standard's 1e-5 target.

Raw output for every point is in `bench/ber-matrix-2026-12-05.txt`.

## How it was measured

`sampletest` transmits one burst (preamble + one interleaver block), applies the channel and
AWGN to the received samples, and decodes the burst; 10 trials per point, each with a fresh
payload, noise and fading realisation.  Post-FEC BER is over the block; `raw_ber` is the
hard-decision rate before the Viterbi decoder; `bler` counts trials that failed to decode at
all.  Bits behind each point: 30 k (WID 5), 61 k (WID 6), 123 k (WID 8), 184 k (WID 10),
410 k (WID 12) — so a measured zero means "below about 3e-5" for the small blocks, not 1e-5
confidence.

| setting | value |
|---|---|
| bandwidth / interleaver / K | 3 kHz, medium (16-frame blocks), K = 7 |
| channels | `awgn`; F.1487 mid-latitude `moderate` (1 ms, 0.5 Hz) and `poor` (2 ms, 1 Hz); D-LXV `static3b` (3 paths, 0/2/4.5 ms) |
| equaliser | `APPDRX_EQ=0` (one tap, the default) and `APPDRX_EQ=2` (block MMSE, default 8-tap CIR) |
| command | `APPDRX_EQ=<eq> SAMPLE_CHAN=<chan> SAMPLE_EBN0=<db> SAMPLE_TRIALS=10 SAMPLE_ILEN=2 SAMPLE_CK=0 ./obj/sampletest 0 <wn>` |

## Results

Post-FEC BER; the two numbers are **EQ off / EQ block**.

### AWGN (back to back)

| mode | rate | Eb/N0 1 | 2 | 3 |
|---|---|---|---|---|
| WID 5 BPSK | 3/4 | 0 / 0 (8 dB) | 0 / 0 (10 dB) | 0 / 0 (12 dB) |
| WID 6 QPSK | 3/4 | 0 / 0 (6 dB) | 0 / 0 (8 dB) | 0 / 0 (10 dB) |
| WID 8 16QAM | 3/4 | 4.9e-5 / 0 (9 dB) | 0 / 0 (11 dB) | 0 / 0 (13 dB) |
| WID 10 64QAM | 3/4 | 6.6e-4 / 4.9e-3 (11 dB) | 0 / 0 (13 dB) | 0 / 0 (15 dB) |
| WID 12 256QAM | 8/9 | 6.6e-2 / 2.1e-1 (15 dB) | 1.8e-3 / 2.4e-2 (17 dB) | 5.9e-5 / 1.0e-3 (19 dB) |

The modulation/coding ladder behaves as its code rates imply, with one exception: **the block
equaliser makes 256QAM worse on a clean channel** (2.4e-2 against 1.8e-3 at 17 dB).  Turning
the equaliser on cannot help a static flat channel, and here it harms, so something in it is
not neutral in the flat case.

### F.1487 Moderate (1 ms, 0.5 Hz)

| mode | Eb/N0 1 | 2 | 3 |
|---|---|---|---|
| WID 5 | 4.6e-1 / 2.0e-1 (8 dB) | 4.4e-1 / 1.5e-1 (10 dB) | 4.3e-1 / 1.4e-1 (12 dB) |
| WID 6 | 5.0e-1 / 2.3e-1 (6 dB) | 5.0e-1 / 1.0e-1 (8 dB) | 5.0e-1 / 6.0e-2 (10 dB) |
| WID 8 | 5.0e-1 / 3.4e-1 (9 dB) | 5.0e-1 / 2.1e-1 (11 dB) | 5.0e-1 / 1.2e-1 (13 dB) |
| WID 10 | 5.0e-1 / 4.3e-1 (11 dB) | 5.0e-1 / 3.3e-1 (13 dB) | 5.0e-1 / 2.6e-1 (15 dB) |
| WID 12 | 5.0e-1 / 5.0e-1 (15 dB) | 5.0e-1 / 4.9e-1 (17 dB) | 5.0e-1 / 4.9e-1 (19 dB) |

### F.1487 Poor (2 ms, 1 Hz)

| mode | Eb/N0 1 | 2 | 3 |
|---|---|---|---|
| WID 5 | 4.8e-1 / 5.2e-2 (8 dB) | 4.8e-1 / 9.8e-4 (10 dB) | 4.8e-1 / 0 (12 dB) |
| WID 6 | 5.0e-1 / 2.5e-1 (6 dB) | 5.0e-1 / 1.2e-1 (8 dB) | 5.0e-1 / 1.0e-1 (10 dB) |
| WID 8 | 5.0e-1 / 3.4e-1 (9 dB) | 5.0e-1 / 2.1e-1 (11 dB) | 5.0e-1 / 1.2e-1 (13 dB) |
| WID 10 | 5.0e-1 / 4.4e-1 (11 dB) | 5.0e-1 / 3.8e-1 (13 dB) | 5.0e-1 / 2.8e-1 (15 dB) |
| WID 12 | 5.0e-1 / 5.0e-1 (15 dB) | 5.0e-1 / 5.0e-1 (17 dB) | 5.0e-1 / 5.0e-1 (19 dB) |

The one-tap default is useless on any two-path channel (BER ~0.5, i.e. the decoder produces
essentially random bits).  The block equaliser is the only path that works at all, and it is
still at 1e-1 to 1e-3 when the standard asks for 1e-5 — at 8 to 13 dB more Eb/N0 than the
AWGN knee.

### Table D-LXV static, 3 paths (0 / 2 / 4.5 ms)

| mode | CIR window | Eb/N0 | BER |
|---|---|---|---|
| WID 10 64QAM | default (8 taps, 3.3 ms) | 30 dB | 5.0e-1 — the 4.5 ms path is outside the window |
| WID 10 64QAM | `APPDRX_EQL=13` | 30 dB | 3.4e-3 |
| WID 2 BPSK | default (8 taps) | 6 dB | 3.0e-3, 3 of 10 bursts lost |
| WID 2 BPSK | `APPDRX_EQL=13` | 6 dB | 1.5e-3, 3 of 10 bursts lost |

Verified independently that the CIR estimator itself is correct here: on this noiseless
three-path channel it recovers taps of equal amplitude (10942, 9827, 9885) at the right lags
once the window covers 4.5 ms.  A longer window is not simply better: `APPDRX_EQL=16`
collapses the decode (BER 0.5), so the window length has to be matched to the delay spread
rather than maximised.

## What this says

1. **The receive path had a real defect that only shows under noise.**  The grid alignment
   shifted the symbol grid by one to three symbols whenever the channel was noisy, because
   its acceptance threshold was effectively "not the best fit".  Fixed in this session; the
   default path went from 2.4e-1 to 1.6e-4 raw BER at 10 dB.  Every earlier "0 errors" run
   was noiseless or high-SNR, which is why it never appeared.
2. **The default path is not an equaliser.**  With one tap, any multipath is a total loss.
   The equaliser has to be the default for any channel that is not flat.
3. **The block equaliser is not yet a working HF equaliser.**  It is 20-40 dB short of the
   requirement on the two-path models, it degrades 256QAM on a clean channel, and its
   behaviour is not monotonic in delay spread — BPSK does *better* on the 2 ms Poor channel
   than on the 1 ms Moderate one, which points at the CIR/timing handling of fractional
   delays rather than at noise.
4. **The CIR window must follow the channel.**  A fixed 8-tap window cannot carry the 4.5 ms
   static profiles; a 16-tap window overfits a 32-symbol probe.  This needs a rule (window
   from the delay spread, probably from the profile's expected spread or from a fit-quality
   test), not a manual override.

## Next steps

1. Find why the equaliser degrades a flat channel (item 3): it must be neutral there.  The
   CIR estimate, the decision-directed pass or the LLR weighting are the candidates; the
   `APPDRX_ERRSTAT` EVM per block eighth and `APPDRX_EQIT=0` separate them.
2. Make the block equaliser the default for degraded channels, and size its CIR window from
   the mode and the channel (the standard's expected spreads), with the fit residual as a
   sanity check.
3. Add the per-probe frequency and symbol-slip tracking the equaliser needs on a fading
   channel; today the only frequency estimate is the one made on the preamble.
4. Re-run this matrix with enough bits per point for 1e-5 confidence (about 1e6 bits, i.e.
   100+ trials for the small blocks) once steps 1-3 are done, and add the remaining
   waveforms and interleavers.
