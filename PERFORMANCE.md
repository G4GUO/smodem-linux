# Measured performance against the HF channel models

Second pass, 2026-12-05, after the two receive-path defects below were fixed.  Raw output:
`bench/ber-matrix-2026-12-05.txt` (five waveform families, three channels) and
`bench/bler-sweep-2026-12-05.txt` (block error rate against Eb/N0).

**Verdict: the modem is not yet usable on a two-path HF channel.**  On the F.1487 Moderate
model it now behaves like a modem (a waterfall with no floor), but on the Poor model it has a
hard error floor around 1.1e-3 for QPSK and 1.9e-1 for 64QAM that does not move between 28
and 40 dB Eb/N0.  On a flat channel it is fine.

## How it is measured

`sampletest` transmits one burst (preamble + one interleaver block), applies the channel and
AWGN to the received samples, and decodes it.  Per point: 30 trials, each with a fresh
payload, noise and fading realisation.

- `ber` — post-Viterbi bit error rate over the decoded blocks.
- `bad_blocks` — decoded blocks that still contain bit errors; `bler` — blocks the decoder
  could not decode at all.  Both are counted because the ARQ layer retransmits either.
- `raw_ber` — hard decisions before Viterbi.
- Bits per point: 184 k (QPSK medium), 553 k (64QAM medium).  A measured zero means "below
  about 1.6e-4"; it is not 1e-5 evidence.

Settings: 3 kHz, medium interleaver, K = 7, `APPDRX_EQ=2` (block MMSE, default 8-tap CIR,
time-varying interpolation) unless stated.

## Block error rate against Eb/N0 — QPSK 3/4 (WID 6)

| channel | 8 dB | 10 dB | 12 dB | 14 dB | 16 dB | 18 dB | 20 dB | 24 dB | 28 dB | 32 dB | 36 dB | 40 dB |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| AWGN | 0/30 | 0/30 | — | — | — | — | — | — | — | — | — | — |
| F.1487 Moderate | 25/30 | 12/30 | 6/30 | 2/30 | 0/30 | 0/30 | — | 0/30 | — | — | — | — |
| F.1487 Poor | 27/30 | — | 11/30 | — | 7/30 | — | 2/30 | 5/30 | 4/30 | 4/30 | 4/30 | 4/30 |

Moderate is a normal waterfall: 25 → 0 bad blocks between 8 and 16 dB.  Poor is not: it
improves to 2/30 at 20 dB and then **stops at 4/30 no matter how much SNR is added**.  The
four failures are a structural limit, not noise.  The same happens to the high-order modes:
64QAM on Poor sits at 1.9e-1 BER (28-30 of 30 blocks bad) at 20, 26 and 32 dB alike.

## Bit error rate by mode (EQ one-tap / EQ block)

### AWGN

| mode | Eb/N0 1 | 2 | 3 |
|---|---|---|---|
| WID 5 BPSK 3/4 | 0 / 0 (8 dB) | 0 / 0 (10 dB) | 0 / 0 (12 dB) |
| WID 6 QPSK 3/4 | 0 / 0 (6 dB) | 0 / 0 (8 dB) | 0 / 0 (10 dB) |
| WID 8 16QAM 3/4 | 4.9e-5 / 0 (9 dB) | 0 / 0 (11 dB) | 0 / 0 (13 dB) |
| WID 10 64QAM 3/4 | 6.6e-4 / 7.8e-4 (11 dB) | 0 / 0 (13 dB) | 0 / 0 (15 dB) |
| WID 12 256QAM 8/9 | 6.6e-2 / 5.6e-2 (15 dB) | 1.8e-3 / 1.2e-3 (17 dB) | 5.9e-5 / 7.3e-5 (19 dB) |

### F.1487 Moderate (1 ms, 0.5 Hz) and Poor (2 ms, 1 Hz)

| mode | Moderate 1 / 2 / 3 | Poor 1 / 2 / 3 |
|---|---|---|
| WID 5 | 4.6e-1 / 2.0e-1 (8 dB), 4.4e-1 / 1.5e-1 (10), 4.3e-1 / 1.4e-1 (12) | 4.8e-1 / 5.0e-2 (8), 4.8e-1 / 0 (10), 4.8e-1 / 0 (12) |
| WID 6 | 5.0e-1 / 2.2e-1 (6), 5.0e-1 / 9.7e-2 (8), 5.0e-1 / 5.5e-2 (10) | 5.0e-1 / 2.2e-1 (6), 5.0e-1 / 1.2e-1 (8), 5.0e-1 / 1.0e-1 (10) |
| WID 8 | 5.0e-1 / 3.3e-1 (9), 5.0e-1 / 2.1e-1 (11), 5.0e-1 / 1.2e-1 (13) | 5.0e-1 / 3.3e-1 (9), 5.0e-1 / 2.1e-1 (11), 5.0e-1 / 1.1e-1 (13) |
| WID 10 | 5.0e-1 / 4.2e-1 (11), 5.0e-1 / 3.0e-1 (13), 5.0e-1 / 2.4e-1 (15) | 5.0e-1 / 4.3e-1 (11), 5.0e-1 / 3.7e-1 (13), 5.0e-1 / 2.6e-1 (15) |
| WID 12 | 5.0e-1 / 5.0e-1 (15), 5.0e-1 / 4.9e-1 (17), 5.0e-1 / 4.8e-1 (19) | 5.0e-1 / 5.0e-1 (15), 5.0e-1 / 5.0e-1 (17), 5.0e-1 / 4.9e-1 (19) |

Note that these three points per mode are all *below* the SNR the standard's Poor channel
needs, which is why the sweep above matters more than this table.

## Two defects fixed in this pass

1. **Grid alignment fired on noise** (commit `f805e23`).  The alignment shifts the symbol
   grid so a leading path is causal; its acceptance test accepted almost any offset, so on a
   noisy channel it moved the grid by 1-3 symbols.  The block equaliser absorbed that in its
   CIR window; the default one-tap path did not, and lost about 10 dB (raw BER 2.4e-1 →
   1.6e-4 at 10 dB on 3 kHz BPSK 3/4).
2. **Residual phase tracking gain.**  The decision-directed tracker (default 0.1) random-
   walks on decision errors: on flat 256QAM it turned 1.8e-3 into 2.4e-2.  With gain 0 Flat
   256QAM is 1.24e-3 and the Poor-channel floor halves (4.0e-3 → 1.8e-3 at 24 dB); 0.02 is
   the default now, and it costs nothing on a flat channel.

## What the components do, measured

| experiment | result |
|---|---|
| time-varying CIR interpolation off (`APPDRX_EQTV=0`, fixed CIR per frame) | Poor, 20-28 dB: 23-25 of 30 blocks bad, BER 7e-2 — **20x worse**. The interpolation between the probes is doing most of the work. |
| DFE instead of the block solver (`APPDRX_EQ=1`) | fine on AWGN, **30/30 blocks bad** on Poor at 20-28 dB. Not usable on multipath. |
| phase tracker 0 vs 0.02 vs 0.1 on Poor (24 dB) | 7 / 5 / 6 bad blocks of 30; 4.0e-3 / 1.8e-3 / 1.3e-3 BER |
| 3-path static 4.5 ms (WID 10), CIR window 8 vs 13 vs 16 | 5.0e-1 / 7.4e-3 / 5.0e-1 — the window must match the delay spread, and too long is as bad as too short |

## Where the remaining error floor comes from

The four failing Poor realisations decode with a large but *bounded* error count, and their
number does not fall with SNR, so the residual is a channel-tracking error, not noise.  The
evidence points at two places, in this order:

1. **Within-frame channel variation.**  A frame is 2.05 s; a 1 Hz Doppler channel has a
   coherence time of a few hundred ms, so the CIR at the end of the frame is quite different
   from the probe at its start.  We interpolate between this frame's probe and the next one,
   which is the best a probe-only receiver can do — a conforming receiver has to adapt inside
   the frame from its own decisions.  The fixed-CIR experiment above shows how much of the
   performance already depends on that interpolation; the floor is what is left.
2. **Path selection when the leading path fades.**  The CIR traces across trials show the
   sync sometimes locking on the delayed path, leaving the leading path at a negative lag
   where a causal CIR cannot see it.  The alignment is supposed to prevent that, and the
   experiments above suggest it does not always succeed when the two paths are comparable and
   fading.

## Next steps

1. Attack the floor: decision-directed CIR adaptation inside the frame (the DFE's feedback
   path is the wrong tool; a per-block LS update on re-encoded symbols is the right one), and
   verify the path-selection/alignment behaviour on the failing realisations specifically
   (`SAMPLE_CHAN_SEED` pins a realisation).
2. Per-probe frequency tracking: today the only frequency estimate is from the preamble.
3. Make the CIR window follow the mode and the channel instead of a fixed 8 taps.
4. Only then: the 1e-5 campaign — enough bits per point (about 1e6) for 1e-5 confidence, all
   waveforms and both interleavers, against the standard's Table D-LXIV points.

## Where the floor comes from (measured after the first pass)

The first pass blamed within-frame fading.  That is only half of it, and not the dominant
half.  The diagnostic sequence was:

1. **The failures are channel realisations, not noise or payload.**  At 30 dB Eb/N0 with the
   Poor channel, pinning the channel seed (`SAMPLE_CHAN_SEED`) makes whole trials pass or
   fail: seed 1 gives 10/10 bad blocks, seeds 0 and 2-7 give 0/10.  A failing realisation
   fails at any SNR, which is the signature of a structural limit rather than a noise floor.
2. **The residual is present on a static channel.**  On the noiseless three-path profile at
   30 dB the EVM is a flat 17 % across the block; it is not growing with time, it is simply
   there.  On the fading channel the EVM also *grows across the block* (6 % -> 16 %,
   8 % -> 28 %), which is the within-frame component on top.
3. **A delay sweep on a static two-path channel at 40 dB isolates the cause.**  Forcing the
   second path's delay (`SAMPLE_DELAY_MS`) and the Doppler (`SAMPLE_DOPPLER_HZ`):

   | second path delay | EVM | recovered CIR (taps 0..7) |
   |---|---|---|
   | 4.0 symbols (integer) | 5.0 % | 14402, 328, 0, -330, 14363, 279, 0, 0 |
   | 4.8 symbols | 8.0 % | 13247, 0, 417, -1144, 3502, 12248, -1881, 652 |
   | 6.0 symbols (integer) | 7.0 % | two paths, wider spread |
   | 8.0 symbols | 72 % | at the 8-tap window edge |

   Even the integer delay leaves 5 % EVM: the probe residual is 3.7 % of the tap amplitude
   (sigma = 536 against h0 = 14402), so the T-spaced model does not fit the received probe
   to better than about -26 dB.  A fractional delay adds 3 percentage points on top because
   the ideal fractional-delay response is an infinite sinc and the 8-tap window truncates it.

**Consequence: a fractionally spaced representation is needed.**  The receiver interpolates
to one sample per symbol before equalising (`sym_at_d`); at that point a fractional path
delay and a fractional sampling instant are both modelled by truncated sinc taps, and the
residue sets an EVM floor around 5 %.  QPSK tolerates that; 16/64/256QAM do not, which is
exactly the pattern in the tables above (QPSK reaches the Moderate-channel waterfall, 64QAM
sits at 1.9e-1 for every SNR).  Per-frame CIR tracking, which was the planned next step,
cannot remove a bias of this size.

Two further defects were found while isolating this:

- **The preamble read is fragile under a 4.5 ms spread.**  With the three-path profile and
  the second path moved to 1.667 ms, sync still locks (0.60) but `read_preamble` fails
  outright and the burst is lost, at 30 dB, with no noise.  A 110D receiver has to read the
  preamble under the standard's static profiles.
- **The path at the window edge is catastrophic** (8 symbols with L = 8: 72 % EVM).  The
  window must be chosen from the delay spread, and it must have margin beyond it.

## Revised next step

1. Move the equaliser to **fractionally spaced (T/2) operation**: keep two samples per symbol
   through the equaliser and derive the CIR at that rate, so fractional delays and the
   sampling instant are represented without sinc truncation.  This is the change that can
   move the high-order modes off the floor; nothing upstream of it will.
2. Make the preamble read robust to the static profiles (multi-path over 4.5 ms).
3. Then in-frame CIR tracking and per-probe frequency tracking, which address the *fading*
   component that remains (the growing EVM within a block).
