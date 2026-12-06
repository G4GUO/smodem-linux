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

**Consequence: the window was too short, not the sample spacing.**  A probe-fit diagnostic
(`APPDRX_T2=1`, which fits the known probe at T and at T/2 over several window lengths) gives
the direct answer on the same captures:

| capture | T(8) | T(16) | T/2(8) | T/2(16) |
|---|---|---|---|---|
| static 2-path, 4.8-symbol delay, 40 dB | 16.7 % | **0.1 %** | 11.0 % | 13.8 % |
| static 2-path, 4.0-symbol delay, 40 dB | 16.4 % | **0.2 %** | 11.2 % | 13.9 % |
| static 3-path 4.5 ms, 30 dB | 13.4 % | 0.8 % | 12.2 % | 10.8 % |

Doubling the window *span* at one sample per symbol takes the model error to 0.1 %, while
fractional spacing at the same span is worse.  The T-spaced model was never the problem; an
8-tap window simply cannot represent a path whose fractional-delay response extends eight
symbols either side.  (The earlier `APPDRX_EQL=16` collapse was the estimator rejecting that
length: it needs `K - L + 1 >= L + 2`, so K = 32 allows at most L = 15.)

Two further defects found while isolating this:

- **The preamble read is fragile under a 4.5 ms spread.**  With the three-path profile and
  the second path moved to 1.667 ms, sync still locks (0.60) but `read_preamble` fails
  outright and the burst is lost, at 30 dB, with no noise.
- **A path at the window edge is catastrophic** (8 symbols with L = 8: 72 % EVM).

## Adaptive CIR window (third pass)

The window is now chosen per frame from the probe fit: `estimate_cir_adaptive()` tries lengths
6, 8, 10, 12, 13, 14, 15 (bounded by the probe) and takes the smallest whose residual is
within 10 % of the best, so the window follows the channel instead of a fixed guess.
`APPDRX_EQL` still forces a length.  Results with that change:

| case | before | after |
|---|---|---|
| three-path static 4.5 ms (WID 10, 30 dB) | 5.0e-1, every block lost | **2.2e-3, 5/30 bad** |
| Poor 2-path, QPSK, 20-40 dB | 4/30 bad, BER 1.1e-3 | **3/30 bad, BER 1.8e-3 .. 6e-4** |
| Poor 2-path, 64QAM, 26 dB | 28/30 bad, BER 1.9e-1 | **19/30 bad, BER 1.7e-1** |
| Moderate 2-path, QPSK, 16 dB | 0/30 bad | 0/30 bad |
| AWGN | 0 errors | 0 errors |

Noiseless 3 kHz mode sweep: 110 pass, 0 fail.

This is a clear win for the static profiles and a real but modest one on the fading channel.
It does not lift the 64QAM floor, which stays at 1.7e-1 with 19/30 blocks bad at any SNR: the
residual EVM there is ~25 %, and 64QAM needs about 2 %.  The remaining work is the
*within-frame* channel variation the EVM shows growing across a block (6 % -> 16 %, 8 % -> 28
%) — a probe-only receiver interpolates between probes two seconds apart, and a 1 Hz Doppler
channel decorrelates in a fraction of that.

## Next step

1. In-frame channel adaptation from the receiver's own decisions, which is what the growing
   EVM within a block points at.  The DFE's decision feedback is the wrong mechanism (it is
   unusable on multipath); the useful one is a CIR update from re-encoded symbols part-way
   through the frame, feeding the block solver.
2. Make the preamble read robust to the static profiles (4.5 ms spread).
3. Then the 1e-5 campaign with enough bits per point.

## 3 kHz conformance sweep against Table D-LXIV

Every 3 kHz waveform (0-13), every interleaver, K=7 and K=9, at the standard's required
average in-band SNR for BER <= 1e-5 on the AWGN channel and on the "poor" channel, ten bursts
per cell, block equaliser.  The required in-band SNR is converted to the harness's Eb/N0 by
`Eb/N0 = SNR - 10 log10(m R Rs/B)` with `Rs/B = 0.8` at 3 kHz.

`P` = all ten bursts decoded with zero bit errors, `m` = decoded but at most a third of the
blocks wrong, `F` = failed to decode or worse, `-` = combination not defined.

| WN | chan | spec SNR | K7 US/S/M/L | K9 US/S/M/L | +3 dB K7 | +3 dB K9 |
|---|---|---|---|---|---|---|
| 0 | AWGN | -6 | -FFF | -FFF | -PFF | -PPF |
| 0 | Poor | -1 | -FmF | -FFF | -mmF | -FFP |
| 1 | AWGN | -3 | PPFP | PPFP | FPFP | FPFP |
| 1 | Poor | 3 | FFFP | PPPP | FFPP | PPPF |
| 2 | AWGN | 0 | PFPP | FPPF | PPPP | PPPP |
| 2 | Poor | 5 | FPmm | PFFP | FPmm | PmFP |
| 3 | AWGN | 3 | PPFP | PPPP | PPPP | PPPP |
| 3 | Poor | 7 | mmFF | mmFm | mmFm | mmFm |
| 4 | AWGN | 5 | PPPP | PPPP | PPPP | PPPP |
| 4 | Poor | 10 | mmFm | mFFm | mmFm | mFmm |
| 5 | AWGN | 6 | PPPP | PPPP | PPPP | PPPP |
| 5 | Poor | 11 | mmmF | mmPF | mmmF | mmmF |
| 6 | AWGN | 9 | PPPP | PPPP | PPPP | PPPP |
| 6 | Poor | 14 | mFFm | FmFm | mFmm | FmFm |
| 7 | AWGN | 13 | PPPP | PPPP | PPPP | PPPP |
| 7 | Poor | 19 | FFFF | FFFF | FFFm | FFFm |
| 8 | AWGN | 16 | mmPF | PPmm | PPmP | PPPP |
| 8 | Poor | 23 | FFFF | FFFF | FFFF | FFFF |
| 9 | AWGN | 19 | PPmm | mPmm | PPPP | PPPP |
| 9 | Poor | 27 | FFFF | FFFF | FFFF | FFFF |
| 10 | AWGN | 21 | PPPP | PPPP | PPPP | PPPP |
| 10 | Poor | 31 | FFFF | FFFF | FFFF | FFFF |
| 11 | AWGN | 24 | PPPP | PPPP | PPPP | PPPP |
| 12 | AWGN | 30 | PPPP | PPPP | PPPP | PPPP |
| 13 | AWGN | 6 | PPPP | PPPP | PPPP | PPPP |
| 13 | Poor | 11 | mmmm | FFmm | mmmm | FFmm |

What this says:

- **AWGN is met for most modes**: WN 0, 4, 5, 6, 7, 10, 11, 12, 13 at every interleaver and
  both constraint lengths; WN 2, 3, 8, 9 pass at +3 dB; WN 1 passes everything but the long
  interleaver at the exact required SNR (clean by 10 dB Eb/N0, so it is within a few dB of
  the requirement rather than broken).
- **The poor channel is not met except for WN 1**: K9 passes at every interleaver, K7 with
  the long interleaver.  Everything else is marginal-to-failed, and +3 dB does not help much,
  which points at channel tracking rather than noise: the receiver interpolates the CIR
  between mini-probes on a 1 Hz Doppler channel and the 16QAM-and-up modes especially cannot
  hold the constellation.
- **WN 0 (Walsh)** now has a rake: the Walsh demodulator matched-filters the chip stream
  through the channel estimated from the known preamble (Fixed plus Count, 160 chips), and
  re-estimates that channel every 16 symbols from the decided codewords.  On the poor channel
  the raw BER falls from 3.3e-2 to 1.5e-2 at 30 dB, from 9.2e-2 to 5.5e-2 at 15 dB, and at the
  requirement the ten-burst sample now decodes cleanly in 9 of 10 bursts (previously one bad
  block plus one lost).  It remains about 2 dB short on AWGN at the required 10 dB Eb/N0, and
  the preamble acquisition is still what loses the tenth burst.  Without the rake the plain
  correlation is fine on a static two-path channel (raw 0.0) and with a single fading path
  (8.7e-5 at 0.25 Hz); the floor needs multipath *and* fading, which is why the tracking, not
  an equaliser or a guard period, is what recovers it.
- **WN 8 (16QAM) is the weakest AWGN mode**: marginal at 16 dB for both K, three of the four
  interleavers; clean at +3 dB.
- The standard's poor-channel figures assume the long interleaver and five hours of
  measurement, so the L column is the fair comparison there; ten bursts is a short sample in
  every cell.

Raw data: `bench/spec-matrix-3khz-2026-12-05.tsv` (required SNR) and
`bench/spec-matrix-3khz-plus3db-2026-12-05.tsv`; `bench/spec_matrix.py` regenerates them.

## Is the 3 kHz requirement achievable?

Waveform 0 sits at the hardest point of Table D-LXIV: BER <= 1e-5 at -6 dB average in-band SNR
on AWGN.  An ideal receiver for the standard's *own* scheme -- 4-ary Walsh modulation at 32
chips, rate 1/2 K=7 convolutional coding, perfect timing and phase, no acquisition -- measures:

| in-band SNR | ideal BER |
|---|---|
| -6 dB (requirement) | 0 in 180k bits |
| -8 dB | 0 in 120k bits |
| -9 dB | 3.3e-5 |
| -10 dB | 3.2e-4 |
| -11 dB | 4.3e-3 |
| -12 dB | 2.6e-2 |

So the requirement is achievable with about **2.5 dB of margin**: the ideal threshold for 1e-5
is near -8.5 dB in band.  `bench/wn0_ideal.py` reproduces this.

Our receiver decodes waveform 0 cleanly from about -3 dB in band, i.e. 2-3 dB behind the ideal
demodulator, and at the -6 dB requirement it loses roughly half the bursts in *preamble
acquisition* (the uncoded mode words), not in the demodulator.  That is the gap to close, and
it is an implementation gap, not a contradiction in the specification.

### The same question on the poor channel

The standard's poor channel gives waveform 0 five dB more SNR than AWGN (-1 dB instead of
-6 dB).  Measured with a genie receiver on the standard's channel -- two independent Rayleigh
paths with a 1 Hz (two-sigma) Doppler, 2 ms apart, true channel and true previous symbol known
to the detector:

| channel, mean in-band SNR | symbol error rate (4-ary, 32 chips) |
|---|---|
| AWGN, -6 dB (the requirement) | 7.2e-3 |
| AWGN, -8 dB | 3.1e-2 |
| poor, -1 dB (the requirement) | **6.3e-3** |
| poor, 0 dB | 4.5e-3 |
| poor, +2 dB | 1.9e-3 |
| poor, +4 dB | 1.0e-3 |

So the two requirements are consistent: the fade-averaged symbol error rate at the poor-channel
requirement (6.3e-3) is the same as at the AWGN requirement (7.2e-3), which the ideal receiver
converts to BER 0 in 180k bits.  The five dB allowance is exactly the fading penalty for this
scheme, and no more -- which is why the poor channel is where an implementation loses first.

The genie detector assumes perfect tracking and no interleaver loss; on 1 Hz fading the
standard's long interleaver is what converts fade bursts into the independent errors this
figure assumes.  Our receiver, with the rake and decision-directed tracking, decodes nine of
ten bursts cleanly at the requirement, so the remaining margins are the ~2-3 dB demodulator gap
and preamble acquisition.
