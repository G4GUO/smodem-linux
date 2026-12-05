# How the receiver equalises an HF channel

This describes the equaliser in `smodem/appd_rx.cpp` as it exists today: what it models, how
the channel estimate is made, the three paths that can use it, and what is not yet there.
It is a description of the code, not of the standard.

## 1. The model

Everything after the receive front end works at one sample per symbol (`sym_at_d()` in
`appd_rx.cpp` interpolates the wanted instant from the `sps`-spaced stream).  The equaliser
therefore models a **symbol-spaced (T-spaced) baseband channel**:

    y[n] = sum(l = 0..L-1) h[l] * s[n-l] + w[n]

`h[]` is the complex impulse response (CIR) including the transmit RRC, the channel and the
receive RRC.  Its length `L` comes from `eq_cir_len(bw)`:

    L = ceil(2 ms * symbol_rate) + 2, clamped to [8, 20]

2 ms is the F.1487 mid-latitude-disturbed delay spread plus a couple of symbols for the
pulse tail.  Wider windows fit more noise than channel; 3 kHz measured about twice the bit
errors at L = 12 than at L = 8.  The 4.5 ms Table D-LXV static profiles need a longer window,
which `APPDRX_EQL` can force.

Nothing in the model is time-invariant: `h[]` is re-estimated at every mini-probe, i.e. once
per data frame, and can be interpolated across the data between the probes (section 3c).

## 2. The channel estimate

The mini-probe is a known sequence of `K` symbols that precedes every data frame
(`create_mini_probe()`).  For each frame, `eq_est_cir()` solves the least-squares problem

    minimise sum(n = L-1 .. K-1) | y[n] - sum(l) h[l] p[n-l] |^2

over the `K` probe samples, using the known probe symbols `p[]`.  Samples `n < L-1` are
skipped because they carry the tail of the previous data block.  The normal equations are
assembled densely, loaded slightly on the diagonal, and solved by Gaussian elimination.  The
residual gives the noise variance `sig2`, which every later step uses.

Two refinements follow:

- `eq_threshold_cir()` zeroes taps whose magnitude is below `APPDRX_EQTH` (default 2.5) times
  the standard error of the estimate.  A near-zero tap inverted by an equaliser only amplifies
  noise.
- At burst start only, the same estimator is used to check that the sync grid is causal: if
  the leading path sits at a negative lag the response cannot be fitted, and the grid is
  shifted by the first offset that fits (`bestd -= k_align`).  Without this a two-path
  channel whose strongest path is the delayed one fails to decode.

## 3. The three paths

Which one runs is selected by `APPDRX_EQ`: `0` off (the default), `1` DFE, `2` block.

### a. One tap, no equalisation (default)

The probe also gives a complex gain directly:

    g = sum(i) y[i] * conj(p[i]) / sum(i) |p[i]|^2

and each data symbol is corrected by `z = y * conj(g) / |g|^2`.  This is a zero-forcing
one-tap equaliser: it removes the channel's amplitude and phase but **not its ISI**.  On a
flat, static channel that is all that is needed, which is why it is the default and why the
bench results quote zero errors.  On a two-path channel it is not an equaliser at all.

### b. Decision-feedback equaliser (`APPDRX_EQ=1`)

`eq_dfe_design()` designs, from `(h, sig2)`, a finite MMSE feedforward filter `w` of
`Nf = L + 8` taps and a feedback filter `bb` of `Nb = L - 1` taps:

    z[u] = sum(j) conj(w[j]) r[u-j] - sum(k) conj(bb[k]) d[u-1-k]

`w` is the MMSE linear equaliser for the current symbol, `R_rr + sig2 I`, normalised so the
wanted symbol arrives with unit gain and zero phase.  The feedback taps are the post-cursor
taps of the `w * h` cascade, so the cancellation of the current symbol's own post-cursors is
exact for the estimated channel.  The design deliberately does not solve the joint MMSE-DFE
normal equations, which are ill conditioned when the CIR has near-zero taps.  `d[]` are the
sliced symbols (decisions), so an error propagates through the feedback taps until the next
probe resets the estimate.

### c. Block MMSE over the whole data block (`APPDRX_EQ=2`)

The data block is `U` symbols long.  `appd_eq_block_solve()` solves all `U` jointly instead
of symbol by symbol:

    minimise  | y_ext - H s - (probe contributions) |^2 + sigma2 |s|^2 (+ lambda |s - prior|^2)

`y_ext` is the block plus `L-1` samples beyond it.  The contribution of the *preceding* known
probe is subtracted first (using the current CIR) and the *following* probe's contribution is
subtracted from the tail (using the CIR estimated at that next probe), so the block edges are
modelled rather than treated as unknown.  The normal matrix is Hermitian and banded with
bandwidth `L-1`; it is solved by a banded LDL^H factorisation (`eq_banded_solve`), and the
diagonal of the inverse can be returned as the per-symbol posterior error variance.

Because the frame's probe gives the CIR at the start of the block and the next frame's probe
gives it at the end, the channel is allowed to change across the block:

- `appd_eq_block_solve_tv()` accepts a CIR per received sample, `hm[m][*]`;
- `hm` is interpolated linearly between the two probes, or by a three-point Lagrange fit
  through the previous, current and next probes for the QAM modes (default; `APPDRX_EQTQ=0`
  disables) where the extra curvature matters.

After the first solve two optional passes can re-solve with a prior mean:

- **decision-directed** (`APPDRX_EQIT`, one pass by default): slice the block, re-solve with
  the sliced symbols as a soft prior (`lambda` = 8 * sigma2), gated off when the first pass's
  EVM^2 exceeds 0.25 because a block that deep in a fade slices mostly wrong;
- **decoder feedback** (`APPDRX_EQITER=1`): decode the block, re-encode the payload, and
  re-solve with the re-encoded symbols as a strong prior.  This is a second full pass and is
  off by default.

The resulting soft symbols are sliced (`eq_decide`, which includes the scrambler's phase
offset) and converted to max-log LLRs (`demod_soft`).  LLRs are scaled either by the block's
per-symbol posterior variance (`APPDRX_EQLW`) or by the frame's RMS.

## 4. Residual phase

In the equalised path a decision-directed phase tracker runs per symbol after the equaliser:

    th += beta * Im(z * conj(d)) / |d|^2 ,  beta = 0.1,  |th| <= 1.2 rad

and `z` is rotated by `-th` before slicing.  This absorbs the residual carrier error left
after the preamble's `w_cfo` estimate.  It tracks phase, not frequency: the frequency offset
itself is still the single slope measured on the preamble.

## 5. What is exercised, and what is not

- `eqtest` checks the estimators and solvers against known CIRs (constant, time-varying,
  interpolated) and the variance diagonal; it passes.
- `hfchan.cpp` implements the ITU-R F.1487 two-path Watterson model (Gaussian Doppler) and the
  Table D-LXV static profiles.  `sampletest` already runs through it, per mode, with noise:
  `SAMPLE_CHAN` (`awgn`, `quiet`, `moderate`, `poor`, `nvis`, `static3`, `static48`),
  `SAMPLE_CFO`, `SAMPLE_CHAN_SEED`, `SAMPLE_EBN0` and `SAMPLE_TRIALS` (`make bertest` drives
  the waterfall).  That is the harness for measuring this equaliser against the standard's
  channel points.  The same call can be inserted between `radioberry_receive_samples()` and
  `rx_pre_samples()` to put a simulated channel in front of a live radio receive path.
- The **default receive path does not use the equaliser**, so the bench results (0 errors at
  24 blocks) say nothing about equaliser performance.  The project's own Poor-channel numbers
  show the high-order QAM modes still short of the standard's requirement; that gap is this
  area.
- No fractionally-spaced equaliser, no per-frame frequency tracking, no symbol-slip
  correction, and no turbo/iterative decoding beyond the optional second pass.

## 6. Running it

    APPDRX_EQ=2 ./obj/controltest        # block MMSE, time-varying CIR by default
    APPDRX_EQ=1 ./obj/controltest        # DFE
    APPDRX_EQ=2 SAMPLE_CHAN=poor SAMPLE_EBN0=8 SAMPLE_TRIALS=20 \
        ./obj/sampletest 0 5             # benchmark one mode on the Poor channel
    APPDRX_EQL=12   APPDRX_EQTH=2.5      # CIR length / tap threshold
    APPDRX_EQIT=0   APPDRX_EQTQ=0        # no decision-directed pass / linear CIR fit
    APPDRX_EQLW=1                        # per-symbol LLR weighting from posterior variance
    APPDRX_DEBUG=1                       # per-frame CIR, filters and timing

## 7. What "meets the standard" still needs here

1. Make the block solver the default and gate it on the standard's channel points
   (F.1487 Good/Moderate/Poor, Table D-LXV statics) at the SNR and Doppler values the standard
   specifies, instead of the current opt-in tests.
2. Update the CIR and the frequency from *every* probe during a burst rather than only at the
   frame the block starts from; the probes exist for exactly that.
3. Symbol-slip detection and correction, which the design of a 3rd-party-compatible receiver
   needs when the far end's clock is not locked to ours.
4. Fractional-delay modelling if the static 4.5 ms profiles cannot be met with the current
   integer-tap CIR.
