# Legacy code in this tree

This tree grew from a single-stream, sample-at-a-time HF modem port.  The streaming modem
described in `MODEM-INTERFACE.md` replaced most of that receive chain, but the original files
are kept: they document the first design, some helpers are still used, and one of them
(`rx_equaliser.cpp`) shows the pre-block-solver equalisation approach.

**Nothing in this file is on the shipped receive path.**  The shipped path is:

```
radio -> rx_pre_samples (rx_preprocess.cpp) -> rx_stage2_hook
      -> BlockModem (block/block_modem.cpp) -> appd_rx_process_ex (appd_rx.cpp)
      -> deinterleave -> depuncture -> Viterbi (rx_deinterleave.cpp, rx_depuncture.cpp, rx_viterbi.cpp)
      -> Modem (block/modem.cpp)
```

`appd_rx.cpp` holds acquisition, the joint preamble read, the channel estimate, the equaliser
and the demodulators for every mode.

## Status by file

| file | status | replaced by / reachable from |
|---|---|---|
| `rx_stage_a.cpp` | legacy fallback | runs only when no `rx_stage2_hook` is installed (the legacy `modem_receive()` API); the service always installs one |
| `rx_frame.cpp` | legacy | only called by `rx_stage_a.cpp`; `appd_rx.cpp` does the same work |
| `rx_demod.cpp` | unused | block demodulation in `appd_rx.cpp`; nothing calls it |
| `rx_equaliser.cpp` | unused | probe-aided block MMSE in `appd_rx.cpp`; nothing calls it |
| `hb_eq.cpp` | unused | nothing calls it |
| `chansim.cpp` | unused | tests use `hfchan.cpp` |
| `bits.cpp` | unused | paths pack bits inline |
| `modem.cpp` | legacy API, in use | the CLI's transmit helper and several tests drive it; the service uses `block/modem.cpp` |
| `physical.cpp` | legacy interface, in use | `transmit.cpp` calls the setters |
| `hfchan.cpp` | simulation support | tests only, never the modem binary's receive path |
| `fft.cpp` | simulation support | only `hfchan.cpp` uses it |

Each of these files starts with a header saying the same thing at the point of use, and
individual entry points that are dead or legacy-only are marked `LEGACY:` where that is not
already obvious from the file header.

## Why `rx_equaliser.cpp` used Levinson-Durbin

That file is the original transversal equaliser: it characterised the channel by its
**autocorrelation** and ran a **Levinson-Durbin** recursion to design a fixed predictor/DFE.
Levinson-Durbin is the right algorithm for a **Toeplitz** normal-equation system, which is what
an autocorrelation-based design produces.

The shipped equaliser does not work that way: it estimates the CIR from the mini-probes,
builds a **banded (not Toeplitz)** block matrix with a noise-variance regularisation, and
solves it with a **banded Hermitian LDL^H** factorisation — mathematically the same estimator as
QR on the augmented design matrix `[H; σI]`, in O(N·L²) with no fill-in.  See the comment at
`appd_eq_block_solve` in `appd_rx.cpp`.  That is why `complex_durbin()` has no callers.

## Maintenance rule

If a legacy file is ever removed, remove its row here and its header at the same time; do not
resurrect one without saying which path calls it.
