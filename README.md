# smodem — MIL-STD-188-110D Appendix D modem for Linux

A port of the Visual Studio `smodem` wideband HF modem to Linux, retargeted from the
original front end to the Radioberry SDR (HPSDR Protocol 1 over UDP).

It implements the Appendix D waveforms: 3–48 kHz bandwidths, waveform IDs 0–13, K=7 and
K=9 convolutional coding with the standard's puncturing and interleaving, and the
preamble / mini-probe / data-frame structure of D.5. The transmitter is configured with a
bandwidth and a waveform only; the receiver synchronises to the preamble, recovers the
mode from the waveform ID, estimates the channel from the mini-probes, equalises and
decodes.

## Status

Verified so far:

- the coding chain and the sample-level loopback over every valid mode — 1,216
  (bandwidth, waveform, interleave, K) combinations — with no failures;
- over the air between two Radioberries on the bench at 14 MHz: 3, 6, 12 and 24 kHz,
  waveforms 1, 5, 8 (16QAM), 10 (64QAM) and 12 (256QAM), all payloads error-free;
- the standard's Table D-LXIV "Poor channel" performance points in simulation:
  waveforms 1–6 error-free, waveforms 7–10 still above the 1e-5 requirement.

**The modem has not been tested over a skywave (ionospheric) path.** Every on-air result
above is a short-range bench link between two boards a few metres apart. A skywave path
adds multipath spread, Doppler, deep fading and a far lower SNR, and none of that has been
exercised here. Treat the on-air results as a hardware bring-up, not a validated link.

## Known limitations

- The Radioberry daemon currently plays its transmit stream at 48 kHz regardless of the
  rate word, so the 48 kHz-bandwidth waveform can be received but not transmitted.
- The high-order QAM modes are short of the required performance at their Poor-channel
  points in simulation; the remaining gap is the channel tracking inside a data block.
- The waveform carries the Table D-I sub-carrier offset (1800 Hz at 2400 Bd). On an SDR
  that places the signal above the dial; `SMODEM_SUBCARRIER_HZ=0` centres it instead.

## Build

See [PORTING.md](PORTING.md) for the porting notes and the full build description.

```sh
make                 # with the Radioberry radio
make RADIO=0         # DSP only
make sampletest      # sample-level loopback over every mode
make eqtest          # equaliser solver checks
```

The operator interface is a command loop (`tx`, `rx`, `txrx`, `txloop`, `soak`, `freq`,
`drive`, `gain`), on stdin or as `-c "tx 3 5; rx 3 20"`. Two boards can be used with
`SMODEM_TX_IP` and `SMODEM_RX_IP`.

## Licence

MIT — see [LICENSE](LICENSE).
