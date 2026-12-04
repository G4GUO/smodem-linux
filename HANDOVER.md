# Handover — streaming modem, next session

**Branch:** `streaming-modem` (local only, **nothing pushed**; `master` is at `e9e26e4`).
**Latest commit:** `f2db508`.
**Rule:** do not push until the user has reviewed the gate logs.

## Read in this order

1. This file.
2. `MODEM-INTERFACE.md` — the API the ARQ layer uses.
3. `STREAMING-LOG.md` — gate results, and its "Handover" section with the ordered plan.
4. `STREAMING-MODEM-PLAN.md` — the original gate plan (by a different agent; gates 6-8
   belong to the ARQ task).

## What works

| thing | evidence |
|---|---|
| single-block path, all 1,216 modes | `sampletest` 1216 pass / 0 fail |
| two radios, single block | 20/20 bursts, 0/15,360 bit errors |
| block service | `blockservicetest` 100/100 blocks, byte exact |
| receive worker | 10-minute run, 293 sent / 292 + 1 in flight, 0 loss, 0 duplicated |
| interface | `modematest`: `transmit_data` stuffing + DCD assert/loss |
| air, one preamble + 6 blocks | 0 bit errors of 18,432, 12.5 s air / 13.0 s decode |

Commands (air test needs both boards and `RADIO=1`):

```sh
make RADIO=0 controltest        # single-block path
make RADIO=0 blockloop          # one preamble + 3 blocks (loopback)
make RADIO=0 modematest         # the ARQ interface
make RADIO=0 blockservicetest   # 100 blocks
make RADIO=0 streamtest         # worker, 10 min with `streamtest 600`
make RADIO=1 airtest ARGS="3 5 2 18432"     # 6 blocks over the air
```

Radios: `SMODEM_TX_IP=10.168.1.33` (transmit) and `SMODEM_RX_IP=10.168.1.23` (receive),
14.000 MHz, drive 0x40, gain 0x60.

## The one open item

A transmission of one preamble followed by more than six blocks fails from about block
four. `Modem::transmit_data()` already sends one preamble + N blocks, and the demodulator
already decodes every block a preamble covers (`appd_rx_set_max_blocks`). The defect is
that the service's continuation re-derives the carrier state from the *saved preamble*,
which is stale by then, so the derotation drifts.

Do this, in order (details and code sketch in `STREAMING-LOG.md`, "Handover" section):

1. `appd_rx.cpp`: add `RxContState` (profile, `bestd`, `w_cfo`, `derot`, `sym_base`) and
   store it at the end of every successful decode.
2. Add the derotation base so the phase ramp is `-w_cfo * (idx + sym_base)`.
3. Split the prologue of `appd_rx_process()`: move `bestp/bestph/bestd/derot/w_cfo/cfg/
   pre_syms` to the top, wrap the sync and preamble sections in `if (!cont)`, and add
   `appd_rx_process_cont()` that enters the block loop at symbol 0 with the stored state.
4. `BlockModem::receive_block()`: delete `m_preamble` and the re-attach; after a decode,
   keep the unconsumed samples and try the continuation first, a fresh search only when it
   returns false.
5. Re-run `blockloop`, `modematest`, and the air test at 12 blocks, and a single-block run
   after a gap (to prove a new burst is still acquired).
6. Update `MODEM-INTERFACE.md` (it still describes per-block preambles in places).

## Traps found the hard way

- The receive front end processes at most `R_SAMPLES` (1024) samples per call; more
  corrupts the heap.
- A decode needs one probe past the last frame, so the window is the block plus a margin;
  when the source is dry the service pads with silence.
- The receiver can block forever in `recv`; the library now has `rb_set_recv_timeout()`
  and `radioberry_cancel_receive()` for teardown.
- Never feed the decoder a growing unbounded buffer: it re-scans the whole thing per
  attempt and falls behind the radio.
- Holding the carrier across blocks degrades the next preamble on this hardware; use one
  burst per block (`SMODEM_BLOCK_HOLD=0` is the default).
