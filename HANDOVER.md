# Handover — streaming modem, next session

**Branch:** `streaming-modem` (local only, **nothing pushed**; `master` is at `e9e26e4`).
**Rule:** do not push until the user has reviewed the gate logs.

## Read in this order

1. This file.
2. `MODEM-INTERFACE.md` — the API the ARQ layer uses.
3. `STREAMING-LOG.md` — gate results.  "Multi-block continuation" is the latest section and
   holds the current evidence and the two fixes that made long bursts work.
4. `STREAMING-MODEM-PLAN.md` — the original gate plan; gates 6-8 belong to the ARQ task.

## What works

| thing | evidence |
|---|---|
| single-block path, all 1,216 modes | `sampletest` (see the log) |
| two radios, single block | 20/20 bursts, 0/15,360 bit errors |
| block service | `blockservicetest` 100/100 blocks, byte exact |
| receive worker | 10-minute run, 293 sent / 292 + 1 in flight, 0 loss, 0 duplicated |
| interface | `modematest`: `transmit_data` stuffing, DCD assert/loss, 12 blocks, new burst after a gap |
| one preamble + 12 blocks over the air | 0 bit errors of 36,864, 24.0 s air / 24.0 s decode |
| one preamble + 24 blocks over the air | 0 bit errors of 73,728, 47.0 s air / 47.1 s decode |
| long interleaver over the air | 2 blocks, 0 errors of 49,152 |
| receiver takes the mode from the preamble | `profilechangetest`: short/medium/long reads of one burst, three modes in one stream, all byte exact |

Commands (air test needs both boards and `RADIO=1`):

```sh
make RADIO=0 controltest        # single-block path
make RADIO=0 blockloop 12       # one preamble + 12 blocks (loopback, one decode call)
make RADIO=0 modematest 12      # the ARQ interface; needs SMODEM_NO_READER=1 (see below)
make RADIO=0 profilechangetest  # configure between bursts; mismatched and mixed modes (also needs the flag)
make RADIO=0 blockservicetest   # 100 blocks
make RADIO=0 streamtest         # worker, 10 min with `streamtest 600`
make RADIO=1 airtest ARGS="3 5 2 36864"     # 12 blocks over the air
make RADIO=1 airtest ARGS="3 5 2 73728"     # 24 blocks
```

Radios: `SMODEM_TX_IP=10.168.1.33` (transmit) and `SMODEM_RX_IP=10.168.1.23` (receive),
14.000 MHz, drive 0x40, gain 0x60.

## The open item from the last session is closed

The multi-block failure was **not** in the receiver's continuation, as that session believed.
The transmitter inserted the rotated boundary mini-probe in every fourth medium-interleaver
block, because the counter that selects it was reset only per burst and was keyed to the
*long* interleaver's frame count.  The deinterleaver then spread that frame's wrong LLRs over
the whole block, so blocks 4, 8 and 12 each lost about a quarter of their bits — in loopback
and over the air alike.

`tx_frames_config()` now sets the boundary count to zero unless the block uses the long
interleaver, and `tx_data()` resets the counter at each interleaver block.

The continuation state the last session planned is implemented as well, since it removes the
saved-preamble re-attach and the search per block: `RxContState` in `appd_rx.cpp`,
`appd_rx_process_cont_ex()`, a probe-correlation gate that rejects a burst that has ended, and
`BlockModem::receive_block()` calling the continuation first and searching only when there is
none.  Details and the attempt trace are in `STREAMING-LOG.md`.

## What is left

- Gates 6-8 of `STREAMING-MODEM-PLAN.md`: ARQ integration (`BlockModemPort` over the block
  service), the socket daemon, and the two-radio soak with ARQ traffic.  None of that is
  modem work; the modem side now carries a whole burst per preamble and takes the mode from
  that preamble, so the ARQ layer may change waveform or interleaver between bursts without
  reconfiguring the receiver (only the bandwidth has to match, since nothing in the preamble
  carries it).
- `RxBlock` still reports only bytes; the plan's `timestamp_ns` and `snr_db_x10` are absent.
- `make` builds are unoptimised (`-I$(EXTRA_INC)` with an empty `EXTRA_INC` passes `-O2` as
  an include directory).  Fixing it is a one-line Makefile change; the CMake build is already
  optimised.  Left alone so far because it would change build flags mid-verification.

## Traps found the hard way

- The receive front end processes at most `R_SAMPLES` (1024) samples per call; more
  corrupts the heap.
- A decode needs one probe past the last frame, so the window is the block plus a margin;
  when the source is dry the service pads with silence.  At the end of a burst that is what
  lets the last block decode from the samples that remain.
- The receiver can block forever in `recv`; the library has `rb_set_recv_timeout()` and
  `radioberry_cancel_receive()` for teardown.
- Never feed the decoder a growing unbounded buffer: it re-scans the whole thing per
  attempt and falls behind the radio.
- The loopback service test must run with `SMODEM_NO_READER=1` for a long burst: it queues
  the whole burst at once and the service's eight-second sample ring drops the oldest
  samples.  The air path is paced by the radio and does not need it.
- One key-up per burst: the radio keys on the first samples, holds the carrier through the
  blocks and unkeys at `end_of_burst`.  Keying per block would add a settling interval and a
  preamble to every block.
- Do not pad silence into the sample stream on a momentary empty read.  The radio's ring is
  empty for milliseconds between reads, and a pad in the middle of a burst is decoded as the
  next block.  The service now waits 150 ms of dry source, and only pads when a block is
  what is missing.
- Never gate a receive window on the configured block size: the burst's own block comes from
  the preamble, and a mismatch loses the burst silently.
