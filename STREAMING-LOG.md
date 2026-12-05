# Streaming modem — gate log

Plan: `STREAMING-MODEM-PLAN.md`. Baseline commit `e9e26e4`, branch `streaming-modem`.
Host: 4-core x86-64 Linux, cmake 4.4.4, ninja 1.13.2, system g++.
Nothing in this log has been pushed.

## Gate 0 — baseline frozen

### Builds

| command | result |
|---|---|
| `cmake -S . -B build -G Ninja -DSMODEM_RADIO=ON && cmake --build build` | **OK**, 37/37, `build/smodem` |
| `cmake -S . -B build-noradio -G Ninja -DSMODEM_RADIO=OFF && cmake --build build-noradio` | **OK**, 35/35 |

Known warnings (pre-existing, radio-off build only, not addressed — the plan says not to
fix unrelated faults):

- `smodem/rx_stage_a.cpp:139` unused variable `sm`
- `smodem/rx_walsh.cpp:52` unused variable `s`
- `smodem/smodem.cpp:48` `g_rx_buff` defined but not used (used only under `__RADIO__`)

### Existing tests (`make RADIO=0 ...`)

| test | result |
|---|---|
| `eqtest` | **PASS** — constant CIR 0/256, time-varying true CIR 0/256, interpolated CIR 0/256, variance diagonal 1e-7 |
| `controltest` | **PASS** — 16/16 (bandwidth, waveform) pairs, 64QAM 0/92160 |
| `fectest` | **PASS** — FEC round trip: 1216 pass, 0 fail, 128 skipped |
| `symtest` | **PASS** — symbol loopback: 1144 pass, 0 fail, 104 skipped |
| `sampletest` | **PASS** — 1216 pass, 0 fail, 128 skipped |

Raw log: `gate0_tests2.log`.  Gate 0 criterion met (both builds, all tests green or
warnings documented).

## Gate 1 — single-block path reproduced (PASS)

1. **Loopback**: `make RADIO=0 controltest` → PASS, 16/16 pairs, zero payload errors
   (see Gate 0).
2. **Two radios** — `.33` transmits, `.23` receives, 3 kHz, WID 5, short interleave, K=7,
   14.000 MHz, drive 0x40:

   ```sh
   SMODEM_TX_IP=10.168.1.33 SMODEM_RX_IP=10.168.1.23 ./build/smodem -c "soak 3 5 20 6"
   ```

   ```
   soak: 20 bursts in 120.4 s, 20 decoded (20 clean), 0 undecoded,
         0/15360 bit errors, BER 0
   ```

   Gate 1 criterion (20 consecutive single-block bursts at 3 kHz, zero bit errors) is met.

## Gate 2 — multi-block behaviour (PASS, decision: one preamble per block)

New test: `tests/block_loopback.cpp` (`make RADIO=0 blockloop`), profile 3 kHz, WID 6,
medium interleave, 6144 bits (768 bytes) per block, 16 frames, 20 samples/symbol.

**A. One preamble followed by 3 blocks** (the transmitter supports it):

```
A: one preamble + 3 blocks: 6144 bits decoded, 0 errors against block 1
A: multi-block decode does not work (one block per preamble)
```

`appd_rx_process()` decodes exactly one block per preamble and ignores the rest. This is
the expected behaviour from the code (it reads `frames` frames and returns), now measured.

**B. One preamble per block**, three bursts concatenated and decoded at their offsets:

```
B: block 1 at sample 0: 6144 bits, 0 errors
B: block 2 at sample 98560: 6144 bits, 0 errors
B: block 3 at sample 197120: 6144 bits, 0 errors
B: 3/3 blocks decoded exactly
```

**Overhead** at this profile: preamble 133.3 ms (10·L symbols), block 1920 ms
(16 × 288 symbols), **6.5 %**.

Decision for v1: **one preamble per block** (strategy 3.2). The per-block preamble costs
6.5 % at 3 kHz WID 6 medium and less at higher bandwidths; a continuous multi-block
receiver is a later phase.

Next: Gate 3 (a consumed-samples API on the proven per-block decoder).

## Gate 3 — consumed-samples API (PASS)

`appd_rx_process_ex()` added alongside `appd_rx_process()`.  It reports `start_sample` (the
first preamble symbol) and `consumed_samples` (up to the end of the last decoded frame).

Test: `tests/consume_test.cpp` (`make RADIO=0 consumetest`) — two bursts concatenated, one
preamble each, decoded by successive calls:

```
two bursts of 98560 samples each, capture 202752 samples
call 1: buffer offset 0, start 161, consumed 98721, 6144 bits, 0 errors
call 2: buffer offset 98721, start 768, consumed 99328, 6144 bits, 0 errors
gate 3: PASS (walked 198049 samples of 202752, 2 bursts)
```

The second call starts at the first call's consumed offset and decodes the next burst with
zero errors — no overlap, no loss.

## Gate 4 — block service (PASS)

New module `smodem/block/` (both build systems now include `smodem/*/*.cpp`):

- `block_modem.h/.cpp`: `BlockModem` with `configure`, `block_bytes`, `block_samples`,
  `transmit_block` (zero-pads a short block, one preamble per block) and
  `receive_block(timeout)`.  Samples come from a read callback and the captured transmit
  samples go to a write callback, so the radio and a loopback use the same code.
- One defect found and fixed on the way: the receive front end's ring buffers are sized
  `R_SAMPLES`, so the service must feed it at most that many samples per call (4096 caused
  heap corruption).

Test: `tests/block_service_test.cpp` (`make RADIO=0 blockservicetest`), 3 kHz WID 6 medium,
100 blocks through an in-process loopback:

```
profile: 3 kHz WID 6 ilen 2, 768 bytes/block, 99328 samples/block
100/100 blocks exact, 0 bad, 0 byte errors, 120.2 s total (1201.6 ms/block)
mean transmit 23.7 ms, mean receive 1177.8 ms
gate 4: PASS
```

## Gate 5 — continuous receive worker (PASS, 10-minute run pending confirmation)

New `smodem/block/rx_worker.h/.cpp`: one thread runs `receive_block()` continuously and
queues decoded blocks; the queue is bounded (16) and a full queue increments a drop counter
instead of growing.

Test: `tests/stream_worker_test.cpp` (`make RADIO=0 streamtest [seconds] [--fast]`), numbered
payloads, sender paced to real time:

```
ran 31.2 s: sent 15, received 15, missing 0, duplicate/out-of-order 0, payload errors 0
worker: decoded 15, dropped 0, queued 0
gate 5: PASS
```

Throughput: one block (1.92 s of signal) decodes in about 0.7 s, i.e. the worker runs at
roughly 2.7x the 3 kHz WID 6 medium block rate on this host.  In `--fast` mode the sender
deliberately outruns it; the run then passes the integrity checks but leaves a backlog.

**10-minute real-time runs (Gate 5 criterion):**

```
# 2026-12-04 17:17, before the service padding/deadline fixes
ran 602.5 s: sent 291, received 290, missing 0, duplicate/out-of-order 0, payload errors 0
worker: decoded 291, dropped 0, queued 1
gate 5: PASS

# 2026-12-04 19:03, final code
ran 601.8 s: sent 293, received 292, missing 0, duplicate/out-of-order 0, payload errors 0
worker: decoded 293, dropped 0, queued 1
gate 5: PASS
```

In both runs the single unacknowledged block is the one in flight when the timer ended.
No loss, no duplication, no payload error over 291 and 293 consecutive numbered blocks.

## Scope note

Gates 6-8 of the plan (ARQ integration, the socket daemon, the two-radio soak) belong to the
ARQ task that is being developed separately; the modem side exposes `BlockModem` and
`RxWorker` for it.  This branch stops after Gate 5.


## Payloads larger than one block

The block service moves fixed-size blocks (`block_bytes()`, 768 B at 3 kHz WID 6 medium).
A larger byte array is split by the caller; each chunk is one `transmit_block()` and the
received blocks are concatenated in decode order.  The final chunk is zero-padded by
`transmit_block()` and the receiver always returns whole blocks, so the caller trims to the
known length.

```cpp
size_t off = 0;
while (off < data.size()) {
    size_t n = std::min((size_t)m.block_bytes(), data.size() - off);
    std::vector<uint8_t> chunk(data.begin() + off, data.begin() + off + n);
    if (!m.transmit_block(chunk, off + n >= data.size())) break;   // end_of_burst on the last
    auto rx = m.receive_block(std::chrono::seconds(5));
    if (!rx) break;                                                // ARQ layer retransmits
    received.insert(received.end(), rx->bytes.begin(), rx->bytes.end());
    off += n;
}
// received.size() >= data.size(); the padding on the last block is the difference.
```

Test: `tests/large_transfer_test.cpp` (`make RADIO=0 largetest [bytes]`), loopback:

```
sent 10000 bytes in 14 blocks of 768; received 10752 bytes (752 padded)
0 byte errors in the 10000 bytes of payload, 13.9 s, 0.72 kB/s payload
large transfer: PASS
```

The 0.72 kB/s is wall-clock processing speed in the loopback (faster than real time); the
air rate for this profile is one 768-byte block per 1.92 s, i.e. 400 B/s.

The 752 padded bytes are the last block's zero fill; the transport is fixed-size by
design, so a length must come from the caller's framing (in the ARQ layer) or be implied by
the transfer size.

### Two service defects found by this test

- `receive_block()` sized its window as the block span, but the decoder wants a few
  samples past the last frame to place the block end.  When the source has no more to give
  (a burst ends), the service now pads the window with silence and retries, which is what a
  real receiver hears between bursts.
- The timeout check ran before the read, so a failed decode that took longer than the
  200 ms budget stopped the loop from ever reading the samples that would have completed
  the block.  Reading now takes priority; the deadline only ends the wait when the source is
  dry and nothing more can be tried.

## ARQ-facing interface

`Modem` (`smodem/block/modem.h`) is the small surface an ARQ layer asked for; it wraps
`BlockModem` and the receive thread:

```cpp
Modem m;
m.configure({3, 6, I_M, CK_7});
m.set_data_callback([&](const uint8_t *bits, size_t nbits) { ... });
m.set_dcd_callback([&](bool on) { ... });       // DCD asserted / lost
m.start_receive();                               // receive runs in its own thread

long sent = m.transmit_data(buffer, length_in_bits);
// null-stuffs to a whole number of interleaver blocks, keys, blocks until the
// transmission has gone, unkeys; returns the bits sent (including stuffing),
// or a negative ModemError.
```

- `transmit_data()` stuffs with zero bits, sends one burst per interleaver block with the
  carrier held across them, and unkeys after the last.
- The receive thread asserts DCD on the first decoded block and drops it after a block
  period and a half with nothing decoded.
- DCD is decode-based (a valid preamble and block), not an energy detector.

Test: `tests/modem_api_test.cpp` (`make RADIO=0 modematest`), loopback:

```
block 6144 bits (768 bytes)
transmit_data returned 12288 bits (payload 8192, stuffed by 4096)
DCD asserted
DCD lost
dcd events 2, received 1536 bytes, 0 errors
modem api: PASS
```

## Live two-radio test through the interface

Program: `tests/air_test.cpp`, `make RADIO=1 airtest ARGS="<bw> <wn> <ilen> [bits]"`,
with `SMODEM_TX_IP` and `SMODEM_RX_IP`.  One radio transmits through
`transmit_data()`, the other receives in the interface's receive thread; no loopback.

**Results (14.000 MHz, drive 0x40, gain 0x60, one burst per block):**

| profile | blocks | air time | bit errors |
|---|---|---|---|
| 3 kHz WID 5 medium, 6 blocks | 6 | 17.3 s | 0 / 18432 |
| 3 kHz WID 5 medium, 12 blocks | 12 | 34.5 s | 0 / 36864 |
| 3 kHz WID 6 medium, 2 blocks | 2 | 5.8 s | 0 / 12288 |
| 3 kHz WID 8 medium, 1 block | 1 | 2.9 s | 0 / 12288 |

All runs decoded in roughly the air time (12 blocks: 34.5 s air, 35.0 s to decode).

**Holding the carrier across blocks does not work yet:** with `SMODEM_BLOCK_HOLD=1` the
second burst's preamble usually fails to read (the inter-burst transition degrades it), so
every block is keyed and unkeyed separately.  That is the default, and it also gives each
burst the 600 ms key-up settling that the first burst gets.

### Finding: the receive path needs a sliding window

- The decode thread must not also read the socket: a decode takes about a second, and while
  it runs the radio's datagrams are dropped.  A dedicated reader thread feeding a ring fixes
  the sample flow (it then runs at real time), but the decoder then needs about a second to
  scan a whole growing buffer, so it falls behind and the ring drops samples.
- The search window is now one block plus a margin, and the decoder reports where it
  locked (`appd_rx_last_sync()`): on a failed decode it keeps the buffer from the lock and
  waits for the block to complete rather than sliding the preamble away, and with no lock
  it advances a quarter block so the next search covers new ground.  That fixed the
  falling-behind: the air runs above decode in about the air time.

### Radio layer changes this exposed

- `rb_set_recv_timeout()` in the library, so a blocking receive returns 0 and a receive
  thread can be cancelled; `radioberry_cancel_receive()` in radio.cpp checks that in the
  sample loop.  Without it, `Modem::stop_receive()` hung in `recv`.
- The reader thread and ring are behind `SMODEM_NO_READER` while the window work is
  outstanding; the default is the reader (real-time flow), the air test runs with
  `SMODEM_NO_READER=1` until the decoder keeps up.

## One preamble, many blocks

The demodulator now decodes every block a preamble covers (`appd_rx_set_max_blocks`), the
transmitter sends one preamble followed by all the blocks (`transmit_blocks`), and the
service carries the received preamble across decode calls so the next block can be decoded
without a second transmitted preamble.

Loopback (`make RADIO=0 blockloop`): one preamble + 3 blocks, 18,432 bits, 0 errors.
Loopback (`make RADIO=0 modematest`): `transmit_data` 8,192 bits -> 2 blocks, 0 errors.

Over the air, 3 kHz WID 5 medium, 14.000 MHz:

```
sent 18432 bits, received 2304 bytes in 6 blocks (expected 2304), 12.5 s air, 13.0 s to decode
payload: 0 bit errors of 18432 (BER 0.00e+00), first at -1; stuffing: 0 non-zero
air test: PASS

sent 36864 bits, received 4608 bytes in 12 blocks (expected 4608), 24.0 s air, 24.5 s to decode
payload: 780 bit errors of 36864 (BER 2.12e-02), first at 21707
air test: FAIL
```

Six blocks are clean; at twelve, errors start in block four.  That first diagnosis blamed
the carrier state -- the service re-syncing each continuation on the *saved* preamble --
and proposed carrying the demodulator's own sync state across blocks.  The next session
found the real cause in the transmitter (see "Multi-block continuation" below); both
changes are now in.

## Multi-block continuation (second session)

The six-versus-twelve-block result was measured again and reproduced exactly, in loopback as
well as over the air: one preamble plus twelve medium blocks gave bad blocks 4, 8 and 12,
each losing about a quarter of its bits from roughly frame 2 onwards.  A single
`appd_rx_process()` call over the whole captured burst -- no service, no continuation, one
geometry for every block -- showed the same three blocks, so the difference had to be in the
transmitted samples, not in how the receiver continued.

### The defect: the boundary mini-probe

`tx_non_walsh_frames()` inserts the rotated (boundary) mini-probe before a frame when
`m_frame_boundry_count == m_frame_boundry - 1`.  Two things were wrong:

- `m_frame_boundry` was set to the **long** interleaver's frame count for every interleaver,
  so a 16-frame medium block could reach the condition at its last frame;
- the counter was only reset by `tx_preamble()`, that is once per burst, so it ran through
  all twelve blocks and wrapped every 64 frames -- every fourth 16-frame block.

Every fourth block therefore carried the rotated probe at its last frame, which the receiver
only expects at the last frame of a *long* interleaver block (`ilen == I_L && f ==
long_frames - 1`).  The deinterleaver spread that one frame of wrong LLRs over the whole
block, which is why a quarter of each bad block came out wrong.

Fix: `tx_frames_config()` sets `m_frame_boundry = 0` unless the block uses the long
interleaver, and `tx_data()` resets the counter at the start of every interleaver block.

### The continuation state

The handover plan is implemented as well, because it removes the saved-preamble re-attach and
the per-block re-search, even though it was not what fixed the twelve-block burst:

- `RxContState` in `appd_rx.cpp` holds the profile, the fractional timing (measured from the
  continuation buffer's first sample), `w_cfo`, `derot` and `sym_base` (symbols from the
  preamble to that sample).  It is armed at the end of every successful decode and cleared by
  a search or by `appd_rx_cont_clear()`.
- `appd_rx_process_cont_ex()` skips the synchronisation and preamble sections and enters the
  block loop at symbol 0; the carrier ramp is `-w_cfo * (idx + sym_base)`, so the phase keeps
  running across blocks instead of restarting.
- The first frame of a continuation is gated on the probe correlation (norm >= 0.35).  The
  probe is known, so a burst that has ended is rejected instead of decoding noise, and the
  service falls back to a search.
- `BlockModem::receive_block()` deleted `m_preamble` and the re-attach.  It keeps the
  unconsumed samples, tries the continuation first, and searches only when there is none.  A
  continuation is ready one preamble earlier than a search, which is what lets the last block
  of a burst decode from the samples that remain; a truncated block reports the end of the
  last whole block, so the next buffer starts on a block boundary.
- `interp()` clamps the interpolation instant rather than the base index, so a symbol at the
  buffer's first sample reads the first sample instead of a position one sample later.

### Results (2026-12-04, 14.000 MHz, drive 0x40, gain 0x60)

| test | result |
|---|---|
| `blockloop 12` (one call over the whole capture) | 12 blocks, 0 errors of 73,728 |
| `blockloop 20` | 20 blocks, 0 errors of 122,880 |
| `modematest 12` (service, loopback) | 9,216 bytes, 0 errors; second burst after a gap 0 errors |
| `airtest 3 5 2 36864` (`SMODEM_NO_READER=1`) | 12 blocks, 0 errors, 24.0 s air / 24.0 s decode |
| `airtest 3 5 2 36864` (reader thread) | 12 blocks, 0 errors, 24.0 s / 24.0 s |
| `airtest 3 5 2 73728` | 24 blocks, 0 errors, 47.0 s / 47.1 s |
| `airtest 3 6 3 49152` (long interleaver) | 2 blocks, 0 errors, 16.3 s / 16.4 s |
| `airtest 3 5 2 6144`, twice | 1 block each, 0 errors |
| `controltest` | PASS, 16/16 profiles |
| `blockservicetest` | 100/100 blocks, byte exact |
| `largetest` | 10,000 bytes in 14 blocks, 0 errors |
| `consumetest` | PASS, no overlap |
| `sampletest` (built `-O2`: the `make` flags do not optimise, see below) | 1216 pass, 0 fail, 128 skipped |

The attempt trace over the air shows the intended path: one search that fails (the burst has
not started), one search that locks (`consumed=98560`), then one continuation per block
(`start=0 consumed=92160`).

### Notes for the next session

- `make` builds without optimisation: `EXTRA_INC` is empty, so `-I$(EXTRA_INC)` passes `-O2`
  as an include directory and the flag never reaches the compiler.  The CMake build is the
  optimised one; the loopback decode rate in this log (about 0.5x real time) is the
  unoptimised figure.
- The loopback service test needs `SMODEM_NO_READER=1` for a long burst: it queues the whole
  burst at once and the service's eight-second sample ring drops the oldest samples.
- Gates 6-8 of the plan (ARQ integration, socket daemon, two-radio soak) are unchanged and
  still belong to the ARQ task.

## Adaptive receive window (third session)

The service sized its receive window in `configure()` from the configured profile, while the
demodulator took the block length from the preamble.  Measured with a two-block medium burst:

| receiver configured | delivered | bit errors |
|---|---|---|
| short (4 frames) | 0 of 1536 bytes | - |
| medium (16 frames), matching | 1536 of 1536 | 0 |
| long (64 frames) | 0 of 1536 bytes | - |

Configured too small, the attempt fired before a whole block was buffered and the failure
path slid the buffer past the burst; configured too large, the gate waited for a window the
burst never filled.  A stream of three bursts (short, long, medium) with the receiver
configured for none of them delivered the first two and lost the third: after the long block
the service waited a whole long block before looking again, and the short next burst was
over by then.

### Design

- `BlockModem::configure()` reserves the buffer and the sample ring for the **longest
  interleaver block the bandwidth can carry** (max over waveform IDs of `I_L` frames times
  `K + U` symbols).  Memory is the worst case, once.
- The window a decode waits for comes from the burst: `appd_rx_last_pre_samples()` and
  `appd_rx_last_block_samples()` after a search, `appd_rx_cont_block_samples()` while a
  continuation is armed.  Before a preamble has been read the window is one preamble plus a
  little, which is all a search needs.
- `appd_rx_cont_present()` answers "is this burst still there?" from the first frame's
  mini-probe in a few hundred samples, so the receiver does not stay deaf for one old-mode
  block waiting on a transmission that has ended.
- Silence padding now needs a **sustained** dry source (150 ms) and only applies while a
  block is what is missing.  The first version of this change padded a momentary empty read
  in the middle of a burst and decoded the zeros as the next block; that is what the air
  regression below caught.

### Results

| test | result |
|---|---|
| `profilechangetest`: four configurations in a row (incl. 3 -> 6 kHz) | PASS, 0 errors each |
| `profilechangetest`: short/medium/long configuration against one medium burst | 1536 of 1536 bytes, 0 errors, all three |
| `profilechangetest`: three modes in one stream, configured for none | 3936 of 3936 bytes, 0 errors |
| `modematest 12`, `blockloop 12`, `consumetest`, `largetest`, `streamtest 60`, `blockservicetest` | PASS |
| air, one preamble + 12 blocks | 0 errors of 36,864, 24.0 s air / 24.1 s decode |
| air, one preamble + 24 blocks | 0 errors of 73,728, 47.0 s / 47.1 s |
| air, long interleaver, 2 blocks | 0 errors of 49,152 |

DCD loss timing now follows the block that was actually decoded (`Modem::block_period_ms`),
which also fixes the old use of the 3 kHz symbol rate for every bandwidth.


Nothing has been pushed.  Do not push until the user reviews these logs.
