# Modem interface for the ARQ layer

**Status:** modem side complete through Gate 5 of `STREAMING-MODEM-PLAN.md` (branch
`streaming-modem`).  Verified in loopback and on the bench, single block and multi-block;
see the tests named at the end.  One preamble now carries a whole burst of blocks.  The
two-radio soak is Gate 8 and belongs with the ARQ work.

The modem moves **whole interleaver blocks**.  Everything larger is the ARQ layer's job:
split the transfer, add sequence numbers and a checksum, retransmit what the far end did
not acknowledge.

## 1. Where it lives

```
smodem/block/modem.h        the interface below
smodem/block/modem.cpp
smodem/block/block_modem.*  the block engine it wraps (lower level, not needed by ARQ)
smodem/block/rx_worker.*    a queueing receive thread, not used by Modem itself
```

Include `block/modem.h`; link the modem objects (the `smodem` target already does).

## 2. The API

```cpp
struct ModemConfig {
    int bandwidth_khz    = 3;    // 3, 6, 9, 12, 18, 24, 30, 36, 42, 48
    int waveform_id      = 6;    // 0..13
    int interleaver      = I_M;  // I_S (short), I_M (medium), I_L (long)
    int constraint_length = CK_7; // CK_7 or CK_9
};

class Modem {
public:
    int  configure(const ModemConfig &cfg);                  // MODEM_OK or < 0
    long transmit_data(const uint8_t *buffer, size_t length_in_bits);

    void start_receive();                                    // spawns the receive thread
    void stop_receive();                                     // joins it
    bool receiving() const;
    bool dcd() const;

    void set_data_callback(std::function<void(const uint8_t *bits, size_t nbits)>);
    void set_dcd_callback(std::function<void(bool dcd)>);

    size_t block_bits() const;                               // one interleaver block
    int last_error() const;
    const char *error_text(int e) const;

    void set_io(ReadFn read, WriteFn write);                 // radio by default; loopback in tests
};
```

Errors: `MODEM_OK = 0`, `MODEM_ERR_CONFIG = -1`, `MODEM_ERR_TX = -2`,
`MODEM_ERR_BUSY = -3`, `MODEM_ERR_STATE = -4`.

## 3. Transmit

`transmit_data(buffer, length_in_bits)`:

1. null-stuffs the caller's bits with zeros up to a whole number of interleaver blocks;
2. keys the transmitter once and sends **one preamble followed by every block as a single
   burst** (the key-up settling interval is inserted before the preamble);
3. blocks until the transmission has gone out and unkeys;
4. returns the number of bits transmitted **including the stuffing** (>= `length_in_bits`),
   or a negative error.

`length_in_bits` is a count of bits, MSB first within each byte — it is not a byte count.
Zero bits sends one block of zeros.

Only one transmission at a time; a second call while one is in progress returns
`MODEM_ERR_BUSY`.

## 4. Receive

`start_receive()` runs one thread that continuously feeds the radio through the block
demodulator.  Two callbacks:

- `set_data_callback(fn)` — called with each decoded block: `bits` points at
  `block_bits()/8` bytes, MSB first.  Blocks arrive in transmission order.
- `set_dcd_callback(fn)` — called with `true` when a block decodes (data detected) and with
  `false` once nothing has decoded for one and a half block periods.

DCD is **decode-based**: it asserts when a full preamble and block decode, not on RF
energy.  A corrupted burst may therefore never assert DCD.

The preamble is acquired once per burst.  The demodulator carries its symbol timing and
carrier state from the block that just decoded to the next one, and rejects a burst that has
ended on the next block's mini-probe before any bits are emitted, so a transmission of many
blocks costs one preamble and one search.

**The receiver takes the mode from the preamble, not from its configuration.**  The buffer is
sized for the longest interleaver block the configured bandwidth can carry, and the window a
decode waits for is the block the preamble reports.  A receiver configured for the short
interleaver therefore decodes a medium or long burst unchanged, and three bursts of different
waveforms can follow one another on one configuration.  The one value that must match is the
**bandwidth**, which nothing in the preamble carries: it selects the front-end rate plan.  A
block is delivered at the size it was decoded (`bits` in the data callback is that block's
own size), which need not be `block_bits()` of the configuration.

Both callbacks run **on the receive thread**.  Keep them short: copy the block and hand it
to your own worker.  Do not call `stop_receive()` from a callback (it would join the thread
calling it); do not call `transmit_data()` from a callback (it blocks for the whole
transmission).

The modem does not checksum its output.  The forward error correction of the standard
corrects what it can, but a block that fails is still delivered with bits in it.  **The ARQ
layer must carry its own sequence number and CRC** and discard failures.

## 5. Sizes and timing

One block is `block_bits()` bits.  The "seconds/block" column is the transmission time of
one burst including its preamble, measured with `make RADIO=0 blocktable`.  The preamble is
10·L symbols and comes out at about 133 ms at every bandwidth, so it costs a bigger share
of the short blocks than of the long ones.

| kHz | WID | ilen | bits/block | bytes/block | seconds/block |
|----:|----:|:----:|-----------:|------------:|--------------:|
| 3 | 1 | S | 96 | 12 | 0.77 |
| 3 | 1 | M | 384 | 48 | 2.69 |
| 3 | 1 | L | 1536 | 192 | 10.37 |
| 3 | 5 | S | 768 | 96 | 0.61 |
| 3 | 5 | M | 3072 | 384 | 2.05 |
| 3 | 5 | L | 12288 | 1536 | 7.81 |
| 3 | 6 | S | 1536 | 192 | 0.61 |
| 3 | 6 | M | 6144 | 768 | 2.05 |
| 3 | 6 | L | 24576 | 3072 | 7.81 |
| 3 | 8 | S | 3072 | 384 | 0.61 |
| 3 | 8 | M | 12288 | 1536 | 2.05 |
| 3 | 8 | L | 49152 | 6144 | 7.81 |
| 3 | 10 | S | 4608 | 576 | 0.61 |
| 3 | 10 | M | 18432 | 2304 | 2.05 |
| 3 | 10 | L | 73728 | 9216 | 7.81 |
| 3 | 12 | S | 10240 | 1280 | 0.77 |
| 3 | 12 | M | 40960 | 5120 | 2.69 |
| 3 | 12 | L | 163840 | 20480 | 10.37 |
| 6 | 1 | M | 768 | 96 | 2.69 |
| 6 | 5 | M | 6528 | 816 | 2.17 |
| 6 | 6 | M | 13056 | 1632 | 2.17 |
| 6 | 8 | M | 26112 | 3264 | 2.17 |
| 6 | 10 | M | 39168 | 4896 | 2.17 |
| 6 | 12 | M | 61440 | 7680 | 2.05 |
| 12 | 1 | M | 1152 | 144 | 2.05 |
| 12 | 5 | M | 12288 | 1536 | 2.05 |
| 12 | 6 | M | 24576 | 3072 | 2.05 |
| 12 | 8 | M | 49152 | 6144 | 2.05 |
| 12 | 10 | M | 73728 | 9216 | 2.05 |
| 12 | 12 | M | 122880 | 15360 | 2.05 |
| 18 | 1 | M | 2688 | 336 | 2.37 |
| 18 | 5 | M | 18432 | 2304 | 2.05 |
| 18 | 6 | M | 36864 | 4608 | 2.05 |
| 18 | 8 | M | 73728 | 9216 | 2.05 |
| 18 | 10 | M | 110592 | 13824 | 2.05 |
| 18 | 12 | M | 204800 | 25600 | 2.41 |
| 24 | 1 | M | 2176 | 272 | 1.95 |
| 24 | 5 | M | 26112 | 3264 | 2.17 |
| 24 | 6 | M | 52224 | 6528 | 2.17 |
| 24 | 8 | M | 104448 | 13056 | 2.17 |
| 24 | 10 | M | 156672 | 19584 | 2.17 |
| 24 | 12 | M | 204800 | 25600 | 1.84 |

Message length for a given bit rate: `bits = rate_bps * seconds/block`.

## 6. Worked example: send one message

```cpp
#include "block/modem.h"

Modem m;
ModemConfig cfg;
cfg.bandwidth_khz = 3;
cfg.waveform_id = 6;
cfg.interleaver = I_M;
if (m.configure(cfg) != MODEM_OK) { /* bad profile */ }

// Receive in the background: one block per decoded burst.
std::mutex mu;
std::vector<std::vector<uint8_t>> blocks;
m.set_data_callback([&](const uint8_t *bits, size_t nbits) {
    std::lock_guard<std::mutex> lk(mu);
    blocks.emplace_back(bits, bits + nbits / 8);
});
m.set_dcd_callback([&](bool on) { printf("DCD %s\n", on ? "on" : "lost"); });
m.start_receive();

std::vector<uint8_t> msg = /* ... */;
long sent = m.transmit_data(msg.data(), msg.size() * 8);
if (sent < 0) {
    printf("transmit failed: %s\n", m.error_text((int)sent));
} else {
    printf("sent %ld bits (%zu of payload, %ld stuffed)\n",
           sent, msg.size() * 8, sent - (long)(msg.size() * 8));
}
m.stop_receive();
```

## 7. Worked example: stop-and-wait ARQ

The modem gives whole blocks; the ARQ frame gives the block an identity.  A one-block
frame is simplest: put a sequence number and a CRC in the payload, keep it below
`block_bits()`.

One frame per block, carried as a byte buffer (big endian):

```
uint32 seq | uint32 len | len bytes of data | uint32 crc32
```

Keep the whole frame within `block_bits()/8` bytes; the modem pads the rest with zeros.
On the receive side the sequence number decides whether a block is new, a retransmission
(drop it, re-ACK) or a gap (NAK the missing one); the CRC decides whether to keep it.

Notes for that layer:

- **ACKs and retransmissions are ordinary `transmit_data()` calls** — each is one burst.
- **Retransmission is free at this level**: call `transmit_data()` again with the same
  frame.  Nothing is cached or reassembled by the modem.
- **Do not feed the modem's blocks straight to your CRC without the framing**: a block is
  `block_bits()` bits including the modem's zero stuffing, so your frame header must say
  how many bytes are real.
- The receiver's blocks are in decode order; a silently lost burst shows up as a gap in the
  sequence numbers (nothing arrives, DCD may drop).
- A busy modem (`MODEM_ERR_BUSY`) means a transmission is already running; queue or wait.

## 8. Limits the ARQ layer must know

- One preamble per burst, and one key-up per burst: a burst of N blocks pays the preamble
  once.  At 3 kHz WID 6 the preamble is 6.5 % of a single 2.05 s medium block and 0.05 % of
  a twelve-block burst.  The preamble is ~133 ms whatever the bandwidth, so the block
  length, set by the interleaver, is what decides the per-burst cost.
- No socket or daemon yet: this is an in-process C++ interface (Gate 7 of the plan adds
  `smodemd`).
- 48 kHz bandwidth transmit is blocked by the Radioberry daemon's fixed 48 kSa/s DUC; the
  receiver handles 48 kHz.
- The transmitter rate and the receiver rate are set per call from the profile.  The
  receiver recovers the waveform, interleaver and constraint length from the preamble, so a
  receiver configured for another mode of the same bandwidth still decodes; the bandwidth
  itself must match, and the ARQ layer should still agree the profile out of band.
- `configure()` may be called again between bursts (stop the receive thread, configure,
  start it).  It resets the buffers, the continuation and the counters, and reinstalls the
  radio as the sample source in a radio build.
- DCD is not an energy detector; do not use it as a squelch for RF.

## 9. Verification

| test | what it proves |
|---|---|
| `make RADIO=0 controltest` | the single-block path, 16 profiles |
| `make RADIO=0 blockloop [blocks]` | one preamble + N blocks, 0 errors (`blockloop 20` included) |
| `make RADIO=0 consumetest` | start/consumed samples, no overlap |
| `make RADIO=0 blockservicetest` | 100 blocks through the block engine |
| `make RADIO=0 modematest [blocks]` | `transmit_data` stuffing and DCD; a block count drives a multi-block burst and a second burst after a gap |
| `make RADIO=0 streamtest` | continuous worker, 10-minute run, 293/292 + 1 in flight |
| `make RADIO=0 profilechangetest` | configure between bursts; short/medium/long reads of one burst; three modes in one stream |
| `make RADIO=0 largetest` | a 10 kB payload split and reassembled |

Logs for the gate runs are in `STREAMING-LOG.md`.

## 10. Live air test

`tests/air_test.cpp` (`make RADIO=1 airtest ARGS="<bw> <wn> <ilen> [bits]"`) runs the
interface over the air: one board transmits through `transmit_data()`, the other decodes in
the receive thread, and the received bytes are compared with the payload bit for bit.

```
SMODEM_TX_IP=10.168.1.33 SMODEM_RX_IP=10.168.1.23 ./obj/airtest 3 5 2 36864
sent 36864 bits, received 4608 bytes in 12 blocks (expected 4608), 24.0 s air, 24.0 s to decode
payload: 0 bit errors of 36864 (BER 0.00e+00), first at -1; stuffing: 0 non-zero
air test: PASS
```

Results on the bench at 14.000 MHz (drive 0x40, gain 0x60, one preamble and one key-up per
burst):

| profile | blocks | air time | decode | result |
|---|---|---|---|---|
| 3 kHz WID 5 medium | 12 | 24.0 s | 24.0 s | 0 errors of 36,864 |
| 3 kHz WID 5 medium | 24 | 47.0 s | 47.1 s | 0 errors of 73,728 |
| 3 kHz WID 6 long | 2 | 16.3 s | 16.4 s | 0 errors of 49,152 |
| 3 kHz WID 5 medium | 1 | 4.8 s | 4.8 s | 0 errors of 6,144 |

The decode keeps up with the air at both twelve and twenty-four blocks, which is the property
the streaming service needs.  The receiver's attempt trace shows one search per burst and then
one continuation per block:

```
block: attempt len=99328 start=60935 consumed=60935 ok=0 blocks=0
block: attempt len=98809 start=0 consumed=98560 ok=1 blocks=1
block: attempt len=92409 start=0 consumed=92160 ok=1 blocks=1
```

The receive path needs a bounded search window: the decoder searches one block plus a margin
for the preamble, and once locked the probe positions are arithmetic, so it keeps the buffer
from the lock and waits for the block to complete rather than re-searching.

**A transmitter defect this measurement found:** every fourth block of a medium-interleaver
burst carried the rotated boundary mini-probe at its last frame, because the frame counter
that selects it was reset only per burst and was keyed to the long interleaver's frame count.
The deinterleaver spread that one frame over the whole block, so blocks 4, 8 and 12 lost about
a quarter of their bits.  The fix is in `tx_frames.cpp` and `tx_data.cpp`; see
`STREAMING-LOG.md`, "Multi-block continuation".
