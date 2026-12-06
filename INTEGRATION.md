# Modem integration guide

**Audience:** developers embedding this MIL-STD-188-110D modem in another system, and AI
agents writing or reviewing such an integration.
**Status:** current state of the tree, not a specification of intent.
**Source of truth:** the headers and code cited in §6.6. If this document and the code differ,
the code is right and this document is a bug.

## How to use this document

- **Humans:** read §0, then §2 for the mode that matches your system, then §4 for the API you
  will call. §5 tells you what is and is not proven, and is the honest answer to "will this
  meet my link budget".
- **Machines:** every load-bearing statement has an identifier `R-n` (a rule) or a JSON block.
  The checklist in §6.5 is the executable form: an integration is correct when every item there
  is satisfied. Parse with `##`/`###` headings and fenced blocks; the prose between blocks is
  explanatory only.

---

## 0. Summary

The modem is a C++17 library plus a command-line tool. It implements the 110D Appendix D
waveforms at 3–48 kHz: 14 waveforms (0–13), four interleavers, K=7 or K=9 coding, and the
mini-probe frame structure. It runs the radio (Radioberry) or an in-process sample loopback,
and it hides acquisition, channel estimation, equalisation, demodulation, deinterleaving and
Viterbi decoding behind one class.

There are **two integration surfaces**:

| surface | status | use it when |
|---|---|---|
| in-process C++ API (`Modem`, `block/modem.h`) | **available now** | you can compile against this tree and you are the only modem user in the process |
| UNIX-socket daemon `smodemd` (`MODEM-DLL-SOCKET-SPEC.md`) | **specified, not implemented** | you need a process boundary or a non-C++ host; the protocol is designed but there is no `smodemd` binary yet |
| CLI (`bin/smodem`) | available, bench tool | bring-up, link checks, measurements — not for production integration |

**The contract in six rules.** Violating any of these breaks the modem rather than degrading it.

- `R-1` One `Modem` object per **process**, not per thread or per link. The modulator and
  demodulator keep global state; two instances will corrupt each other.
- `R-2` `configure()` before any transmit or receive; `start_receive()` before you expect data;
  `stop_receive()` before the object is destroyed (the destructor also does it).
- `R-3` Callbacks run on the **receive thread**. They must not block, and they must not call
  back into the modem (no `transmit_data`, no `stop_receive` from inside a callback).
- `R-4` The modem hands you **whole interleaver blocks** of `block_bits()` bits. Your own
  framing carries the length; the modem does not preserve a shorter payload length.
- `R-5` Bit and byte order: bits are packed **MSB first** within each byte, and blocks are
  handed over as whole bytes.
- `R-6` The sample callbacks (`set_io`) exchange **shaped baseband I/Q, 16-bit** (`scmplx`,
  `short re, im`) at `modem_rate()` samples per second. Your transport must deliver exactly
  that; the radio defaults do the mixing and resampling for you.

### Quickstart

```sh
make RADIO=0 demo          # in-process loopback: examples/loopback_demo.cpp
# -> sent 6144 bits (768 bytes), decoded 768 bytes in 336 ms, DCD 0 -> PASS

make RADIO=1 demo-radio    # over the air: examples/radio_demo.cpp  (see §4.15.1)
# -> discovery: tx board 10.168.1.33, gateware 73.4, board id 0x06, 4 receivers
# -> sent 6144 bits (768 bytes), decoded 768 bytes in 4530 ms, DCD 0 -> PASS
```

```cpp
Modem modem;
ModemConfig cfg;                       // defaults: 3 kHz, waveform 6, I_M, K=7
modem.configure(cfg);
modem.set_data_callback([](const uint8_t *bits, size_t nbits) {
    /* one whole block of nbits, MSB-first */ });
modem.start_receive();
modem.transmit_data(bytes, nbytes * 8); // blocks until the samples have gone out
```

The full, compile-checked source is `examples/loopback_demo.cpp` and is reproduced in §4.16.

---

## 1. Interface status, in detail

| interface | implemented? | where | notes |
|---|---|---|---|
| `Modem` (blocking transmit, threaded receive, DCD, error codes) | yes | `smodem/block/modem.h` | the recommended surface |
| `BlockModem` (streaming, multi-block bursts, reader thread) | yes | `smodem/block/block_modem.h` | for a service that owns the sample stream itself |
| custom sample I/O (`set_io`) | yes | both headers | loopback in the tests; a non-Radioberry radio is possible |
| Radioberry control (PTT, drive, gain, ADC rate, UDP port) | yes | `smodem/radio.cpp`, `radioberry/` | only in `RADIO=1` builds |
| radio integration example | yes | `examples/radio_demo.cpp` | `make RADIO=1 demo-radio`, needs two boards |
| Hermes-Lite 2 | profile only | `SMODEM_RADIO_MODEL=hermeslite2` | same Protocol 1 path; field ranges and defaults differ; not tested on HL2 hardware |
| CLI commands (`tx`, `rx`, `txrx`, `soak`, `txloop`, `freq`, `drive`, `gain`) | yes | `smodem/smodem.cpp` | bench/bring-up |
| `smodemd` UNIX socket protocol | **no** | `MODEM-DLL-SOCKET-SPEC.md` | design only; there is no daemon, no socket code, and no client |

Do not plan a socket integration against the current tree without first building `smodemd`;
the specification describes message types and a state machine, not shipped behaviour.

---

## 2. Choosing a mode

| your situation | integration | what you write |
|---|---|---|
| C++ program, one link, you own the radio or the sample source | `Modem` + either the radio defaults or `set_io` | a sample transport (`set_io`) and a data/DCD callback |
| C++ service, several logical channels, you want to own buffering and pacing | `BlockModem` directly | a reader/writer pair and a loop over `receive_block(timeout)` |
| a radio you cannot key from this library | `Modem::set_io` with your own PTT-aware transport | the transport, including key-up settling |
| non-C++ host, or process isolation required | **not available** — write the daemon first | see `MODEM-DLL-SOCKET-SPEC.md` |

---

## 3. Build and link

```sh
make RADIO=0            # DSP only: no radio code, samples via set_io
make RADIO=1            # includes the Radioberry control layer
cmake -B build && cmake --build build     # equivalent; sources globbed from smodem/
```

- C++17, `-pthread`, `-lm`. The radio build additionally needs the Radioberry support sources
  (see `CMakeLists.txt`).
- `-DSMODEM_NO_RADIO` selects the DSP-only build when compiling without the Makefile.
- The library is not installed; link the object files or add the sources to your build.
- The library is silent. `SMODEM_DEBUG=1` enables configuration prints; all other diagnostics
  are behind their own variables (§4.13).

---

## 4. The in-process API

### 4.1 Types

```cpp
struct ModemConfig {
    int bandwidth_khz      = 3;    // 3, 6, 9, 12, 15, 18, 21, 24, 30, 36, 42, 48
    int waveform_id        = 6;    // 0..13, Table D-II
    int interleaver        = I_M;  // I_US=0, I_S=1, I_M=2, I_L=3
    int constraint_length  = CK_7; // CK_7=0, CK_9=1
};
enum ModemError { MODEM_OK = 0, MODEM_ERR_CONFIG = -1, MODEM_ERR_TX = -2,
                  MODEM_ERR_BUSY = -3, MODEM_ERR_STATE = -4 };
typedef struct { short re, im; } scmplx;   // the wire sample format
```

`BlockProfile` (in `block_modem.h`) carries the same four fields for the streaming surface, and
`RxBlock` adds the decoded `bytes` and the `profile` the receiver actually detected.

### 4.2 Configuration validity

`configure()` rejects combinations the standard does not define:

- waveform 13 exists **only at 3 kHz**;
- waveform 4 does not exist at **9 kHz or 18 kHz**;
- waveform 0 does not use the ultra-short interleaver (`I_US`);
- the combination must have a defined block size for the bandwidth (the tables in
  `smodem/ctabs.cpp`); invalid combinations return `MODEM_ERR_CONFIG`.

Valid waveforms by bandwidth (from the block tables, `iinfo`):

| bandwidth | valid waveform IDs |
|---|---|
| 3 kHz | 0–13 |
| 6 kHz | 0–12 |
| 9 kHz, 18 kHz | 0–3, 5–12 (no 4, no 13) |
| 12, 15, 21, 24, 30, 36, 42, 48 kHz | 0–12 |

`R-7` Treat `configure()` returning `MODEM_ERR_CONFIG` as a programming error: the profile is
not in the standard, so no amount of retrying will help.

### 4.3 Block sizes

The block is one interleaver span. Query it with `block_bits()` (divide by 8 for bytes) and,
for timing, `block_samples()`. The payload capacity is smaller than the
block: `transmit_data()` accepts up to it and null-stuffs to whole blocks.

3 kHz, medium interleaver, for reference:

| WID | block bits | block bytes | payload bits |
|---|---|---|---|
| 0 | 288 | 36 | 144 |
| 1 | 3072 | 384 | 384 |
| 5 | 4096 | 512 | 3072 |
| 6 | 8192 | 1024 | 6144 |
| 7 | 12288 | 1536 | 9216 |
| 10 | 24576 | 3072 | 18432 |
| 12 | 46080 | 5760 | 40960 |
| 13 | 8192 | 1024 | 4608 |

`R-8` Size your buffers from `block_bits()`, never from a constant: the same waveform has four
different block sizes depending on the interleaver.

### 4.4 Lifecycle

```
        configure()                 start_receive()                transmit_data()
   ---------------->  ready  ------------------>  receiving  <---------------------
                        ^                          |    (blocking; samples to the radio
                        |                          |     or to your WriteFn)
                        +---- stop_receive() <-----+    data/DCD callbacks fire on the
                                                         receive thread throughout
```

`R-9` The object must outlive the receive thread: call `stop_receive()` (or destroy the object,
whose destructor stops it) before the callbacks' captured state goes away.

### 4.5 Transmit

```cpp
long sent = modem.transmit_data(buf, length_in_bits);
```

- Null-stuffs the input to a whole number of interleaver blocks, keys the transmitter, sends
  the preamble and the blocks, waits for them to go out, and unkeys.
- **Blocks** for the duration of the transmission (seconds for long blocks). Do not call it
  from a callback, and serialise your own transmissions: a second call while one is running
  returns `MODEM_ERR_BUSY`.
- Returns the number of bits transmitted, which is **≥ `length_in_bits`** because of the
  stuffing, or a negative `ModemError`.
- `R-10` Do not pad in bits: stuffing is the modem's job. Pass the exact bit length.

For continuous multi-block operation (one preamble, many blocks) use
`BlockModem::transmit_blocks()` instead; `Modem` is a one-burst-at-a-time interface.

### 4.6 Receive

```cpp
modem.set_data_callback([](const uint8_t *bits, size_t nbits) { ... });
```

- Fires once per decoded interleaver block, with `nbits == block_bits()`.
- Bits are MSB-first within each byte; the buffer is whole bytes.
- `R-11` The callback runs on the receive thread: copy what you need and return. No I/O, no
  locks held for long, no modem calls.
- Blocks that fail to decode are not delivered (they are counted by `BlockModem`:
  `blocks_decoded()` / `blocks_failed()`).
- `R-12` The modem delivers the block as received; it does not reassemble your frames. Your
  data-link layer owns framing, length and integrity (e.g. a CRC in its own header).

### 4.7 DCD

```cpp
modem.set_dcd_callback([](bool dcd) { ... });
bool now = modem.dcd();
```

- DCD becomes true when blocks start to decode, and drops when no block has decoded for about
  one and a half block periods.
- `R-13` Use DCD as "a burst is present and decoding", for channel-access and ARQ timers. Do
  not use it as a bit-accurate carrier-detect: it follows decoded blocks, so it lags
  acquisition by up to one block.

### 4.8 Threads, ownership and lifetime

| action | thread |
|---|---|
| `configure`, `set_*_callback`, `set_io`, `transmit_data` | your thread |
| `data`/`dcd` callbacks, sample `ReadFn` | the modem's receive thread |
| `WriteFn` (transmit samples) | the thread that called `transmit_data` |
| `start_receive` / `stop_receive` | your thread; `stop_receive` joins |

`R-14` `set_io` callbacks are called concurrently from different threads (read on the receive
thread, write on yours): protect any shared transport state with your own lock. The example in
§4.16 shows this.

### 4.9 Errors

| code | meaning | what to do |
|---|---|---|
| `MODEM_OK` (0) | success | — |
| `MODEM_ERR_CONFIG` (-1) | profile not defined by the standard | fix the profile; do not retry |
| `MODEM_ERR_TX` (-2) | the radio/transport failed to send | check the radio link, then retry the burst |
| `MODEM_ERR_BUSY` (-3) | a transmission is already running | serialise your calls, then retry |
| `MODEM_ERR_STATE` (-4) | called out of order (e.g. transmit before configure) | fix the call sequence |

`modem.error_text(code)` returns a static string. `last_error()` holds the most recent.

### 4.10 Custom sample I/O

```cpp
void modem.set_io(BlockModem::ReadFn read, BlockModem::WriteFn write);
// ReadFn:  int  (scmplx *out, int n)         // pull up to n samples; 0 when none
// WriteFn: void (const scmplx *samples, int n)  // the transmitter's samples
```

- Format: shaped baseband I/Q, `short` per component, at `modem_rate()` samples per second.
  `modem_rate()` is the waveform's symbol rate times the receiver's samples per symbol
  (48,000 at 3 kHz).
- `R-15` The samples you supply are the *modulated* waveform's samples: if your transport
  starts at RF, down-convert, filter and resample to `modem_rate()` yourself (or use the radio
  build, which does it).
- `R-16` `ReadFn` returning 0 is "no samples yet", not an error. The receive service treats
  repeated empty reads as a dry channel after 150 ms and pads accordingly; returning 0 while
  a burst is still arriving will break it. Block in your transport (with a timeout) rather than
  busy-returning 0.
- `R-17` Your transport must not reorder or drop samples. If you need buffering, use
  `BlockModem::start_reader()` (a bounded ring, eight seconds at 48 kHz) and monitor
  `ring_drops()`.

### 4.11 Timing

- One block at 3 kHz lasts from about 0.11 s (waveform 3, ultra-short) to about 10.2 s
  (waveform 1, long interleaver). Query `block_samples() / modem_rate()` for the exact figure.
- `transmit_data()` blocks for that duration plus key-up and flush.
- The loopback example decodes one 3 kHz block in ~0.34 s of wall time.
- Receive latency is one block, because the interleaver must be filled before the decoder runs.
- `R-18` Size your ARQ timers from the block duration, not from a fixed constant.

### 4.12 The streaming surface (`BlockModem`)

Use this directly when you own the sample stream and want to control pacing:

```cpp
BlockModem m;
m.configure({3, 6, I_M, CK_7});
m.set_io(read, write);
m.start_reader();                                  // optional: bounded ring in front of the decoder
m.transmit_blocks(payload, false);                 // false: keep the carrier up for the next call
auto blk = m.receive_block(std::chrono::milliseconds(5000));
if (blk) use(blk->bytes, blk->profile);
```

- One preamble can be followed by any number of blocks (`transmit_blocks`), which is what the
  continuous/ARQ mode uses; `receive_block()` returns blocks as they decode, with the profile
  the receiver actually detected.
- `receive_block()` returns `std::nullopt` on timeout.
- `last_block_samples()` is the size of the block the receiver *detected*, which may differ
  from the configured profile: the receiver reads the mode from the preamble.
- `R-19` Do not call `transmit_block`/`transmit_blocks` concurrently with themselves; the
  transmit chain is single-instance.

### 4.13 Environment

| variable | default | effect |
|---|---|---|
| `SMODEM_TX_IP`, `SMODEM_RX_IP`, `SMODEM_RADIO_IP` | `10.168.1.33`, `10.168.1.23` | Radioberry boards (radio build only) |
| `SMODEM_RADIO_MODEL` | `radioberry` | `radioberry` or `hermeslite2`: selects the drive/gain limits and defaults |
| `SMODEM_RADIO_PORT` | `1024` | Radioberry daemon UDP port, both boards |
| `SMODEM_TX_PORT`, `SMODEM_RX_PORT` | `SMODEM_RADIO_PORT` | per-board UDP port overrides |
| `SMODEM_RADIO_FREQ` | `14e6` | dial frequency, Hz |
| `SMODEM_RADIO_DRIVE` | `0x40` | transmit PA drive |
| `SMODEM_RADIO_GAIN` | `0x60` | receive gain |
| `SMODEM_RADIO_RATE` | `48000` | ADC rate: 48/96/192/384 kSa/s |
| `SMODEM_RADIO_KEYUP` | `600` | key-up settling, ms |
| `SMODEM_RADIO_LEVEL` | `1.0` | transmit level scale |
| `SMODEM_SUBCARRIER_HZ` | per rate plan | override the audio sub-carrier |
| `SMODEM_TXDUMP`, `SMODEM_RXDUMP` | unset | write raw samples to a file |
| `SMODEM_NO_READER` | unset | disable `BlockModem`'s reader thread |
| `SMODEM_BLOCK_DEBUG` | unset | per-attempt receive trace |
| `SMODEM_DEBUG` | unset | configuration prints (e.g. symbol/block sizes) |
| `SMODEM_TX_2SPS` | unset | transmit at 2 samples/symbol (bench only) |
| `SMODEM_VITERBI_NO_CLOSE` | unset | leave the Viterbi trellis open (bench only) |

### 4.14 CLI bring-up

```sh
./bin/smodem                    # then: freq 14074000 / drive 64 / gain 96 /
                                #       tx 3 6              (transmit waveform 6 at 3 kHz)
                                #       rx 3 20             (capture 20 s and decode)
                                #       txrx 3 6 30         (loopback over the air)
                                #       soak 3 6 10 30      (repeat and aggregate BER)
```

The CLI is a bench tool: it uses the legacy single-burst API and prints diagnostics to stdout.
Do not wrap it in production.

### 4.15 Radio requirements

- Radioberry boards with the daemon reachable on the configured IPs, or your own transport via
  `set_io`.
- Half duplex: the modem keys/unkeys. Allow for the radio's key-up settling
  (`SMODEM_RADIO_KEYUP`, 600 ms) — it is inserted before the preamble.
- The transmit drive and receive gain are static settings; there is **no AGC** in this code.
  If your radio has an AGC, choose a slow setting: fast AGC on a QAM waveform distorts the
  envelope.
- The receiver expects the signal centred at the sub-carrier the rate plan chooses (1,800 Hz
  for an audio-band interface at 3 kHz; 0 for a direct SDR stream). Mismatches of tens of hertz
  are tracked; beyond ±37 Hz the carrier estimator aliases (§5).

### 4.15.1 Radioberry UDP configuration

The radio is HPSDR Protocol 1 over UDP.  Each board runs a daemon on the configured address
and port; the modem opens a **connected** UDP socket per board (the kernel then filters replies
from any other peer), sets a 4 MB receive buffer, and uses a 100 ms receive timeout so a
blocked read can be cancelled.

- **Port:** 1024 by default (`RB_DEFAULT_PORT` in `radioberry/radioberry.h`).  Set
  `SMODEM_RADIO_PORT`, or `SMODEM_TX_PORT` / `SMODEM_RX_PORT` for one board each.
- **Datagrams:** fixed at 1032 bytes: an 8-byte header and two 512-byte frames of 63 samples
  each, i.e. 126 samples per packet, 8 bytes per complex sample (16-bit I and Q).
- **ADC rate:** 48000, 96000, 192000 or 384000 only (`SMODEM_RADIO_RATE`, default 48000).
  The modem's own rate is set from the bandwidth; the radio layer resamples between them.
- **Discovery:** `rb_discover()` sends a single request and waits 500 ms; the example prints
  the reply (board id, gateware version, number of receivers) before opening the modem.
- **Half duplex:** transmitting means not receiving.  The example therefore needs two boards,
  or a single board that is not itself the receiver.

The example, `examples/radio_demo.cpp`:

```sh
SMODEM_TX_IP=10.168.1.33 SMODEM_RX_IP=10.168.1.23 SMODEM_RADIO_FREQ=14074000 \
    make RADIO=1 demo-radio
```

```
radio: tx 10.168.1.33:1024, rx 10.168.1.23:1024, rate 48000 Hz, dial 14000000 Hz
protocol 1: 1032-byte datagrams, 126 samples per packet
discovery: tx board 10.168.1.33, gateware 73.4, board id 0x06, 4 receivers
sent 6144 bits (768 bytes), decoded 768 bytes in 4530 ms, DCD 0 -> PASS
```

`SMODEM_DEBUG=1` adds the radio layer's configuration line, the per-burst sample peak and the
clip count — useful for setting the drive so peaks sit a few dB below full scale.

`R-20` Do not exceed what the gateware can transmit: the transmit DUC plays at 48 kSa/s
whatever the rate word says, so waveforms **wider than 24 kHz can be received but not
transmitted** on this daemon (see `smodem/radio.h`).  Use a 96/192/384 kSa/s rate for receive
and keep the transmit bandwidth at 24 kHz or less.

#### Other Hermes-class radios: the Hermes-Lite 2

**Yes, it speaks the same protocol.**  The Hermes-Lite 2 and the Radioberry are both Hermes-class
boards using **HPSDR Protocol 1**: identical discovery reply (board id `0x06`), identical
1032-byte datagram layout, the same four sample rates, and the same standard registers for rate
(`0x00`), NCO (`0x01`/`0x02`), PTT (the C0 bit), drive (`0x09`) and gain (`0x0a`).  The signal
path in this tree is therefore board-agnostic.

What the option changes, `SMODEM_RADIO_MODEL=hermeslite2`:

- **Drive and gain limits.**  On the Radioberry these are 8-bit words the daemon accepts whole
  (bench values `0x40` and `0x60`).  On the HL2 the top byte of `0x09` is its TX attenuation
  and `0x0a` its LNA/step attenuator, `0..31`, so the same numbers would be out of range.  The
  profile sets ranges `0..63` and `0..31` with defaults 32 and 16, and clamps an out-of-range
  `SMODEM_RADIO_DRIVE`/`SMODEM_RADIO_GAIN` with a warning instead of writing it.
- Nothing else.  Rate, frequency, PTT, key-up and the sample format are unchanged.

What it does **not** do, because Protocol 1 does not standardise it:

- **Band filters.**  The HL2's bandpass filter board (and any Alex-style switching) is
  controlled by I2C/extra registers that this library does not write; it writes only the
  standard `0x08` receive low-pass.  Select the band filter with whichever software normally
  drives your HL2, or expect reduced performance/overload outside the default band.
- **PA enable and per-band drive.**  The HL2's PA and its per-band levels are the host's
  business; set `SMODEM_RADIO_DRIVE` per band, and use the `SMODEM_DEBUG` peak/clip report to
  keep peaks a few dB below full scale.
- **Auto-detection.**  Both boards identify as `0x06`, so the model must be chosen explicitly.

**Status.**  No HL2 hardware was available here, so the profile is *not* tested on an HL2.  It
was exercised on the bench Radioberrys: the HL2 profile's register values are accepted and a
block decodes (with `SMODEM_RADIO_GAIN=31 SMODEM_RADIO_DRIVE=63`).  That shows the code path is
sound; it does not show the HL2 is calibrated.  First things to check on an HL2 are the
discovery reply (`make RADIO=1 demo-radio` prints it), an RX gain sweep, the TX drive/peak, and
the band filter.

The transmit limit in `R-20` applies to the HL2 as well: Protocol 1's transmit DUC plays at
48 kSa/s, so transmit bandwidths are limited to 24 kHz there too.

### 4.16 The complete example

```cpp
#include "block/modem.h"
// ... standard headers ...

int main()
{
    Modem modem;
    ModemConfig cfg;                 // 3 kHz, waveform 6, I_M, K=7
    if (modem.configure(cfg) != MODEM_OK) return 1;

    std::mutex mu; std::condition_variable cv; std::deque<scmplx> q;
    modem.set_io(
        [&](scmplx *out, int n) -> int {          // receive: pull captured samples
            std::unique_lock<std::mutex> lk(mu);
            cv.wait_for(lk, std::chrono::milliseconds(100),
                        [&] { return !q.empty() || !modem.receiving(); });
            int k = 0;
            while (k < n && !q.empty()) { out[k++] = q.front(); q.pop_front(); }
            return k;
        },
        [&](const scmplx *s, int n) {              // transmit: capture the samples
            std::lock_guard<std::mutex> lk(mu);
            for (int i = 0; i < n; i++) q.push_back(s[i]);
            cv.notify_one();
        });
    modem.set_data_callback([&](const uint8_t *bits, size_t nbits) { /* whole block */ });
    modem.start_receive();
    modem.transmit_data(payload, payload_bytes * 8);   // blocks until sent
    // ... wait for the callback ...
    modem.stop_receive();
}
```

Full source with the payload check: `examples/loopback_demo.cpp`; `make demo` runs it.

---

## 5. What is proven, and what is not

Measured, with the method in `PERFORMANCE.md`:

- **AWGN, 3 kHz:** the required SNR is met at every interleaver for waveforms 4, 5, 6, 7, 10,
  11, 12 and 13; waveforms 1, 2, 3, 8 and 9 are within about 3 dB of it; waveform 0 does not
  reach it (see the table in `PERFORMANCE.md`).  The ideal-receiver reference
  (`bench/wn0_ideal.py`) shows the waveform-0 requirement itself is achievable with ~2.5 dB of
  margin, so the shortfall is implementation, not specification.
- **Poor channel (2 paths, 2 ms, 1 Hz):** met only by waveform 1; the rest are 2–10 dB short,
  with 64QAM/256QAM limited by equaliser accuracy and waveform 0 by preamble acquisition.
- **Static multipath (Table D-LXV):** waveforms up to 16QAM decode; 32QAM is marginal and
  64QAM is roughly 10 dB short of the linear-MMSE bound on the 4.5 ms profile.  Waveform 0
  works once the rake and decision-directed tracking are enabled.
- **A real radio link:** 12- and 24-block bursts decode with zero bit errors on the bench.

Not proven, and not to be assumed:

- **Conformance at 1e-5 over 60 minutes / 5 hours** — the measurements here are short samples.
- **Carrier offsets beyond ±37 Hz** — the estimator aliases; the standard's Doppler tests use
  ±75 Hz.
- **Bandwidths other than 3 kHz** — implemented and self-consistent, but not measured to the
  same depth.
- **Multiple modem instances in one process** — not supported (`R-1`).
- **The socket interface** — specified, not implemented.

---

## 6. Machine-readable appendix

### 6.1 Configuration schema

```json
{
  "bandwidth_khz":     {"type": "integer", "enum": [3,6,9,12,15,18,21,24,30,36,42,48]},
  "waveform_id":       {"type": "integer", "minimum": 0, "maximum": 13},
  "interleaver":       {"type": "string", "enum": ["I_US", "I_S", "I_M", "I_L"]},
  "constraint_length": {"type": "integer", "enum": [7, 9]}
}
```

Validity is the conjunction of §4.2's rules. In C++ the fields are plain `int`s; the enums
`Ilen` and `Ck` are `0..3` and `0..1`.

### 6.2 Message callbacks

```json
{
  "data": {"signature": "void(const uint8_t *bits, size_t nbits)",
           "nbits": "block_bits()", "bit_order": "MSB-first",
           "thread": "receive", "must_not": ["block", "call modem methods"]},
  "dcd":  {"signature": "void(bool dcd)", "thread": "receive",
           "semantics": "true when blocks decode; drops after ~1.5 block periods"}
}
```

### 6.3 API symbol table

| symbol | signature | blocks? | thread |
|---|---|---|---|
| `configure` | `int(const ModemConfig&)` | no | caller |
| `transmit_data` | `long(const uint8_t*, size_t)` | **yes** | caller |
| `start_receive` | `void()` | no | caller |
| `stop_receive` | `void()` | yes (joins) | caller |
| `set_data_callback` | `void(DataFn)` | no | caller |
| `set_dcd_callback` | `void(DcdFn)` | no | caller |
| `set_io` | `void(ReadFn, WriteFn)` | no | caller |
| `dcd` | `bool() const` | no | any |
| `block_bits` | `size_t() const` | no | any |
| `modem_rate` | `int() const` | no | any |
| `block_samples` | `int() const` | no | any |
| `last_error`, `error_text` | `int()`, `const char*(int)` | no | any |

### 6.4 Error codes

```json
{"MODEM_OK":0,"MODEM_ERR_CONFIG":-1,"MODEM_ERR_TX":-2,"MODEM_ERR_BUSY":-3,"MODEM_ERR_STATE":-4}
```

### 6.5 Integration checklist

An integration is correct when every line is true. Each maps to a rule or section.

- [ ] One `Modem` (or `BlockModem`) object per process. (`R-1`)
- [ ] `configure()` checked; `MODEM_ERR_CONFIG` treated as fatal. (`R-7`)
- [ ] `start_receive()` called before data is expected; `stop_receive()` before teardown.
      (`R-2`, `R-9`)
- [ ] Callbacks only copy or enqueue; no modem calls, no blocking. (`R-3`, `R-11`)
- [ ] Receive buffers sized from `block_bits()`, and the block treated as whole. (`R-4`, `R-8`)
- [ ] Framing/length/CRC carried by your own protocol. (`R-12`)
- [ ] Transmit calls serialised; `MODEM_ERR_BUSY` retried. (`R-19`, §4.5)
- [ ] `transmit_data` given the exact bit count, not pre-padded. (`R-10`)
- [ ] Sample transport delivers shaped, 16-bit, `modem_rate()` samples, in order, and blocks
      rather than returning 0 mid-burst. (`R-6`, `R-15`, `R-16`, `R-17`)
- [ ] Shared transport state protected (read and write on different threads). (`R-14`)
- [ ] DCD used for presence/timers, not as a per-bit carrier detect. (`R-13`)
- [ ] ARQ timers sized from `block_samples()/modem_rate()`. (`R-18`)
- [ ] No assumption of AGC, and a slow AGC if the radio has one. (§4.15)
- [ ] Radio: UDP port and ADC rate configured; transmit bandwidth within what the gateware can
      play (≤ 24 kHz); two boards for a full link. (`R-20`, §4.15.1)
- [ ] Carrier offset within ±37 Hz, or the link budget accounts for acquisition loss. (§5)

### 6.6 Document to code map

| topic | source of truth |
|---|---|
| public API | `smodem/block/modem.h`, `smodem/block/block_modem.h` |
| profile validity | `smodem/modem.cpp` (`modem_verify_params`) |
| mode tables, block sizes | `smodem/ctabs.cpp` (`iinfo`, `brate`, `symsz`) |
| preamble, equaliser, demodulation | `smodem/appd_rx.cpp` |
| front end and rate plan | `smodem/rx_preprocess.cpp`, `smodem/rate_plan.cpp` |
| radio control | `smodem/radio.cpp`, `smodem/radio.h` |
| radio library, protocol 1, ports | `radioberry/radioberry.h`, `radioberry/radioberry.c` |
| runnable examples | `examples/loopback_demo.cpp`, `examples/radio_demo.cpp` |
| socket protocol (design) | `MODEM-DLL-SOCKET-SPEC.md` |
| measured performance, gaps | `PERFORMANCE.md`, `bench/` |
| legacy, off-path code | `LEGACY.md` |
| conformance notes and tables | `MODEM-INTERFACE.md`, `PORTING.md` |

---

## 7. Change policy

The in-process API is pre-1.0: field names, signatures and error values may change, and when
they do this document changes in the same commit. The socket protocol is unimplemented and
therefore free to change until a daemon exists. If you need a guarantee, pin a commit.
