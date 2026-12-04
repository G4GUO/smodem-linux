# Streaming modem completion plan — smodem-linux

**Target:** `G4GUO/smodem-linux`, baseline commit `e9e26e4`.
**Purpose:** turn the current single-block, offline-capture modem into a continuously running receiver/transmitter that the STANAG 5066 ARQ stack can use.
**Status:** implementation plan. No modem or ARQ source has been changed by this document.
**Rule:** do not push to GitHub, and do not claim the modem is “working” or “streaming”, until every gate in this plan passes with logs.

---

## 0. Read this first

The current code is **not** a working streaming modem. It has:

- a working single-block transmit chain;
- a working **offline** single-block receive path (`rx` / `txrx` capture → `control_rx()` → `appd_rx_process()`);
- a **free-running receive skeleton** (`rx_pre_samples()` calls `rx_stage_a()` for every sample), but:
  - `rx_detect_preamble()` always returns `false`;
  - `rx_stage_a()`’s `STATE_FRAME` path only adjusts phase/magnitude;
  - `rx_frame.cpp` does not demodulate or output bits;
  - `rx_demod.cpp` is also incomplete (several modulations produce no LLRs).
- multi-block **transmit** support in `tx_data()`, but a trailing partial block is not encoded;
- no socket/daemon interface.

The earlier README on-air claims are consistent with the **single-block offline path**, not with a working continuous receiver. Do not treat them as proof of streaming.

### Definition of done

A minimum viable streaming modem must:

1. Run a receive worker continuously, with no external “capture one burst” command per block.
2. Accept a block/burst request, transmit it, and signal completion.
3. Decode consecutive interleaver blocks and emit decoded bytes in order.
4. Survive a 30-minute loopback and a 30-minute two-radio run without lost or duplicated blocks.
5. Provide a stable C++ API that the ARQ layer can call, before any socket/CLI work.

A **first working version may use one preamble per interleaver block**. That is a valid streaming service, but its preamble overhead must be measured. If the overhead is unacceptable, a second phase removes the per-block preamble by implementing continuous multi-block decoding.

---

## 1. Gate 0 — freeze the baseline

1. Work on a local branch, for example:
   ```sh
   git switch -c streaming-modem
   ```
2. Build with and without the radio:
   ```sh
   cmake -S . -B build -G Ninja -DSMODEM_RADIO=ON
   cmake --build build
   cmake -S . -B build-noradio -G Ninja -DSMODEM_RADIO=OFF
   cmake --build build-noradio
   ```
3. Run the existing tests:
   ```sh
   make sampletest
   make controltest
   make symtest
   make fectest
   make eqtest
   ```
4. Record the exact commands and results in `STREAMING-LOG.md`.
5. Do not “fix” unrelated DSP faults first. `FAULTS_FOUND.md` is a historical note; only address an item if a gate below reproduces it.

**Gate 0 pass:** both builds succeed; existing tests pass or their known failures are documented before any change.

---

## 2. Gate 1 — reproduce the single-block path

This establishes the only receive path that currently works.

### 2.1 Loopback

Use `tests/control_test.cpp` as the template. It already:

- transmits one block with `control_tx()`;
- captures samples with `tx_sample_hook`;
- feeds them through `rx_pre_samples()` with `rx_stage2_hook`;
- decodes with `control_rx()` and compares bits.

Run it. Add a short log line per mode with `bw`, `wn`, `ilen`, bytes, errors.

### 2.2 Two radios

Run one process on each host. Example, assuming `.33` transmits and `.23` receives:

```sh
# On 10.168.1.33
SMODEM_RADIO_IP=10.168.1.33 ./build/smodem -c "tx 3 6 2"

# On 10.168.1.23
SMODEM_RADIO_IP=10.168.1.23 ./build/smodem -c "rx 3 20"
```

Use the actual interfaces and addresses for the bench. Capture both logs and the `rx:` output. Repeat at 3, 12 and 24 kHz with a valid WID.

**Gate 1 pass:** at least 20 consecutive single-block transmissions at 3 kHz decode with zero bit errors using the offline path. If this fails, stop and fix the single-block path first; streaming cannot be debugged on top of a broken baseline.

---

## 3. Gate 2 — prove what multi-block reception can do

Create `tests/block_loopback.cpp` using `tests/control_test.cpp` as the template.

### 3.1 One preamble, N blocks

1. Choose a profile, for example 3 kHz / WID 6 / medium interleaver.
2. Compute `block_bytes = iinfo[bw][wn][ilen].n_in_bits / 8`.
3. Build a payload of `3 * block_bytes` bytes.
4. Call:
   ```cpp
   tx_preamble();
   tx_data_reset();
   tx_data(payload.data(), (int)payload.size());
   tx_flush();
   ```
   This emits **one preamble and three blocks**.
5. Capture the samples, feed them through `rx_pre_samples()`, and call `appd_rx_process()` on the capture.
6. Record how many blocks/bytes were decoded and whether blocks 2 and 3 are present.

Expected result: `appd_rx_process()` decodes the first block only. If it by some chance decodes all three, document exactly how and skip the per-block preamble workaround.

### 3.2 One preamble per block

1. Split the payload into `block_bytes` chunks, zero-pad the last.
2. For each chunk, call `control_tx_ilen(bw, wn, ilen, chunk, block_bytes)` and capture the audio.
3. Concatenate the captures.
4. Decode each block with `appd_rx_process()` on a window starting at the corresponding preamble.

Expected result: all blocks decode, at the cost of a preamble per block.

### 3.3 Decision

- If 3.1 works, use **one preamble per burst** and proceed to continuous multi-block.
- If only 3.2 works, use **one preamble per block** for the first streaming service. Record the overhead:

  ```text
  preamble_ms = (capture_samples before first data frame) / sample_rate
  block_ms    = block_bytes * 8 / user_bit_rate
  overhead    = preamble_ms / (preamble_ms + block_ms)
  ```

  At 3 kHz short (192-byte block, 480 ms) a 240 ms preamble is about 33% overhead. At 24 kHz short the overhead is much smaller. This is a design trade, not a bug.

**Gate 2 pass:** a documented, reproducible answer to “can the current decoder handle one-preamble multi-block?” and a chosen v1 strategy.

---

## 4. Gate 3 — add a block timing/consumed-samples API

The streaming worker must know how much input a decode consumed.

1. Add a new function, leaving the old signature intact:
   ```cpp
   bool appd_rx_process_ex(const fcmplx* s, int len,
                           MConfig& cfg_out, int& bits_out,
                           int& start_sample, int& consumed_samples);
   ```
2. Implement it as a thin wrapper around the existing `appd_rx_process()` logic. Refactor the body only enough to return:
   - `start_sample`: the sample index where the selected preamble starts;
   - `consumed_samples`: preamble + decoded frames, or the exact index after the last decoded sample.
3. Add `appd_rx_block_samples(MConfig)` if a table-based estimate is easier. It should return the expected data-block sample count from `iinfo[].n_frames`, `usym`, `create_mini_probe()`, and `appd_rx_get_sps()`.
4. Add a unit test that checks `start_sample`/`consumed_samples` against a known capture and that consecutive calls on a two-block capture advance without overlap.

**Gate 3 pass:** a two-block capture can be decoded as two non-overlapping `appd_rx_process_ex()` calls with exact byte output.

---

## 5. Gate 4 — implement the block streaming service

Add a new module under `smodem/stream/` or `smodem/block/`; do not put it in `smodem.cpp`.

### 5.1 API

```cpp
struct BlockProfile {
    int bandwidth_khz;
    int waveform_id;
    int interleaver;      // I_US, I_S, I_M, I_L
    int constraint_length; // CK_7 or CK_9
};

struct RxBlock {
    BlockProfile profile;
    std::vector<uint8_t> bytes;
    uint64_t timestamp_ns;
    int snr_db_x10;
};

class BlockModem {
public:
    bool configure(const BlockProfile& profile);
    bool transmit_block(const std::vector<uint8_t>& block, bool end_of_burst);
    std::optional<RxBlock> receive_block(std::chrono::milliseconds timeout);
};
```

For v1, `block.size()` must equal `block_bytes`; zero-pad before calling. The service may expose `block_bytes()` so the caller can pad.

### 5.2 Transmit

- `transmit_block()` calls `control_tx_ilen()` once for the block.
- Keep PTT keyed across consecutive blocks in one burst. Do not call `radioberry_got_to_receive()` between blocks.
- Unkey only at `end_of_burst` or on error.
- After the last block, wait for the radio’s drain interval, then signal completion.
- If a trailing block is short, zero-pad it to `block_bytes`; `tx_data()` does not encode a partial block.
- Do not call `control_tx_ilen()` once per block if you are trying to send one continuous burst; that adds a preamble per block. For v1, one preamble per block is acceptable; make it explicit.

### 5.3 Receive

- Capture one block window plus preamble and margin.
- Call `appd_rx_process_ex()`.
- Emit `RxBlock` with the decoded bytes and detected profile.
- Advance the capture buffer by `consumed_samples`.
- On no-decode, advance by a bounded amount and retry; do not spin at 100% CPU.

### 5.4 Test

Add `tests/block_service_test.cpp`:

- loopback: TX block → capture → RX block, 100 iterations;
- byte-exact payload comparison;
- profiles: 3 kHz WID 6 medium, 12 kHz WID 8 short, 24 kHz WID 11 short;
- report block time, decode time, and preamble overhead.

**Gate 4 pass:** 100 consecutive blocks, no lost or duplicated blocks, byte-exact, in loopback.

---

## 6. Gate 5 — continuous receive worker

Now make it run without an external `rx` command.

1. Add `RxWorker` with:
   - a radio-read thread;
   - a sample ring buffer at the modem rate;
   - `rx_pre_samples()` to get `sps` samples;
   - a decode loop calling `appd_rx_process_ex()` on the buffer;
   - a callback/queue of `RxBlock`.
2. For v1 (one preamble per block), the worker can search for a preamble or use an energy gate plus the known block+preamble duration.
3. For one-preamble multi-block (if Gate 2.1 passed), the worker must continue through the block without re-acquiring.
4. Add counters: samples in, blocks decoded, decode failures, queue depth, dropped blocks, overruns.
5. Add a bounded queue. If the consumer falls behind, report a drop; do not grow memory without limit.

Test with the loopback sample source first, then the radio. For the radio, use a known transmitter and capture a 10-minute run.

**Gate 5 pass:** 10 minutes of continuous reception, no lost blocks, bounded memory, no PTT/decode deadlock.

---

## 7. Gate 6 — ARQ integration

Only after Gate 5.

1. Add a `DpduStreamDecoder` to `s5066` that retains partial D_PDUs across `on_modem_bytes()` calls. Test splitting one D_PDU across two, three, and byte-at-a-time calls.
2. Add an in-process `BlockModemPort` that implements `IModemPort` over `BlockModem`; no socket yet.
3. Wire:
   - `BlockModemPort::transmit(TxBurst)` → one or more `transmit_block()` calls;
   - `on_transmit_complete()` after the final block drains;
   - `poll_decoded()` → `receive_block()` bytes;
   - `set_profile()` → `configure()`.
4. Run the ARQ CLI simulator against the block service, then a two-process loopback.

**Gate 6 pass:** a 100 kB ARQ transfer over the block service completes with 0 errors and correct retransmission behavior under 1–5% block loss.

---

## 8. Gate 7 — socket daemon and CLI

Do this only after the modem works in-process.

1. Add `smodemd` using the UNIX `SOCK_STREAM` protocol in the design study (`smodem_interface_design.pdf`).
2. Implement `TX_BURST`, `TX_DONE`, `RX_BURST`, `SET_PROFILE`, `STATUS`, `PING`.
3. Add `SocketModemPort` to `s5066` and `--modem unix:...` to the CLI.
4. Keep the current loopback simulator for protocol-only testing.

**Gate 7 pass:** the CLI sends and receives through `smodemd`; `TX_DONE` starts the ARQ ACK timer; a 10-minute run has no framing or socket errors.

---

## 9. Gate 8 — two-radio acceptance

On `.23` and `.33`, with logs:

1. Single-block, 3 kHz, 20 bursts, zero errors.
2. Multi-block, one preamble per block, 100 blocks, zero errors.
3. Multi-block, one preamble per burst, if Gate 2.1 passed.
4. 3, 12 and 24 kHz; WID 1, 5, 8, 10, 12 as supported.
5. Long interleaver at 3 kHz; measure latency and block loss.
6. 30-minute soak with ARQ traffic and retransmissions.
7. PTT/turnaround measurements: `TX_DONE` timestamp vs actual RF end.

Record:

```text
date, host, profile, interleaver, blocks, bytes, errors,
preamble_ms, block_ms, decode_ms, rssi/snr if available
```

**Gate 8 pass:** 30 minutes, zero lost/duplicated blocks, logs committed to the branch (not pushed) and reviewed.

---

## 10. Stop conditions and non-goals

Stop and report, rather than improvise, if:

- Gate 1 fails: the single-block path is not trustworthy.
- Gate 2 shows one-preamble multi-block cannot be decoded and the per-block preamble overhead is unacceptable for the target link.
- Gate 5 cannot keep up with the sample rate without unbounded queues.
- The radio layer cannot keep PTT up across blocks.
- The 48 kHz transmit limitation blocks the intended mode.

Non-goals for this plan:

- Rebuilding the entire `rx_stage_a`/`rx_demod` legacy state machine as the first step.
- The socket protocol before the in-process block service works.
- Full STANAG 5066 CAS/SIS/ALE.
- Changing the waveform DSP.

The legacy `rx_stage_a` path is a **skeleton**, not a shortcut. It has several independent gaps (`rx_detect_preamble`, `rx_frame`, `rx_demod`). Use the proven `appd_rx_process()` per block first; only port the full demodulator into a streaming state machine if the preamble overhead is unacceptable.

---

## 11. File map

| Work | File / function |
|---|---|
| Single-block offline reference | `smodem/smodem.cpp` `do_rx()`; `smodem/control.cpp` `control_rx()`; `smodem/appd_rx.cpp` `appd_rx_process()` |
| TX block emission | `smodem/control.cpp` `control_tx_ilen()`; `smodem/tx_data.cpp` `tx_data()` |
| Partial-block behavior | `smodem/tx_data.cpp`; `smodem/transmit.cpp` `tx_flush()` |
| Free-running skeleton | `smodem/rx_preprocess.cpp` `rx_pre_samples()`; `smodem/rx_stage_a.cpp`; `smodem/rx_frame.cpp`; `smodem/rx_demod.cpp` |
| PTT/radio | `smodem/radio.cpp` `radioberry_got_to_transmit()`, `radioberry_transmit_samples()`, `radioberry_got_to_receive()` |
| Block sizes | `smodem/ctabs.cpp` `iinfo[12][14][4]` |
| Loopback template | `tests/control_test.cpp`, `tests/sample_loopback.cpp` |
| Build | `CMakeLists.txt`, `Makefile`; add new test targets |

---

## 12. First commands for the next session

```sh
cd /home/hermes/deepseek-harness/.work/smodem-linux
git status --short --branch
git switch -c streaming-modem
cmake -S . -B build -G Ninja -DSMODEM_RADIO=ON
cmake --build build
make sampletest
make controltest
```

Then start at Gate 1 and do not move on until it passes.

---

## 13. Deliverable checklist

- [ ] Gate 0 logs and clean build
- [ ] Gate 1 single-block on-air log
- [ ] Gate 2 multi-block loopback results and decision
- [ ] Gate 3 consumed-sample API and test
- [ ] Gate 4 block service and 100-block test
- [ ] Gate 5 continuous RX 10-minute test
- [ ] Gate 6 ARQ 100 kB transfer
- [ ] Gate 7 socket/CLI transfer
- [ ] Gate 8 two-radio 30-minute soak
- [ ] README status corrected to match evidence
- [ ] No push until the user reviews the logs

---

*This plan is intentionally conservative. The current code has a working single-block bench path; the streaming path is unfinished. Complete and measure the modem before resuming ARQ integration.*
