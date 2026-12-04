# Modem ↔ data-link-layer interface specification

## UNIX domain socket protocol for `smodemd`

**Version:** 1.0  
**Date:** 4 December 2026  
**Status:** interface specification; implementation-independent.  
**Applies to:** the `smodemd` modem service and the STANAG 5066 ARQ/data-link layer (`s5066`).  
**Transport:** UNIX domain `SOCK_STREAM` only in version 1. TCP is out of scope; the same framing may be reused later.

---

## 1. Purpose and scope

This specification defines how the **data link layer (DLL)** and the **modem service** exchange data and control messages over a local UNIX domain socket.

The DLL owns:

- D_PDU framing and parsing;
- ARQ windows, ACK/retransmission, resets;
- C_PDU segmentation/reassembly;
- rate selection policy;
- application/SIS interfaces.

The modem owns:

- radio open/close, frequency, drive/gain;
- PTT and half-duplex scheduling;
- 110D preamble, FEC, interleaving, mini-probes;
- conversion between the DLL byte stream and interleaver blocks;
- decoding and bit-to-byte packing.

The DLL **shall not** parse 110D blocks. The modem **shall not** parse D_PDUs. The boundary is an opaque D_PDU byte stream plus control parameters.

### 1.1 Definitions

| Term | Meaning |
|---|---|
| DLL | Data link layer; the STANAG 5066 ARQ stack |
| Modem | `smodemd`, the process that owns the radio and DSP |
| Controller | The single client allowed to transmit, capture, set profile, and receive RX data |
| Observer | A client allowed to read status/ping but not transmit or receive D_PDU data |
| Block | One 110D interleaver block; its byte size depends on bandwidth, WID and interleaver |
| Burst | One or more consecutive modem blocks emitted under one PTT interval |
| D_PDU stream | Opaque bytes supplied by the DLL; the modem pads/splits them into blocks |

---

## 2. Socket and process model

### 2.1 Endpoint

| Property | Value |
|---|---|
| Address family | `AF_UNIX` |
| Socket type | `SOCK_STREAM` |
| Default path | `${XDG_RUNTIME_DIR}/smodem.sock` |
| Fallback path | `/run/s5066/smodem.sock` |
| Directory mode | `0750`, owner/group matching the radio service |
| Socket mode | `0660` |
| Max clients | 4 (one controller, up to three observers) |
| Framing | Length-prefixed binary frames (Section 3) |
| Byte order | All multi-byte fields are network byte order (big-endian) |

The server shall `unlink()` a stale socket path before binding only if no live listener owns it. It shall create the socket with `SOCK_CLOEXEC` and set `FD_CLOEXEC` on accepted descriptors.

### 2.2 Roles and multiple clients

The DLL connects as **controller**. A CLI may connect as **observer**, or as controller when the DLL is not running. Only one controller may exist per modem.

- A second controller connection shall receive `ERROR(ROLE_CONFLICT)` and be closed, or remain connected as observer if it requested that role.
- If the controller disconnects, the server returns to idle and may grant controller to a later connection.
- Observers receive `STATUS` and may `PING`; they shall not receive `RX_BURST` or send `TX_BURST`, `CAPTURE`, `SET_PROFILE`, `SET_RADIO`, or `RESET`.

### 2.3 Authentication

The server shall call `getsockopt(SO_PEERCRED)` on accept and compare the peer UID/GID against a configured allow-list. Unauthorized peers are closed before the handshake. The server shall log peer PID/UID/GID at connection and disconnect.

### 2.4 Lifecycle

1. Server binds/listens.
2. Client connects.
3. Client sends `HELLO_REQ`.
4. Server replies `HELLO_RSP` and grants a role.
5. Controller sends `SET_PROFILE`.
6. Server replies `PROFILE_RSP`.
7. Controller sends `TX_BURST` and/or receives `RX_BURST`.
8. `RESET`, disconnect, or process shutdown.
9. Server aborts any active TX/capture and returns the radio to receive on disconnect.

---

## 3. Framing

Every message is a 32-byte header followed by `payload_len` bytes.

| Offset | Size | Field | Notes |
|---:|---:|---|---|
| 0 | 4 | `magic` | `0x53353036` (`"S506"`) |
| 4 | 1 | `version_major` | `1` |
| 5 | 1 | `version_minor` | `0` |
| 6 | 2 | `type` | Message type; high bit set for responses/events |
| 8 | 2 | `flags` | Reserved; send 0, ignore unknown bits |
| 10 | 2 | `reserved` | 0 |
| 12 | 4 | `payload_len` | Bytes after the header; max 1,048,576 |
| 16 | 4 | `request_id` | Nonzero for requests; echoed in response; 0 for unsolicited events |
| 20 | 4 | `reserved2` | 0 |
| 24 | 8 | `timestamp_ns` | Monotonic ns; 0 if not applicable; server fills for events |
| 32 | `payload_len` | `payload` | Type-specific |

Rules:

- The receiver shall read exactly 32 bytes, validate `magic`, `version_major`, and `payload_len`, then read exactly `payload_len` bytes.
- A bad magic, bad major version, or oversized length is a framing error: send `ERROR(BAD_FRAME)` if possible, then close.
- Unknown message types are not framing errors: send `ERROR(UNKNOWN_TYPE)` and continue.
- Unknown flags are ignored.
- `request_id` shall be unique per controller connection while a request is outstanding; a value of 0 is reserved for events.
- The protocol is binary; no newline or text framing.

### 3.1 Proposed C++ header types (not wire layout)

Implementations shall serialize fields explicitly; do not `memcpy` a C++ struct because padding and host endianness vary.

```cpp
namespace smodem::proto {

constexpr std::uint32_t kMagic = 0x53353036U;
constexpr std::uint16_t kVersionMajor = 1;
constexpr std::uint16_t kVersionMinor = 0;
constexpr std::uint32_t kMaxPayload = 1024U * 1024U;

enum class Type : std::uint16_t {
    HelloReq        = 0x0001,
    HelloRsp        = 0x8001,
    SetProfile      = 0x0002,
    ProfileRsp      = 0x8002,
    GetStatus       = 0x0003,
    Status          = 0x8003,
    TxBurst         = 0x0010,
    TxAccepted      = 0x8010,
    TxStarted       = 0x8011,
    TxDone          = 0x8012,
    TxError         = 0x8013,
    Capture         = 0x0020,
    CaptureAccepted = 0x8020,
    RxBurst         = 0x8021,
    RxError         = 0x8022,
    SetRadio        = 0x0030,
    RadioRsp        = 0x8030,
    Reset           = 0x0040,
    ResetRsp        = 0x8040,
    Ping            = 0x0050,
    Pong            = 0x8050,
    Error           = 0x80FF,
};

struct FrameHeader {
    std::uint32_t magic;
    std::uint8_t  version_major;
    std::uint8_t  version_minor;
    std::uint16_t type;
    std::uint16_t flags;
    std::uint16_t reserved;
    std::uint32_t payload_len;
    std::uint32_t request_id;
    std::uint32_t reserved2;
    std::uint64_t timestamp_ns;
};

} // namespace smodem::proto
```

---

## 4. Message catalogue

| Type | Name | Direction | Payload |
|---:|---|---|---|
| `0x0001` | `HELLO_REQ` | client → server | role, client kind, versions, name |
| `0x8001` | `HELLO_RSP` | server → client | status, granted role, capabilities |
| `0x0002` | `SET_PROFILE` | controller → server | bandwidth, WID, interleaver, K |
| `0x8002` | `PROFILE_RSP` | server → controller | status, effective profile, block size |
| `0x0003` | `GET_STATUS` | any → server | empty |
| `0x8003` | `STATUS` | server → client | state, queue, counters |
| `0x0010` | `TX_BURST` | controller → server | profile, EOT, D_PDU bytes |
| `0x8010` | `TX_ACCEPTED` | server → controller | queue position, blocks expected |
| `0x8011` | `TX_STARTED` | server → controller | start time, block count |
| `0x8012` | `TX_DONE` | server → controller | status, airtime, bytes, underruns |
| `0x8013` | `TX_ERROR` | server → controller | code, request id |
| `0x0020` | `CAPTURE` | controller → server | duration, profile |
| `0x8020` | `CAPTURE_ACCEPTED` | server → controller | expected duration |
| `0x8021` | `RX_BURST` | server → controller | detected profile, decoded bytes |
| `0x8022` | `RX_ERROR` | server → controller | code, message |
| `0x0030` | `SET_RADIO` | controller → server | frequency, drive, gain |
| `0x8030` | `RADIO_RSP` | server → controller | status, effective values |
| `0x0040` | `RESET` | controller → server | scope |
| `0x8040` | `RESET_RSP` | server → controller | status |
| `0x0050` | `PING` | any → server | empty |
| `0x8050` | `PONG` | server → client | empty |
| `0x80FF` | `ERROR` | server → client | code, message |

`RX_BURST` is unsolicited in streaming mode and is a response when `request_id` matches a `CAPTURE`.

---

## 5. Message payloads

### 5.1 HELLO_REQ

```
u8  requested_role       0 = controller, 1 = observer
u8  client_kind          0 = dll, 1 = cli, 2 = test
u16 client_version
u32 max_payload
u8  name_len             0..63
u8  name[name_len]
```

The client shall send its maximum acceptable payload. The server shall never send a larger frame.

### 5.2 HELLO_RSP

```
u8  status               0 = ok, 1 = role conflict, 2 = version mismatch, 3 = unauthorized
u8  granted_role         0 = controller, 1 = observer
u16 server_version
u32 max_payload
u32 capabilities         bit mask
u32 block_bytes          current profile block size, 0 if not configured
u16 profile_bw_khz
u8  profile_wid
u8  profile_il
u8  profile_k
u8  radio_open
u16 reserved
u64 server_start_ns
u8  name_len
u8  name[name_len]
```

Capabilities:

| Bit | Meaning |
|---:|---|
| 0 | Streaming RX available (`RX_BURST` unsolicited) |
| 1 | `CAPTURE` available |
| 2 | Multi-block TX supported |
| 3 | 48 kHz TX supported |
| 4 | Status events available |
| 5 | Radio control available |
| 6–31 | Reserved; send 0, ignore |

If `status != 0`, the server closes after sending the response.

### 5.3 SET_PROFILE

```
u16 bandwidth_khz         3, 6, 9, 12, 15, 18, 21, 24, 30, 36, 42, 48
u8  waveform_id           0..13
u8  interleaver           0 = US, 1 = S, 2 = M, 3 = L
u8  constraint_length     7 or 9
u8  flags                 reserved, 0
u16 reserved
```

Validation:

- WID 4 is invalid at 9 and 18 kHz.
- WID 13 is valid only at 3 kHz.
- WID 0 requires an interleaver other than US.
- The server shall reject unsupported combinations with `PROFILE_RSP(status=INVALID_PROFILE)`.

### 5.4 PROFILE_RSP

```
u8  status               0 = ok, 1 = invalid, 2 = unsupported, 3 = busy
u16 bandwidth_khz        effective
u8  waveform_id          effective
u8  interleaver          effective
u8  constraint_length    effective
u8  reserved
u32 block_bytes          iinfo[bw][wid][il].n_in_bits / 8
u32 max_payload
u16 reserved2
```

The controller shall use `block_bytes` to size its stream/segments if it wants block fitting. The modem pads the final partial block.

### 5.5 TX_BURST

```
u16 bandwidth_khz
u8  waveform_id
u8  interleaver
u8  constraint_length
u8  flags                bit0: request EOT; others reserved
u8  eot_half_seconds
u8  reserved[3]
u32 data_len
u8  data[data_len]       opaque D_PDU stream
```

Rules:

- `data_len` may be larger than one block; the modem pads to a whole number of blocks and emits them under one PTT interval.
- `data_len` shall not exceed the negotiated `max_payload` minus the payload header.
- The modem shall not parse D_PDUs.
- The controller shall send at most one outstanding `TX_BURST`; a second while `TX_ACTIVE` receives `TX_ERROR(BUSY)`.
- The modem shall zero-pad the final block; the DLL’s D_PDU parser ignores trailing padding after the last complete D_PDU.

### 5.6 TX_ACCEPTED

```
u32 queue_position       0 = will start immediately
u32 blocks_expected
u64 enqueue_ns
```

At most one burst is queued in version 1. A server may support a deeper queue, but the controller shall not rely on it.

### 5.7 TX_STARTED

```
u64 start_ns
u32 blocks
u16 bandwidth_khz
u8  waveform_id
u8  reserved
```

Sent after PTT is keyed and the first block is about to be emitted.

### 5.8 TX_DONE

```
u32 status               0 = ok, 1 = aborted, 2 = radio error, 3 = underrun
u32 blocks
u32 bytes
u32 underruns
u64 airtime_us
u64 start_ns
u64 end_ns
u32 reserved
```

`TX_DONE` shall be sent after the last block, PTT unkey, and the configured drain interval. The DLL starts its ACK timer on receipt of `TX_DONE`, not on `TX_BURST`.

### 5.9 TX_ERROR

```
u32 code
u32 request_id
u8  message_len
u8  message[message_len]
```

Codes: `BUSY`, `INVALID_PROFILE`, `NOT_CONFIGURED`, `TOO_LARGE`, `RADIO_ERROR`, `ABORTED`, `INTERNAL`.

### 5.10 CAPTURE

```
u32 duration_ms
u16 bandwidth_khz
u8  waveform_id
u8  interleaver
u8  constraint_length
u8  flags
u16 reserved
```

This is the compatibility path while continuous streaming RX is unavailable. The server arms the receiver for at most `duration_ms`, attempts one offline decode, and returns:

- `RX_BURST` with the same `request_id`, or
- `RX_ERROR(TIMEOUT)`.

Only one capture may be active. A `CAPTURE` while TX is active returns `RX_ERROR(BUSY)`.

### 5.11 RX_BURST

```
u16 bandwidth_khz       detected
u8  waveform_id         detected
u8  interleaver         detected
u8  constraint_length   detected
u8  flags               bit0 truncated, bit1 decode warning, bit2 quality warning
u16 reserved
u32 bit_count
u32 byte_count
u16 snr_db_x10          0xFFFF = unknown
u16 reserved2
u64 capture_start_ns
u8  data[byte_count]
```

Rules:

- Bits are packed MSB-first: bit 0 of the first byte is the first decoded bit.
- `bit_count` is the exact number of valid decoded bits; the last byte may contain padding.
- The DLL shall feed `data` to a **streaming D_PDU decoder** that retains partial D_PDUs across messages. It shall not assume one `RX_BURST` contains whole D_PDUs.
- `data` may contain one or more D_PDUs, or a fragment.
- The modem shall not insert or remove bytes inside the decoded stream.

### 5.12 RX_ERROR

```
u32 code
u32 request_id          0 for unsolicited events
u8  message_len
u8  message[message_len]
```

Codes: `TIMEOUT`, `NO_BURST`, `DECODE`, `CRC`, `OVERRUN`, `BUSY`, `ABORTED`, `RADIO_ERROR`.

### 5.13 GET_STATUS / STATUS

`STATUS` payload:

```
u8  state               0 = idle, 1 = rx, 2 = tx, 3 = capture, 4 = error
u8  radio_open
u16 queue_depth
u16 bandwidth_khz
u8  waveform_id
u8  interleaver
u8  constraint_length
u8  flags
u32 block_bytes
u64 tx_count
u64 rx_count
u64 decode_errors
u64 crc_errors
u64 overruns
u64 last_tx_ns
u64 last_rx_ns
u32 last_error
u32 reserved
```

`STATUS` is a response to `GET_STATUS`; observers may request it at a low rate (for example once per second).

### 5.14 SET_RADIO / RADIO_RSP

`SET_RADIO`:

```
u64 frequency_hz
u16 drive                0..255
u16 gain                 0..255
u16 level_x1000
u16 flags
```

`RADIO_RSP`:

```
u32 status
u64 frequency_hz
u16 drive
u16 gain
u16 level_x1000
u16 reserved
```

Controller only. A radio failure returns `status != 0` and leaves the connection alive.

### 5.15 RESET / RESET_RSP

`RESET`:

```
u32 scope                0 = queues, 1 = decoder, 2 = radio state, 3 = all
u32 flags
```

The server aborts any active TX or capture, flushes queues, returns to receive, and replies `RESET_RSP(status)`.

### 5.16 PING / PONG

Empty payload. Used for liveness. The server may close a connection that has been idle beyond a configured timeout.

---

## 6. State machine

### 6.1 Server connection states

| State | Entry | Allowed requests | Exit |
|---|---|---|---|
| `LISTEN` | process start | — | `accept` → `CONNECTED` |
| `CONNECTED` | accept | `HELLO_REQ` | `HELLO_RSP` → `READY` |
| `READY` | handshake | `SET_PROFILE`, `GET_STATUS`, `PING` | profile → `CONFIGURED`; disconnect → `LISTEN` |
| `CONFIGURED` | profile accepted | `TX_BURST`, `CAPTURE`, `SET_PROFILE`, `GET_STATUS`, `SET_RADIO`, `RESET` | TX → `TX_ACTIVE`; capture → `CAPTURE_ACTIVE` |
| `TX_ACTIVE` | TX accepted | `GET_STATUS`, `RESET` | `TX_DONE` → `CONFIGURED` |
| `CAPTURE_ACTIVE` | capture accepted | `GET_STATUS`, `RESET` | `RX_BURST`/`RX_ERROR` → `CONFIGURED` |
| `ERROR` | fatal I/O or radio failure | `GET_STATUS`, `RESET` | reset or disconnect |

### 6.2 Controller state machine

```
DISCONNECTED
  connect() -> CONNECTED
  HELLO_REQ -> HANDSHAKING
  HELLO_RSP(ok) -> READY
  SET_PROFILE -> CONFIGURING
  PROFILE_RSP(ok) -> CONFIGURED
  TX_BURST -> WAIT_TX_ACCEPTED
  TX_ACCEPTED -> WAIT_TX_DONE
  TX_DONE -> CONFIGURED
  CAPTURE -> WAIT_RX
  RX_BURST / RX_ERROR -> CONFIGURED
  RESET -> RESETTING
  RESET_RSP -> CONFIGURED
```

The controller shall not send `TX_BURST` until `CONFIGURED`. It shall not send a second `TX_BURST` until `TX_DONE` or `TX_ERROR`.

### 6.3 Event ordering

For a successful transmit the server shall send, in order:

1. `TX_ACCEPTED`
2. `TX_STARTED`
3. `TX_DONE`

`RX_BURST` shall not be emitted while the radio is keyed. Samples received during TX are discarded or buffered for a later receive window, according to the modem’s half-duplex policy. The specification permits dropping them, but the server shall report `overruns`.

---

## 7. Data-link-layer rules

1. **Profile first.** The DLL shall send `SET_PROFILE` and wait for `PROFILE_RSP(status=0)` before its first `TX_BURST`.
2. **Opaque payload.** `TX_BURST.data` is the D_PDU stream exactly as produced by the ARQ layer. The modem does not inspect it.
3. **One outstanding burst.** The DLL shall wait for `TX_DONE` before sending another data burst. The ACK timer starts at `TX_DONE`.
4. **RX is a stream.** The DLL shall feed every `RX_BURST.data` into a streaming D_PDU decoder that retains partial headers and segments across calls.
5. **Padding is normal.** The modem pads the last interleaver block. The D_PDU decoder ignores bytes after the last complete, CRC-valid D_PDU.
6. **Capture fallback.** If `HELLO_RSP.capabilities` does not advertise streaming RX, the DLL may use `CAPTURE` after `TX_DONE`; it shall not assume unsolicited `RX_BURST`.
7. **Profile changes.** The DLL shall change the profile only while no TX or capture is active.
8. **Reset.** On a framing error, radio failure, or unrecoverable decode state, the DLL may send `RESET` and re-handshake.

### 7.1 Recommended ARQ timing

- Start the ACK wait on `TX_DONE.end_ns`/receive time, not on `TX_BURST`.
- Include the receiver’s interleaver decode delay in the ACK timeout.
- Do not use the socket round-trip time as a proxy for radio turnaround.
- Use `TX_DONE.airtime_us` for logs and rate control; do not assume it equals `data_len * 8 / bit_rate` because of preamble and padding.

---

## 8. Error handling and connection loss

| Condition | Server action | Client action |
|---|---|---|
| Bad magic / bad major version | send `ERROR(BAD_FRAME)` if possible, close | reconnect with backoff |
| `payload_len` > max | `ERROR(TOO_LARGE)`, close | reduce payload; reconnect |
| Unknown type | `ERROR(UNKNOWN_TYPE)`, continue | log and continue |
| Invalid profile | `PROFILE_RSP(INVALID_PROFILE)` | choose a valid profile |
| TX while active | `TX_ERROR(BUSY)` | wait for `TX_DONE` |
| Radio failure | `ERROR(RADIO)`, `STATUS(radio_open=0)` | attempt recovery/reset |
| Socket EOF | abort TX/capture, return radio to receive | reconnect |
| Handshake timeout | close | reconnect |
| No PONG | close after timeout | reconnect |

On disconnect the server shall:

- abort any queued/active TX;
- abort any active capture;
- unkey the radio;
- release the controller role;
- keep the process and radio open for the next client.

---

## 9. Security

- The socket is local-only; no TCP in version 1.
- The socket directory and file permissions are the first access control.
- `SO_PEERCRED` UID/GID checks are mandatory.
- The server shall cap `payload_len`, accepted connections, and request rates.
- The server shall not log D_PDU payload contents by default; log lengths, profiles, and hashes if needed.
- Observers shall not receive D_PDU data or transmit.
- A future TCP transport shall require a token file and TLS or an authenticated tunnel; it is outside this specification.

---

## 10. Versioning and extension

- `version_major` changes only for incompatible framing or field semantics.
- `version_minor` changes for additive messages or fields.
- Unknown message types: `ERROR(UNKNOWN_TYPE)`, connection remains.
- Unknown flags: ignored.
- New fields are appended; old peers ignore trailing bytes.
- Capability bits gate optional behavior. A client shall not send a message not advertised as supported.
- The `magic` value is fixed for this protocol.

---

## 11. Conformance tests

### 11.1 Framing and handshake

- partial header reads (1 byte at a time);
- partial payload reads;
- two frames in one `read()`;
- bad magic;
- major version mismatch;
- oversized payload;
- unknown type;
- observer attempting TX;
- second controller rejected;
- controller disconnect releases role.

### 11.2 Profile

- valid 3 kHz WID 6 medium;
- WID 4 at 9 kHz rejected;
- WID 13 at 24 kHz rejected;
- WID 0 with US interleaver rejected;
- `block_bytes` matches `iinfo`;
- profile change while TX active rejected.

### 11.3 TX

- single block;
- multi-block burst;
- trailing partial block padded;
- `TX_ACCEPTED` → `TX_STARTED` → `TX_DONE` order;
- `TX_DONE` after unkey/drain;
- second TX while active returns `BUSY`;
- oversized payload rejected;
- radio error path.

### 11.4 RX

- unsolicited `RX_BURST` in streaming mode;
- `CAPTURE` response with matching `request_id`;
- capture timeout returns `RX_ERROR(TIMEOUT)`;
- split D_PDU across two `RX_BURST` messages;
- byte count and bit count;
- no RX event while TX active;
- overrun reporting.

### 11.5 Reset and lifecycle

- `RESET` aborts TX and capture;
- controller disconnect unkeys radio;
- reconnect after disconnect;
- observer status polling;
- malformed frame closes only that connection.

### 11.6 Integration

- ARQ sends a 100 kB file through the socket;
- ACK timer starts at `TX_DONE`;
- retransmission under 5% block loss;
- 30-minute soak with no lost/duplicated D_PDUs.

---

## 12. Sequence examples

### 12.1 Handshake and profile

```
DLL → smodemd : HELLO_REQ(controller, dll, v1)
smodemd → DLL : HELLO_RSP(ok, controller, caps=stream|capture|multiblock)
DLL → smodemd : SET_PROFILE(24 kHz, WID 11, M, K=7)
smodemd → DLL : PROFILE_RSP(ok, 24 kHz, 11, M, 7, block_bytes=20480)
```

### 12.2 Transmit

```
DLL → smodemd : TX_BURST(req=42, 24 kHz, 11, M, 7, data=...)
smodemd → DLL : TX_ACCEPTED(req=42, blocks=4)
smodemd → DLL : TX_STARTED(req=42, blocks=4, start_ns=...)
smodemd → DLL : TX_DONE(req=42, status=ok, blocks=4, bytes=..., airtime_us=...)
```

The DLL starts its ACK timer at `TX_DONE`.

### 12.3 Receive

```
smodemd → DLL : RX_BURST(profile=24 kHz/11/M/7, bit_count=..., data=...)
smodemd → DLL : RX_BURST(profile=..., bit_count=..., data=...)
```

The DLL appends both payloads to its D_PDU stream decoder.

### 12.4 Capture fallback

```
DLL → smodemd : CAPTURE(req=43, duration_ms=5000, 24 kHz)
smodemd → DLL : CAPTURE_ACCEPTED(req=43)
smodemd → DLL : RX_BURST(req=43, profile=..., data=...)
```

---

## 13. Open items for the modem implementation

These do not change the wire format, but must be resolved before the modem is called “working”:

1. Continuous RX worker and the exact `appd_rx_process_ex()` consumed-samples behavior.
2. Whether v1 uses one preamble per block or one preamble per multi-block burst.
3. PTT hold across blocks and the `TX_DONE` drain interval.
4. Handling of samples captured during TX (drop vs buffer; report overruns).
5. Radio failure and reconnect behavior.
6. 48 kHz transmit limitation.
7. Multi-block receive performance and block-loss reporting.

The socket protocol can be implemented and tested with a loopback modem before those DSP issues are finished; the DLL must not claim end-to-end success until the modem passes the streaming plan gates.

---

## 14. Appendix — field summary

| Message | Minimum payload |
|---|---:|
| `HELLO_REQ` | 9 + name |
| `HELLO_RSP` | 32 + name |
| `SET_PROFILE` | 8 |
| `PROFILE_RSP` | 17 |
| `TX_BURST` | 14 + data |
| `TX_ACCEPTED` | 16 |
| `TX_STARTED` | 16 |
| `TX_DONE` | 44 |
| `CAPTURE` | 12 |
| `RX_BURST` | 28 + data |
| `STATUS` | 78 |
| `ERROR` | 9 + message |

All structures are serialized field by field in network byte order; this table is not a C++ `sizeof` contract.

---

*End of specification.*
