# smodem on Linux

This is the port of the Visual Studio `smodem` project to Linux. The sources are the
Windows sources with the minimum changed to build with g++/clang++ and behave the same.

The Windows build files have since been removed, because this tree is built on Linux
only: the `.sln`, the `.vcxproj` and its filters, the AppWizard `ReadMe.txt`, the
precompiled-header stub `stdafx.cpp`, `targetver.h` and the two LimeSuite DLL export
lists. The original project, with all of those, is untouched in `../smodem`.

## Build

With plain make, from this directory or from `smodem/`:

```sh
make                  # with the Radioberry radio
make RADIO=0          # no radio: DSP only
make RB_DIR=/path     # the radioberry C library (default radioberry/, vendored)
make DEBUG=1          # -O0 -g
make V=1              # show the full compiler commands
make run
make rstest           # resampler check over every rate the modem uses

This tree lives on the network share, so a build started on the Raspberry Pi lands in the
same `obj/` and `bin/` as a build started here. Objects from the two architectures then
sit side by side, and an ARM `bin/smodem` on this host fails with "Exec format error". The
flag stamp records `uname -m`, so switching machines forces a clean rebuild, but keeping
them apart is tidier:

```sh
make                                             # here:      obj/     bin/smodem
make OBJDIR=obj-aarch64 BIN=bin/smodem-aarch64   # on the Pi: its own objects and binary
```
make clean
```

With CMake:

```sh
cmake -S . -B build                    # with the Radioberry
cmake --build build -j

cmake -S . -B build-noradio -DSMODEM_RADIO=OFF   # DSP only
```

Output: `build/smodem`. `cmake --install build --prefix ~/.local` puts it in
`bin/smodem`.

| option | default | meaning |
|---|---|---|
| `SMODEM_RADIO` | `ON` | build the Radioberry front end |
| `SMODEM_RB_DIR` | `../hf_libs/radioberry` | where `radioberry.c` and `radioberry.h` live |
| `SMODEM_NATIVE` | `OFF` | build with `-march=native` |

Dependencies: a C++17 compiler, CMake ≥ 3.16, and the Radioberry C library. No LimeSuite.

## What changed, and why

The Windows surface was small: one `windows.h`, two `Sleep()` calls, two Win32 thread
creates, `tchar.h`/`SDKDDKVer.h` from the precompiled header, and LimeSuite.

| file | change |
|---|---|
| `smodem/stdafx.h` | now just the shared standard includes and the `M_PI` fallback; the Windows SDK headers are gone with the Windows build |
| `smodem/mdefs.h` | `__RADIO__` is not defined when `SMODEM_NO_RADIO` is set, so a build without LimeSuite compiles the hardware calls out instead of failing to link |
| `smodem/smodem.cpp` | `CreateThread`/`Sleep` replaced by `std::thread`/`std::this_thread`; `m_running` is `std::atomic<bool>`. The thread bodies are otherwise untouched, and this compiles on Windows too, so there is one path rather than two |
| `smodem/fft.h` | `int Fft::fit(int n);` → `int fit(int n);` — the in-class qualification is an MSVC extension, g++ rejects it |
| `CMakeLists.txt` | new: builds the same sources, compiles `radioberry.c` with the C compiler, keeps `radio.cpp` out of the target when the radio is off |
| `Makefile` | new: the same build in plain GNU make, for building by hand without CMake. It stamps the compiler flags into `obj/.config`, so switching `LIME`, `DEBUG` or `NATIVE` rebuilds everything rather than quietly reusing objects built with other flags |
| `smodem/Makefile` | forwards any target to the Makefile above, so `make` works from inside the source directory too |
| `smodem/lime.cpp` | deleted: the LimeSuite front end, replaced by `radio.cpp` |
| `smodem/radio.h`, `radio.cpp` | new: the Radioberry front end (see below) |
| `smodem/resample.h`, `resample.cpp` | new: rational sample-rate conversion between the modem's rate and the radio's |
| `smodem/rrc.h`, `rrc.cpp` | new: the transmit RRC, extracted so it can be built for any number of samples per symbol |
| `tests/rstest.cpp` | new: resampler check, run by `make rstest` |
| `tests/rrctest.cpp` | new: RRC phase-order check, run by `make rrctest` |
| `smodem/smodem.cpp` | `SMODEM_BW` selects the bandwidth without a rebuild |

Every source still `#include "stdafx.h"`. The name is a leftover from the precompiled
header; the file is now simply the common header, and both build systems compile the
sources directly.

## The radio: Radioberry instead of LimeSuite

The Lime calls were eight functions, and every one of them now goes to the Radioberry C
library in `../hf_libs/radioberry` (HPSDR Protocol 1 over UDP):

| was | now |
|---|---|
| `lime_open()` | `radioberry_open()` |
| `lime_close()` | `radioberry_close()` |
| `lime_set_sr(rate)` | `radioberry_set_sample_rate(rate)` |
| `lime_set_freq(f)` | `radioberry_set_frequency(f)` |
| `lime_got_to_duplex/transmit/receive()` | `radioberry_got_to_*()`, and `duplex` now really does mean unkeyed and listening |
| `lime_transmit_samples(scmplx*, n)` | `radioberry_transmit_samples(scmplx*, n)` |
| `lime_receive_samples(scmplx*, n)` | `radioberry_receive_samples(scmplx*, n)` |

Not everything had an equivalent, and those were dropped rather than faked: the Lime's
AGC, its VCTCXO correction, its GPIO reads and writes, and its firmware-version check.
The Radioberry has no such registers, so `lime_set_agc()`, `lime_show_agc()`,
`lime_set_vctcxo_correction()`, `lime_get_vctcxo_correction()`, `lime_configure_gpio()`,
`lime_read_ptt()`, `lime_ptt_tx()`, `lime_ptt_rx()` and
`lime_check_firmware_version()` have gone with `lime.cpp`.

The default frequency is **14 MHz**, both in `main()` and as the library's own default.

### Three things the Radioberry is not

**Rates.** The gateware implements 48000, 96000, 192000 and 384000 only, while the
modem's rate used to come from its bandwidth and a power-of-two interpolation chain:
76.8 kHz at BW_3, 153.6 kHz at BW_6, 115.2 kHz at BW_9 and so on. The transmit chain now
lands on 48 kHz itself for most bands (see *Interpolation* below), and `radio.cpp`
resamples only where it cannot. 48 kHz is the rate whose transmit path is proved on this
bench; the higher rates do not yet latch (see the Radioberry library's notes on
`rb_set_sample_rate()`).

The transmit and receive chains are allowed to run at different rates
(`radioberry_set_tx_rate()` and `radioberry_set_rx_rate()`), because they no longer want
the same one: the transmitter produces 48 kHz, while the receiver still decimates from a
power-of-two rate down to the two samples per symbol its demodulator expects.

`make rstest` is the check on that: a 1 kHz tone through 76800, 96000, 153600 and 192000
→ 48000, plus the receive direction, comes out at 1000.0 Hz with unity gain and exactly
the right number of samples (0.000% error) in every case.

**PTT.** The library unkeys after every `rb_write()` call, which is right for a one-shot
transmission and wrong for a stream: a modem handing over 1024-sample blocks would drop
the PA and rekey it every 21 ms. The library gained `rb_set_ptt_hold()` for this, and
`radio.cpp` uses it, so a transmission is one continuous key-down. `radio.cpp` also
sends 600 ms of carrier before the first block, because the first few hundred
milliseconds after key-down are mangled on this hardware.

**Half duplex.** One radio, one antenna. `radioberry_got_to_receive()` really unkeys and
flushes; it is not a formality. The receive thread therefore hears the local transmitter
when the modem is transmitting, which is honest, and limits what a single board can do.

### Interpolation

The RRC filter made two samples per symbol and the halfband chain multiplied that by a
power of two: BW_3 was 2400 baud × 2 × 16 = 76.8 kHz. Two samples per symbol cannot reach
48 kHz that way (×8 gives 38.4 kHz, ×16 gives 76.8 kHz), which is why the radio had to
resample everything.

The RRC now builds with as many phases as the caller asks for (`smodem/rrc.cpp`), so it
can make **five** samples per symbol: 2400 × 5 = 12 kHz, and two halfband stages take
that to 48000 exactly. Each bandwidth asks for the oversampling that lands on 48 kHz
where a power of two allows:

| bw | baud | samples/symbol | halfbands | rate |
|---|---|---|---|---|
| BW_3 | 2400 | 5 | ×4 | 48 kHz |
| BW_6 | 4800 | 5 | ×2 | 48 kHz |
| BW_9 | 7200 | 5 | ×2 | 72 kHz |
| BW_12 | 9600 | 5 | ×1 | 48 kHz |
| BW_15 | 12000 | 4 | ×1 | 48 kHz |
| BW_18 | 14400 | 4 | ×1 | 57.6 kHz |
| BW_21 | 16800 | 4 | ×1 | 67.2 kHz |
| BW_24 | 19200 | 5 | ×1 | 96 kHz |
| BW_30 | 24000 | 4 | ×1 | 96 kHz |
| BW_36 | 28800 | 4 | ×1 | 115.2 kHz |
| BW_42 | 33600 | 4 | ×1 | 134.4 kHz |
| BW_48 | 38400 | 4 | ×1 | 153.6 kHz |

The bands that do not land on 48 kHz keep a rate above their bandwidth and the radio
layer resamples the rest of the way.

Two things keep the change honest. Each phase is scaled to 0.495, which is what a phase
of the original two-phase filter summed to, so the same drive word means the same power
on the air at any oversampling. And `make rrctest` proves the five-phase filter is the
two-phase one sampled more often rather than a different filter: one symbol through each,
the 2 sps response interpolated to 5 sps, and the two compared — 0.996 correlation, peak
0.5424 in both, peak at the same place in symbol time. Phase order was the real risk
here: get it wrong and the signal still looks 3 kHz wide on a spectrum analyser while
being unusable.

The receiver is untouched: `rx_preprocess.cpp` still decimates to two samples per symbol
and its RRC still has two phases, so `rx_stage_a.cpp` sees exactly what it always did. It
gets there through the radio layer's resampler, from 48 kHz up to 76.8 kHz for BW_3.
Bringing the receiver onto the same five-samples-per-symbol footing is the next stage;
`rx_stage_a.cpp` assumes two samples per symbol throughout (`m_sz * 2`, `i * 2`, a buffer
comment saying so), so that is a real rework and not a switch.

### Sideband and the I/Q convention

The first transmissions came out on the lower sideband. The cause is in the gateware, not
in the modem: in `transmitter.v` the CORDIC upconverter is fed

```verilog
.in_data_I(y2_i), .in_data_Q(y2_r),
```

the interpolated Q into the I port and the I into the Q port. That is a conjugate, and a
conjugated baseband puts positive frequencies below the carrier — an inverted sideband.
The receive CORDIC does the same thing on the way in, so a loopback looks correct while
the radio is wrong in absolute terms, which is why it went unnoticed.

The conjugation now lives in the C library (`radioberry.c`, one negated Q on transmit,
one on receive), so a caller's positive frequency is the upper sideband and any user of
the library gets standard behaviour. Measured: a tone written at +2000 Hz comes back at
+2004 Hz through a loopback, and conjugating the transmitter alone moved the whole signal
from +3.3 kHz to −3.3 kHz at the receiver — 40 dB of energy crossing zero, which is what
pinned the convention down.

### Continuous transmit

`rb_write()` used to fill each packet with whatever samples it was handed and leave the
rest of the 126-sample packet as the zeros `put_frame()` had already written. A 1024-sample
block from the modem therefore ended with 110 samples of silence, every 21 ms: an 11 %
hole in the middle of the transmission, a symbol rate 11 % low, and a chopped envelope
that reads on a receiver as clipping.

The library now carries the remainder of a packet into the next call (`rb.carry`), so
every packet it sends is full and the radio plays an unbroken stream, and `rb_tx_flush()`
sends the tail at the end of a transmission (called by `rb_set_ptt(r, 0)` and at the end
of a non-streaming `rb_write()`). Measured on the smallest 1 ms window of a keyed
capture: 17 counts with the zero-fill against a 658 median, 556 counts now — no holes.

### The channel simulator

`transmit.cpp` used to run `chansim()` on the samples and then hand them to the radio,
so the simulated multipath, fade and noise were applied to a signal that was about to go
on air for real. On the radio build the samples now go straight out; the simulator
belongs to the simulated air, and it is only used when the radio is off.

## Defects found while porting

Three undefined-behaviour bugs that the MSVC build got away with. All three are fixed
minimally, so that behaviour is the same as the Windows build rather than whatever the
compiler happened to do.

1. **`tx_scrambler.cpp`, `w_shift()`** — `for (i = 158; i >= 0; i--) tab[i] = tab[i-1]`
   reads `tab[-1]` on the last iteration. The value is overwritten on the next line, so
   the array contents are right; the read is not. AddressSanitizer aborts at startup.
   Fixed by bounding the loop at `i > 0`, which leaves the contents identical.

2. **`transmit.cpp`, the five interpolators** — `hbf_sub(in, out, c, n)` reads `in[n-i]`
   down to `in[n]`, so it needs `n + 1` inputs, but each interpolator declares
   `fcmplx mm[HBN/2]` (15 for n = 15) and reads one element past the end. On Windows that
   read landed in adjacent static storage. Fixed by declaring `[HBN/2 + 1]`: the extra
   element is never written by the shift and stays zero, which is what the Windows build
   was reading in practice.

3. **`rx_preprocess.cpp`, `buff_update()`** — `memcpy(in, &in[n], fn)` with overlapping
   source and destination whenever `fn > n`. Undefined, and glibc's memcpy is free to
   produce different bytes than MSVC's for overlapping ranges. Fixed by using `memmove`,
   which does exactly the forward copy the Windows build performed.

4. **`rx_demod.cpp`, `demod_256qam()`** — `uint8_t mi;` is assigned only if some of the
   256 constellation points falls within the search radius; if none does, the scrambler
   is applied to an uninitialised stack byte. Fixed by initialising to 0, which is what
   the Windows build used when the stack happened to be zero.

These are not in `FAULTS_FOUND.md`. That document lists behavioural faults found by
reading the code, and by the owner's instruction none of them have been changed — this
port does not change them either.

## Verification

* `build` and the DSP-only build both compile. The release build emits a handful of
  warnings, all cosmetic and left alone because they are the author's code style rather
  than port faults: unused variables in `rx_walsh.cpp`, `rx_stage_a.cpp` and
  `convolute.cpp`.
* Release build runs: preamble → transmit → channel simulation → receive chain, decoder
  iterations (`Votes n m`) at the expected rate.
* AddressSanitizer + UndefinedBehaviorSanitizer build ran 90 s and then 5 minutes with no
  findings after the three fixes above (before them it aborted within seconds).
* On the bench, `SMODEM_RADIO_IP=10.168.1.33 ./bin/smodem` puts a signal on 14 MHz. With
  the five-phase RRC the occupied bandwidth tracks the channel (BW_3 2.9 kHz, BW_6 5.7
  kHz, BW_15 14.1 kHz) and the level is the same as before the change (rms 644 against
  624). A
  capture on `10.168.1.23`, both boards coupled by cable through a 36 dB pad, measured
  rms 624 against 11.3 for the same capture with the transmitter off; 3.05 kHz of
  99%-occupied bandwidth, which is the BW_3 channel; a near-constant envelope
  (623 ± 8%), so the PA is not being rekeyed between blocks; and a dominant tone in all
  374 analysis frames, walking the preamble's tone sequence. `SIGTERM` unkeys: the same
  capture after the process exits reads 11.3 rms.

## Notes

* This copy lives beside the original (`../smodem`) because the shared NFS directory is
  owned by a Windows uid and root-squashed: the original could not be written to from
  Linux. The original is untouched, and `../smodem-backup-20261127-1839.tar.gz` is a
  snapshot taken before any of this.
* Numeric behaviour should be identical: no `long` (32-bit on Windows, 64-bit on Linux)
  appears in the DSP code, no `printf` of a float through an integer format, and the
  arithmetic is `float`/`double` throughout.
* A new source file is picked up by both build systems automatically: the Makefile globs
  `smodem/*.cpp`, CMake does the same.
