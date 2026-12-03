# Faults found in smodem

Recorded 2026-11-24 while bringing a separate implementation (`wbhf_lab`) into
MIL-STD-188-110D Appendix D conformance and using this code as a cross-check.
**Nothing here has been changed** — this is a note only, at the owner's request.

Each item below was confirmed by reading the source. Items that were reported by
an automated review but could **not** be reproduced are listed separately at the
end so they are not mistaken for findings.

---

## 1. Tail-biting flush loop never shifts the register

`convolute.cpp:80-85` (`k7_encode`, and the same shape in `k9_encode`):

```c
// Now encode the head of the message
for( int i = 0; i < 6; i++) {
    s |= m&1 ? 0x40 : 0;
    inout[op++] = m_k7[s&0x3F][m&1];
    m>>= 1;
}
```

The body loop shifts `s >>= 1` before loading each new bit, but the flush loop
does not. `s` is therefore never advanced across the six wrap symbols: the
register accumulates set bits and stays effectively frozen while the saved head
bits are re-encoded, so four of the six wrap symbols are encoded from a state
that is one position stale.

**Effect:** the last six coded symbols of every block are wrong. The information
they carry is the head of the block, so the damage lands on the first bits of
the message — with a leading CRC or header that costs whole frames, and it is
invisible in a self-consistent loopback because a matching decoder fault would
cancel it.

**Fix shape:** mirror the body loop — `s >>= 1;` immediately before
`s |= m&1 ? 0x40 : 0;`.

---

## 2. Viterbi `Reset()` is defined but never called

Defined at `rx_viterbi.cpp:44`:

```c
void Reset(void)
{
    m_hp = 0;
    memset(m_acm, 0, sizeof(float)*256);
}
```

There is no call site anywhere in the project (checked across all `*.cpp`).

**Effect:** `m_acm[]` retains accumulated path metrics from the previous block,
so only the first block after start-up begins from a clean metric; every later
block inherits stale metrics. Because the path-memory index `m_hp` is also never
reset, it grows monotonically and eventually indexes past the 1000-symbol path
buffer.

---

## 3. The block is decoded twice

`rx_deinterleave.cpp:28-29`:

```c
depuncture();
viterbi_decode();
```

but `depuncture()` itself already ends with `viterbi_decode();`
(`rx_depuncture.cpp:399`). The decoder therefore runs twice per block, the
second pass operating on data the first pass has already consumed.

**Effect:** at best wasted work; at worst the second decode re-reads the
dibit/LLR source after it has been advanced, decoding a block of the wrong
content.

**Fix shape:** delete the second call, or remove it from the end of
`depuncture()` and keep the explicit one at the call site.

---

## 4. The Walsh receive demodulator is an empty stub

`rx_demod.cpp:26-28`:

```c
void demod_walsh(fcmplx s) {

}
```

`demod_walsh` is installed as a function pointer at `rx_demod.cpp:119`, but
`rx_demod()` itself (`rx_demod.cpp:152`) has no call site anywhere in the
project — so the whole symbol-demodulation path, not just the Walsh branch, is
currently unreachable. The Walsh receive chain has not been exercised.

---

## Verified correct (no action)

- **Symbol scrambler** — `tx_scrambler.cpp:32-82`. 9-bit LFSR, seed 1,
  x^9+x^4+1, mod-8 addition on the transcoded symbol number for PSK, XOR for
  QAM, iterated 3/4/5/6/8 times *after* use, reset per block. This matches
  D.5.1.3 exactly, including the "iterate after use" detail that makes the first
  symbol of a frame scramble with the initial value.
- **Puncturing patterns** — two-row T1/T2 masks, consistent with Table D-L.

---

## Reported by an automated review but NOT reproducible

Recorded so nobody re-investigates them on the strength of the earlier report:

- *"The Viterbi BF table is indexed destination->predecessors instead of
  source->successors, causing 36/60 bit errors; changing the index to
  `m_k7[p][v>>5]` fixes it."* — There is no `m_k7` reference and no `v>>5`
  index in `rx_viterbi.cpp`. `BF` is a macro taking an explicit butterfly
  (`BF(v,w,x,y,z)`) with named metric indices; there is no predecessor table to
  mis-index. Not reproducible as described.

- *"Every puncturing rate except 9/10 is nested inside `if (m_fec == CR_9_10)`."*
  — `tx_frames.cpp` contains no `m_fec` identifier at all, and
  `depuncture_config()` in `rx_depuncture.cpp:301-320` is an ordinary flat
  `switch` on `fec` with `case CR_9_10:` as its first arm. Not reproducible.
