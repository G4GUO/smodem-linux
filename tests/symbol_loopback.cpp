// symbol_loopback.cpp : Appendix D transmit/receive check at the symbol level.
//
// The transmitter's symbol hook captures the exact constellation points it emits.
// The test reads the preamble back (Fixed, Count, Waveform ID), recovers the mode
// from the Waveform ID, demodulates each data symbol with the per-frame scrambler,
// deinterleaves, depunctures and Viterbi-decodes the block, and compares the result
// with the payload that was handed to the transmitter.  No RRC, resampling, timing or
// carrier recovery is involved, so a failure here is framing, mapping, scrambling or
// the coding chain rather than synchronisation.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <vector>
#include "mdefs.h"
#include "tables.h"

extern uint16_t scram_tab[SCRAM_SEQ_N];

static std::vector<fcmplx> g_syms;

// Demodulator symbol hook: collect one decoded symbol for the comparison.
static void capture(fcmplx s)
{
	g_syms.push_back(s);
}

static uint32_t g_rng = 0x12345678u;

// Deterministic pseudo-random number: the seed is fixed so a failure reproduces.
static uint32_t rnd(void)
{
	g_rng = g_rng * 1664525u + 1013904223u;
	return g_rng;
}

// Whether the standard defines this (bandwidth, waveform, interleaver, coding) combination.
static bool valid_mode(int bw, int wn, int ilen, int ck)
{
	if (bw < 0 || bw >= 12 || wn < 0 || wn >= 14 || ilen < 0 || ilen >= 4)
		return false;
	const Iinfo &ii = iinfo[bw][wn][ilen];
	if (ii.n_bits <= 0 || ii.n_in_bits <= 0 || istab[bw][wn][ilen] <= 0)
		return false;
	if (wn == WN_0 && ilen == I_US) return false;
	if (wn == WN_13 && bw != BW_3) return false;
	if (wn == WN_4 && (bw == BW_9 || bw == BW_18)) return false;
	return true;
}

// Nearest constellation point to a received symbol.
static int nearest(const fcmplx &s, const fcmplx *map, int n)
{
	int best = 0;
	float bd = 1e30f;
	for (int i = 0; i < n; i++) {
		float dr = s.re - map[i].re, di = s.im - map[i].im;
		float d = dr * dr + di * di;
		if (d < bd) { bd = d; best = i; }
	}
	return best;
}

// Correlate L chips against the four Walsh patterns with the PN added mod 8.
static int decode_channel(const fcmplx *chips, int L, const uint8_t *pn, int &pn_index)
{
	int best = 0;
	float bm = -1.0f;
	for (int d = 0; d < 4; d++) {
		float ar = 0, ai = 0;
		for (int i = 0; i < L; i++) {
			int idx = (dibit_walsh[d][i % 4] + pn[(pn_index + i) % 256]) % 8;
			float er = symbol_map_8psk[idx].re, ei = symbol_map_8psk[idx].im;
			// chips[i] * conj(expected)
			ar += chips[i].re * er + chips[i].im * ei;
			ai += chips[i].im * er - chips[i].re * ei;
		}
		float m = ar * ar + ai * ai;
		if (m > bm) { bm = m; best = d; }
	}
	pn_index += L;
	return best;
}

struct PreambleResult {
	bool ok = false;
	MConfig cfg{};
	uint8_t count = 0;
	int symbols = 0;
};

// Read a preamble built with N TLC blocks and M super-frames.
static PreambleResult read_preamble(int bw, int tlc_blocks, int repeats, bool nine)
{
	PreambleResult r;
	const int L = winpre[bw];
	const int fixed = (nine ? 9 : 1) * L;
	const int total = tlc_blocks * L + repeats * (fixed + 9 * L);
	if ((int)g_syms.size() < total) return r;

	int off = tlc_blocks * L;
	uint8_t c[4] = {0, 0, 0, 0};
	uint8_t w[5] = {0, 0, 0, 0, 0};
	uint8_t last_count = 0;
	MConfig cfg{};
	cfg.bw = (Bw)bw;

	for (int rep = 0; rep < repeats; rep++) {
		int pn = 0;
		if (!nine) {
			int d = decode_channel(&g_syms[off], L, fixedPN, pn);
			if (d != 3) return r;
		} else {
			for (int k = 0; k < 9; k++) {
				int d = decode_channel(&g_syms[off], L, fixedPN, pn);
				if (d != fixedw[k]) return r;
				off += L;
			}
		}
		if (!nine) off += L;

		pn = 0;
		for (int k = 0; k < 4; k++) {
			c[3 - k] = (uint8_t)decode_channel(&g_syms[off], L, cntPN, pn);
			off += L;
		}
		pn = 0;
		for (int k = 0; k < 5; k++) {
			w[4 - k] = (uint8_t)decode_channel(&g_syms[off], L, widPN, pn);
			off += L;
		}
		uint8_t cnt = 0;
		if (!parse_count(c, cnt)) return r;
		last_count = cnt;
	}
	if (!parse_wid(w, cfg)) return r;

	r.ok = true;
	r.cfg = cfg;
	r.count = last_count;
	r.symbols = total;
	return r;
}

// Inverse of a symbol transcoding table (symbol value to bit pattern).
static int inv_trans(const uint8_t *tab, int n, int val)
{
	for (int i = 0; i < n; i++)
		if (tab[i] == val) return i;
	return -1;
}

// Demodulate one block from the captured symbols and return the information bits.
static bool demod_block(const MConfig &cfg, int first, std::vector<uint8_t> &bits)
{
	const int wn = cfg.wn;
	const int bits_per_sym = symsz[wn];
	const int U = usym[cfg.bw][wn];
	const int K = ksym[cfg.bw][wn];
	const int frames = iinfo[cfg.bw][wn][cfg.ilen].n_frames;
	const int n = iinfo[cfg.bw][wn][cfg.ilen].n_in_bits;
	const int depth = iinfo[cfg.bw][wn][cfg.ilen].n_bits;
	if (n <= 0 || depth <= 0 || U <= 0) return false;

	fcmplx *map = 0;
	int mapn = 0;
	switch (mode[wn]) {
	case M_BPSK:   map = symbol_map_8psk; mapn = 8; break;
	case M_QPSK:   map = symbol_map_8psk; mapn = 8; break;
	case M_8PSK:   map = symbol_map_8psk; mapn = 8; break;
	case M_16QAM:  map = symbol_map_16qam; mapn = 16; break;
	case M_32QAM:  map = symbol_map_32qam; mapn = 32; break;
	case M_64QAM:  map = symbol_map_64qam; mapn = 64; break;
	case M_256QAM: map = symbol_map_256qam; mapn = 256; break;
	default: return false;
	}

	std::vector<FLT> llr;
	llr.reserve((size_t)depth);
	int pos = first;
	int sc = 0;   // scrambled bit position, reset at each data frame

	for (int f = 0; f < frames; f++) {
		pos += K;   // the probe before this frame
		sc = 0;
		for (int u = 0; u < U; u++) {
			if (pos >= (int)g_syms.size()) return false;
			int idx = nearest(g_syms[pos++], map, mapn);
			if (mode[wn] == M_BPSK) {
				int sym = (idx - (scram_tab[sc] & 7) + 8) & 7;
				int b = inv_trans(trans_bpsk, 2, sym);
				if (b < 0) return false;
				llr.push_back(b ? 4.0f : -4.0f);
				sc = (sc + 3) % SCRAM_SEQ_N;
			} else if (mode[wn] == M_QPSK) {
				int sym = (idx - (scram_tab[sc] & 7) + 8) & 7;
				int b = inv_trans(trans_qpsk, 4, sym);
				if (b < 0) return false;
				llr.push_back((b & 2) ? 4.0f : -4.0f);
				llr.push_back((b & 1) ? 4.0f : -4.0f);
				sc = (sc + 3) % SCRAM_SEQ_N;
			} else if (mode[wn] == M_8PSK) {
				int sym = (idx - (scram_tab[sc] & 7) + 8) & 7;
				int b = inv_trans(trans_8psk, 8, sym);
				if (b < 0) return false;
				for (int j = 2; j >= 0; j--) llr.push_back((b >> j) & 1 ? 4.0f : -4.0f);
				sc = (sc + 3) % SCRAM_SEQ_N;
			} else {
				const int mask = (1 << bits_per_sym) - 1;
				int sym = idx ^ (scram_tab[sc] & mask);
				for (int j = bits_per_sym - 1; j >= 0; j--) llr.push_back((sym >> j) & 1 ? 4.0f : -4.0f);
				sc = (sc + bits_per_sym) % SCRAM_SEQ_N;
			}
		}
	}

	if ((int)llr.size() != depth) {
		printf("  llr %zu != depth %d\n", llr.size(), depth);
		return false;
	}

	static std::vector<uint8_t> decoded;
	decoded.clear();
	modem_set_output_hook([](const uint8_t *b, int len) { decoded.assign(b, b + len); });
	deinterleave_config(cfg);
	deinterleave_reset();
	depuncture_config(cfg);
	viterbi_config(cfg);
	for (FLT v : llr)
		deinterleave_load(v);
	modem_set_output_hook(0);

	bits = decoded;
	return (int)bits.size() == n;
}

// Run one profile through the loopback and report its bit errors.
static bool run_mode(int bw, int wn, int ilen, int ck, bool verbose)
{
	MConfig cfg{};
	cfg.bw = (Bw)bw; cfg.wn = (Wn)wn; cfg.ilen = (Ilen)ilen; cfg.ck = (Ck)ck;
	cfg.n = 0;   // no TLC settling block
	cfg.m = 1;   // one super-frame; uses the single-symbol Fixed form

	if (!modem_verify_params(cfg)) return false;
	tx_conv_init();
	tx_scrambler_init();
	tx_init();
	modem_set_tx_params(cfg);
	tx_dsp_bypass = 1;   // capture symbols directly; no RRC/resample/loopback

	g_syms.clear();
	tx_symbol_hook = capture;
	tx_preamble();
	tx_symbol_hook = 0;

	PreambleResult pre = read_preamble(bw, cfg.n, cfg.m, false);
	if (!pre.ok) {
		if (verbose) printf("  preamble not readable\n");
		return false;
	}
	if (pre.cfg.wn != cfg.wn || pre.cfg.ilen != cfg.ilen || pre.cfg.ck != cfg.ck || pre.count != 0) {
		if (verbose)
			printf("  WID mismatch: wn %d/%d ilen %d/%d ck %d/%d count %d\n",
			       pre.cfg.wn, cfg.wn, pre.cfg.ilen, cfg.ilen, pre.cfg.ck, cfg.ck, pre.count);
		return false;
	}

	const int n = iinfo[bw][wn][ilen].n_in_bits;
	if (n % 8 != 0) {
		if (verbose) printf("  n_in_bits %d is not a whole number of bytes\n", n);
		return false;
	}
	std::vector<uint8_t> payload((size_t)n / 8);
	for (size_t i = 0; i < payload.size(); i++)
		payload[i] = (uint8_t)(rnd() >> 24);

	g_syms.clear();
	tx_symbol_hook = capture;
	tx_data_reset();
	tx_data(payload.data(), (int)payload.size());
	tx_symbol_hook = 0;

	// The symbols the transmitter emitted for one block, starting with the probe
	// that ends the preamble.
	std::vector<uint8_t> bits;
	MConfig rx = pre.cfg;
	rx.bw = (Bw)bw;
	rx.ilen = (Ilen)ilen;
	rx.ck = (Ck)ck;
	if (!demod_block(rx, 0, bits)) {
		if (verbose) printf("  demod failed\n");
		return false;
	}

	for (int i = 0; i < n; i++) {
		uint8_t want = (payload[(size_t)i / 8] >> (7 - (i % 8))) & 1;
		if (bits[(size_t)i] != want) {
			if (verbose) {
				int errors = 0, first = -1;
				for (int j = 0; j < n; j++) {
					uint8_t w = (payload[(size_t)j / 8] >> (7 - (j % 8))) & 1;
					if (bits[(size_t)j] != w) { errors++; if (first < 0) first = j; }
				}
				printf("  %d/%d bit errors (first %d)\n", errors, n, first);
			}
			return false;
		}
	}
	return true;
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(int argc, char **argv)
{
	setbuf(stdout, NULL);
	const bool verbose = argc > 1 && strcmp(argv[1], "-v") == 0;
	const int argi = verbose ? 2 : 1;
	const int only_bw = (argc > argi) ? atoi(argv[argi]) : -1;
	const int only_wn = (argc > argi + 1) ? atoi(argv[argi + 1]) : -1;

	int pass = 0, fail = 0, skip = 0;
	for (int bw = 0; bw < 12; bw++) {
		if (only_bw >= 0 && bw != only_bw) continue;
		for (int wn = 1; wn < 14; wn++) {   // Walsh (wn 0) has a different frame form
			if (only_wn >= 0 && wn != only_wn) continue;
			for (int ilen = 0; ilen < 4; ilen++) {
				for (int ck = 0; ck < 2; ck++) {
					if (!valid_mode(bw, wn, ilen, ck)) { skip++; continue; }
					if (verbose)
						printf("run bw=%d wn=%d ilen=%d ck=%d\n", bw, wn, ilen, ck);
					if (run_mode(bw, wn, ilen, ck, verbose)) pass++;
					else { fail++; printf("FAIL bw=%d wn=%d ilen=%d ck=%d\n", bw, wn, ilen, ck); }
				}
			}
		}
	}
	printf("symbol loopback: %d pass, %d fail, %d skipped\n", pass, fail, skip);
	return fail ? 1 : 0;
}
