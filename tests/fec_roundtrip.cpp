// fec_roundtrip.cpp : Appendix D coding-chain self-check.
//
// For every valid (bandwidth, waveform, interleave, constraint length) mode:
//   information bits -> tail-biting encode -> puncture -> interleave
//                    -> deinterleave -> depuncture -> Viterbi -> information bits
// The recovered bits must equal the transmitted bits exactly.  This isolates the
// coding chain from modulation, framing and synchronisation, so a failure here is a
// code/puncture/interleave defect rather than a receiver problem.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include "mdefs.h"
#include "tables.h"

static std::vector<uint8_t> g_out;

// Decoder output hook: append the decoded bits to the test's buffer.
static void collect(const uint8_t *b, int len)
{
	g_out.assign(b, b + len);
}

static uint32_t rng_state = 0x12345678u;

// Deterministic pseudo-random number: the seed is fixed so a failure reproduces.
static uint32_t rnd(void)
{
	rng_state = rng_state * 1664525u + 1013904223u;
	return rng_state;
}

struct Result { int pass, fail, skip; };

// Whether the standard defines this (bandwidth, waveform, interleaver, coding) combination.
static bool valid_mode(int bw, int wn, int ilen, int ck)
{
	if (bw < 0 || bw >= 12 || wn < 0 || wn >= 14 || ilen < 0 || ilen >= 4)
		return false;
	const Iinfo &ii = iinfo[bw][wn][ilen];
	if (ii.n_bits <= 0 || ii.n_in_bits <= 0 || istab[bw][wn][ilen] <= 0)
		return false;
	// The standard leaves these combinations undefined; the tables are zero there.
	if (wn == WN_0 && ilen == I_US)
		return false;
	if (wn == WN_13 && bw != BW_3)
		return false;
	if (wn == WN_4 && (bw == BW_9 || bw == BW_18))
		return false;
	return true;
}

// Run one profile through the loopback and report its bit errors.
static bool run_mode(int bw, int wn, int ilen, int ck, bool verbose)
{
	MConfig cfg{};
	cfg.bw = (Bw)bw;
	cfg.wn = (Wn)wn;
	cfg.ilen = (Ilen)ilen;
	cfg.ck = (Ck)ck;
	cfg.n = 1;
	cfg.m = 1;

	const Iinfo &ii = iinfo[bw][wn][ilen];
	const int n = ii.n_in_bits;
	const int depth = ii.n_bits;
	const int bits_per_sym = symsz[wn];

	// Deterministic information bits, not a constant run.
	std::vector<uint8_t> info((size_t)n);
	for (int i = 0; i < n; i++)
		info[i] = (uint8_t)(rnd() >> 31);

	tx_conv_init();
	tx_conv_conf(cfg);
	tx_interleave_config(cfg);
	tx_interleave_reset();

	std::vector<uint8_t> work(info);
	tx_conv(work.data(), n);

	// Drain the interleaver exactly as the mapper does: one symbol of bits_per_sym bits.
	std::vector<uint8_t> stream;
	stream.reserve((size_t)depth);
	int symbols = 0;
	while (!tx_interleave_fetch_end()) {
		if (symbols++ > depth) break;
		uint8_t s = tx_interleave_fetch();
		for (int b = bits_per_sym - 1; b >= 0; b--)
			stream.push_back((uint8_t)((s >> b) & 1));
	}
	if ((int)stream.size() != depth) {
		if (verbose)
			printf("  bw=%d wn=%d ilen=%d ck=%d: interleaver gave %zu bits, expected %d\n",
			       bw, wn, ilen, ck, stream.size(), depth);
		return false;
	}

	deinterleave_config(cfg);
	deinterleave_reset();
	depuncture_config(cfg);
	viterbi_config(cfg);

	g_out.clear();
	for (uint8_t bit : stream)
		deinterleave_load(bit ? 4.0f : -4.0f);

	if ((int)g_out.size() != n) {
		if (verbose)
			printf("  bw=%d wn=%d ilen=%d ck=%d: decoded %zu bits, expected %d\n",
			       bw, wn, ilen, ck, g_out.size(), n);
		return false;
	}
	for (int i = 0; i < n; i++)
		if (g_out[(size_t)i] != info[(size_t)i]) {
			if (verbose) {
				int first = -1, errors = 0;
				for (int j = 0; j < n; j++)
					if (g_out[(size_t)j] != info[(size_t)j]) {
						if (first < 0) first = j;
						errors++;
					}
				printf("  bw=%d wn=%d ilen=%d ck=%d: %d/%d bit errors (first at %d):",
				       bw, wn, ilen, ck, errors, n, first);
				int shown = 0;
				for (int j = 0; j < n && shown < 24; j++)
					if (g_out[(size_t)j] != info[(size_t)j]) { printf(" %d", j); shown++; }
				printf("\n");
			}
			return false;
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

	modem_set_output_hook(collect);
	Result r{0, 0, 0};
	for (int bw = 0; bw < 12; bw++) {
		if (only_bw >= 0 && bw != only_bw) continue;
		for (int wn = 0; wn < 14; wn++) {
			if (only_wn >= 0 && wn != only_wn) continue;
			for (int ilen = 0; ilen < 4; ilen++) {
				for (int ck = 0; ck < 2; ck++) {
					if (!valid_mode(bw, wn, ilen, ck)) { r.skip++; continue; }
					if (verbose) printf("run bw=%d wn=%d ilen=%d ck=%d n=%d depth=%d\n",
					                   bw, wn, ilen, ck, iinfo[bw][wn][ilen].n_in_bits, iinfo[bw][wn][ilen].n_bits);
					if (run_mode(bw, wn, ilen, ck, verbose)) {
						r.pass++;
					} else {
						r.fail++;
						if (!verbose)
							printf("FAIL bw=%d wn=%d ilen=%d ck=%d\n", bw, wn, ilen, ck);
					}
				}
			}
		}
	}
	printf("FEC round trip: %d pass, %d fail, %d skipped\n", r.pass, r.fail, r.skip);
	return r.fail ? 1 : 0;
}
