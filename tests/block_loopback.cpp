// block_loopback.cpp : Gate 2 of the streaming plan -- what does the current decoder do
// with more than one block?
//
// Part A: one preamble followed by N blocks (the transmitter supports it; the receiver
// may not).  Part B: one preamble per block, which is the v1 streaming strategy if Part A
// cannot be decoded.  The preamble overhead is measured for Part B.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include "mdefs.h"
#include "control.h"
#include "rrc.h"
#include "tables.h"

static std::vector<scmplx> g_tx;

// Transmitter sample hook: collect the burst's samples for the loopback.
static void txhook(const scmplx *s, int n) { g_tx.insert(g_tx.end(), s, s + n); }

static std::vector<fcmplx> g_rx;

// Receive front-end hook: collect the demodulator-rate symbol stream.
static void rxhook(fcmplx s) { g_rx.push_back(s); }

static std::vector<unsigned char> g_bits;

// Decoder output hook: collect the decoded bits.
static void bithook(const uint8_t *b, int n) { g_bits.insert(g_bits.end(), b, b + n); }

// Run the captured sample stream through the receive front end, exactly as the loopback
// tests do, and keep the resulting fcmplx stream.
static void capture(const std::vector<scmplx> &tx, std::vector<fcmplx> &out)
{
	// The receive front end has to be configured before the samples go through it,
	// exactly as the control test does.
	MConfig cfg{};
	cfg.bw = BW_3;
	cfg.wn = WN_2;          // the receive mode comes from the WID; these only have to be valid
	cfg.ilen = I_S;
	cfg.ck = CK_7;
	cfg.n = 0;
	cfg.m = 1;
	rx_config(cfg);
	out.clear();
	g_rx.clear();
	rx_stage2_hook = rxhook;
	std::vector<scmplx> rx(tx);
	for (int i = 0; i < 4096; i++) { scmplx z = {0, 0}; rx.push_back(z); }
	for (size_t i = 0; i < rx.size(); i += R_SAMPLES) {
		scmplx buf[R_SAMPLES];
		memset(buf, 0, sizeof(buf));
		int take = (int)((rx.size() - i) < R_SAMPLES ? (rx.size() - i) : R_SAMPLES);
		memcpy(buf, &rx[i], (size_t)take * sizeof(scmplx));
		rx_pre_samples(buf, R_SAMPLES);
	}
	rx_stage2_hook = 0;
	out = g_rx;
}

// Decode one window of the fcmplx stream.  Returns the decoded bit count, or -1.
static int decode(const fcmplx *p, int n, MConfig &parsed, std::vector<unsigned char> &bits)
{
	MConfig cfg{};
	cfg.bw = parsed.bw;
	cfg.wn = WN_2;
	cfg.ilen = I_S;
	cfg.ck = CK_7;
	cfg.n = 0;
	cfg.m = 1;
	rx_config(cfg);
	appd_rx_init(cfg);

	g_bits.clear();
	appd_rx_set_max_blocks(64);      // a preamble may be followed by many blocks
	modem_set_output_hook(bithook);
	int bo = 0;
	bool ok = appd_rx_process(p, n, parsed, bo);
	modem_set_output_hook(0);
	bits = g_bits;
	return ok ? (int)bits.size() : -1;
}

// Bit differences between a payload and decoded bits, for the first nbits bits.
static int bit_errors(const std::vector<unsigned char> &payload,
                      const std::vector<unsigned char> &bits, int nbits)
{
	int err = 0;
	int n = nbits < (int)bits.size() ? nbits : (int)bits.size();
	for (int i = 0; i < n; i++) {
		int want = (payload[(size_t)i / 8] >> (7 - (i % 8))) & 1;
		if ((int)bits[(size_t)i] != want) err++;
	}
	err += nbits - n;
	return err;
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(int argc, char **argv)
{
	setbuf(stdout, NULL);
	const int bw_khz = 3, wn = 6, ilen = I_M;      // 3 kHz, WID 6, medium interleaver
	MConfig cfg{};
	if (!control_bw_from_khz(bw_khz, cfg.bw)) return 1;
	cfg.wn = (Wn)wn;
	cfg.ilen = (Ilen)ilen;
	cfg.ck = CK_7;
	cfg.n = 0;
	cfg.m = 1;
	const int nbits = iinfo[cfg.bw][wn][ilen].n_in_bits;
	const int nbytes = nbits / 8;
	const int frames = iinfo[cfg.bw][wn][ilen].n_frames;
	if (nbits <= 0) { printf("no such mode\n"); return 1; }
	printf("profile: %d kHz WID %d ilen %d, %d bits/block (%d bytes), %d frames\n",
	       bw_khz, wn, ilen, nbits, nbytes, frames);

	const int NB = (argc > 1) ? atoi(argv[1]) : 3;   // blocks after one preamble
	std::vector<unsigned char> payload((size_t)nbytes * NB);
	for (int i = 0; i < (int)payload.size(); i++) payload[(size_t)i] = (unsigned char)(i * 37 + 11);

	// ---------------------------------------------------------------- Part A
	// One preamble, NB blocks.
	std::vector<scmplx> txA;
	{
		g_tx.clear();
		tx_conv_init();
		tx_scrambler_init();
		tx_init();
		tx_sample_hook = txhook;
		tx_config(cfg);
		modem_set_tx_params(cfg);
		tx_preamble();
		printf("A: after preamble %zu samples\n", g_tx.size());
		tx_data_reset();
		tx_data(payload.data(), (int)payload.size());
		printf("A: after data %zu samples\n", g_tx.size());
		tx_flush();
		printf("A: after flush %zu samples\n", g_tx.size());
		tx_sample_hook = 0;
		txA = g_tx;
	}
	std::vector<fcmplx> rxA;
	capture(txA, rxA);
	printf("A: capture %zu samples from %zu tx samples\n", rxA.size(), txA.size());
	MConfig pA{};
	pA.bw = cfg.bw;
	std::vector<unsigned char> bitsA;
	int gotA = decode(rxA.data(), (int)rxA.size(), pA, bitsA);
	printf("A: one preamble + %d blocks: %d bits decoded", NB, gotA);
	if (gotA > 0) {
		printf(", %d errors against block 1 (%d bits)",
		       bit_errors(payload, bitsA, nbits), nbits);
	}
	printf("\n");
	bool multi_ok = (gotA >= nbits * NB);
	// Per-block error map over everything decoded: a block that is transmitted wrong shows
	// here as well as in the service path, which separates a TX fault from a receiver one.
	if (gotA > 0) {
		const int decoded_blocks = gotA / nbits;
		size_t total = 0;
		for (int k = 0; k < decoded_blocks; k++) {
			const int lo = k * nbits;
			int be = 0, first = -1;
			for (int i = 0; i < nbits; i++) {
				const int want = (payload[(size_t)(lo + i) / 8] >> (7 - ((lo + i) % 8))) & 1;
				const int got = (int)bitsA[(size_t)(lo + i)];
				if (want != got) { if (first < 0) first = i; be++; }
			}
			total += (size_t)be;
			if (be) printf("A: block %d: %d of %d bits wrong, first at %d\n", k + 1, be, nbits, first);
		}
		printf("A: %d blocks decoded, %zu bit errors of %d\n", decoded_blocks, total, gotA);
		if (decoded_blocks < NB) multi_ok = false;
	}
	printf("A: multi-block decode %s\n", multi_ok ? "WORKS" : "FAILED");

	// ---------------------------------------------------------------- Part B
	// One preamble per block, concatenated.
	if (NB > 4) {
		printf("gate 2: %s\n", multi_ok ? "PASS" : "FAIL");
		return multi_ok ? 0 : 1;
	}
	std::vector<scmplx> txB;
	for (int k = 0; k < NB; k++) {
		std::vector<unsigned char> blk(payload.begin() + (size_t)k * nbytes,
		                               payload.begin() + (size_t)(k + 1) * nbytes);
		g_tx.clear();
		tx_sample_hook = txhook;
		if (!control_tx_ilen(bw_khz, wn, ilen, blk.data(), nbytes)) {
			printf("B: TX rejected\n");
			return 1;
		}
		tx_sample_hook = 0;
		txB.insert(txB.end(), g_tx.begin(), g_tx.end());
	}
	std::vector<fcmplx> rxB;
	capture(txB, rxB);

	const int sps = appd_rx_get_sps();
	const int pre_syms = 10 * winpre[cfg.bw];
	const int block_syms = frames * (ksym[cfg.bw][wn] + usym[cfg.bw][wn]);
	const long burst = (long)(pre_syms + block_syms) * sps;
	// The shaper emits one block of silence at the end of each burst; allow for it.
	int b_ok = 0, b_err = 0;
	for (int k = 0; k < NB; k++) {
		long off = (long)k * burst;
		if (off >= (long)rxB.size()) { printf("B: block %d past the capture\n", k + 1); continue; }
		int len = (int)((long)rxB.size() - off);
		MConfig pB{};
		pB.bw = cfg.bw;
		std::vector<unsigned char> bitsB;
		int gotB = decode(rxB.data() + off, len, pB, bitsB);
		std::vector<unsigned char> blk(payload.begin() + (size_t)k * nbytes,
		                               payload.begin() + (size_t)(k + 1) * nbytes);
		int err = gotB < 0 ? nbits : bit_errors(blk, bitsB, nbits);
		printf("B: block %d at sample %ld: %d bits, %d errors\n", k + 1, off, gotB, err);
		if (gotB >= nbits && err == 0) b_ok++;
		else b_err++;
	}
	printf("B: %d/%d blocks decoded exactly\n", b_ok, NB);

	const double sym_rate = (double)sr_off[cfg.bw][0];
	const double pre_ms = 1000.0 * (double)pre_syms / sym_rate;
	const double blk_ms = 1000.0 * (double)block_syms / sym_rate;
	printf("preamble %.1f ms, block %.1f ms, overhead %.1f%%\n",
	       pre_ms, blk_ms, 100.0 * pre_ms / (pre_ms + blk_ms));

	printf("gate 2: %s\n", (multi_ok || b_ok == NB) ? "PASS" : "FAIL");
	return (multi_ok || b_ok == NB) ? 0 : 1;
}
