// consume_test.cpp : Gate 3 of the streaming plan -- the consumed-samples API.
//
// Two bursts (one preamble each) are concatenated and decoded by successive calls to
// appd_rx_process_ex(): the first call must report the span it decoded, and the second
// must pick up the next burst from exactly there without overlap or loss.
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
static void bithook(const uint8_t *b, int n) { g_bits.assign(b, b + n); }

// Run a captured burst through the receive front end, as the streaming service would, and
// keep the resulting symbol stream.
static void capture(const std::vector<scmplx> &tx, std::vector<fcmplx> &out)
{
	MConfig cfg{};
	cfg.bw = BW_3;
	cfg.wn = WN_2;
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

// Decode a window with the offline path, also returning where it started and how much it
// consumed.
static int decode_ex(const fcmplx *p, int n, MConfig &parsed, std::vector<unsigned char> &bits,
                     int &start, int &consumed)
{
	MConfig cfg{};
	cfg.bw = BW_3;
	cfg.wn = WN_2;
	cfg.ilen = I_S;
	cfg.ck = CK_7;
	cfg.n = 0;
	cfg.m = 1;
	rx_config(cfg);
	appd_rx_init(cfg);

	g_bits.clear();
	modem_set_output_hook(bithook);
	int bo = 0;
	bool ok = appd_rx_process_ex(p, n, parsed, bo, start, consumed);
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
	return err + (nbits - n);
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(void)
{
	setbuf(stdout, NULL);
	const int bw_khz = 3, wn = 6, ilen = I_M;
	MConfig cfg{};
	if (!control_bw_from_khz(bw_khz, cfg.bw)) return 1;
	const int nbits = iinfo[cfg.bw][wn][ilen].n_in_bits;
	const int nbytes = nbits / 8;
	const int frames = iinfo[cfg.bw][wn][ilen].n_frames;
	if (nbits <= 0) return 1;

	const int NB = 2;
	std::vector<unsigned char> payload((size_t)nbytes * NB);
	for (int i = 0; i < (int)payload.size(); i++) payload[(size_t)i] = (unsigned char)(i * 53 + 7);

	// Two bursts, one preamble each, concatenated as a stream would be.
	std::vector<scmplx> tx;
	for (int k = 0; k < NB; k++) {
		std::vector<unsigned char> blk(payload.begin() + (size_t)k * nbytes,
		                               payload.begin() + (size_t)(k + 1) * nbytes);
		g_tx.clear();
		tx_sample_hook = txhook;
		if (!control_tx_ilen(bw_khz, wn, ilen, blk.data(), nbytes)) return 1;
		tx_sample_hook = 0;
		tx.insert(tx.end(), g_tx.begin(), g_tx.end());
	}
	std::vector<fcmplx> rx;
	capture(tx, rx);

	const int sps = appd_rx_get_sps();
	const int pre_syms = 10 * winpre[cfg.bw];
	const int block_syms = frames * (ksym[cfg.bw][wn] + usym[cfg.bw][wn]);
	const long burst = (long)(pre_syms + block_syms) * sps;
	printf("two bursts of %ld samples each, capture %zu samples\n", burst, rx.size());

	int fails = 0;
	int off = 0;
	for (int k = 0; k < NB; k++) {
		MConfig parsed{};
		parsed.bw = cfg.bw;
		std::vector<unsigned char> bits;
		int start = -1, consumed = -1;
		int got = decode_ex(rx.data() + off, (int)rx.size() - off, parsed, bits, start, consumed);
		std::vector<unsigned char> blk(payload.begin() + (size_t)k * nbytes,
		                               payload.begin() + (size_t)(k + 1) * nbytes);
		const int err = got < 0 ? nbits : bit_errors(blk, bits, nbits);
		printf("call %d: buffer offset %d, start %d, consumed %d, %d bits, %d errors\n",
		       k + 1, off, start, consumed, got, err);
		if (got < nbits || err != 0) fails++;
		if (consumed <= start || start < 0) fails++;
		// The next call starts after what this one consumed.
		off += consumed;
		// The preamble of the next burst was at k*burst; the API should have consumed
		// roughly one burst, not less.
		if (consumed < burst / 2) fails++;
	}
	// The whole stream should have been walked, not re-read.
	printf("gate 3: %s (walked %d samples of %zu, %d bursts)\n",
	       fails ? "FAIL" : "PASS", off, rx.size(), NB);
	return fails ? 1 : 0;
}
