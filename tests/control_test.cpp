// control_test.cpp : the operator API end to end.
// TX is given only bandwidth + waveform; RX is given only bandwidth and must
// recover the mode from the WID and the payload from the air.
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

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(void)
{
	setbuf(stdout, NULL);
	int fails = 0;
	const int bws[] = { 3, 9, 24, 48 };
	const int wns[] = { 1, 4, 8, 11 };
	for (int bi = 0; bi < 4; bi++) {
		for (int wi = 0; wi < 4; wi++) {
			const int bw = bws[bi], wn = wns[wi];
			// Waveform 4 is not defined at 9 or 18 kHz.
			if (wn == WN_4 && (bw == 9 || bw == 18)) continue;
			MConfig pcfg{};
			if (!control_bw_from_khz(bw, pcfg.bw)) { fails++; continue; }
			const int nbits = iinfo[pcfg.bw][wn][I_S].n_in_bits;
			const int nbytes = nbits / 8;
			// The 64QAM modes at the wide bandwidths exceed 4096 information bits,
			// which overflowed the old fixed 512-byte buffer.
			std::vector<unsigned char> payload((size_t)nbytes, 0);
			for (int i = 0; i < nbytes; i++) payload[(size_t)i] = (unsigned char)(i * 37 + wi * 11 + bi);

			g_tx.clear();
			tx_conv_init();
			tx_scrambler_init();
			tx_init();
			tx_sample_hook = txhook;
			bool txok = control_tx(bw, wn, payload.data(), nbytes);
			tx_sample_hook = 0;

			if (!txok) { printf("bw=%d wn=%d: TX config rejected\n", bw, wn); fails++; continue; }

			// Receive chain at the plan's rate, then the demodulator.
			MConfig cfg{};
			if (!control_bw_from_khz(bw, cfg.bw)) { fails++; continue; }
			cfg.wn = WN_2; cfg.ilen = I_S; cfg.ck = CK_7; cfg.n = 1; cfg.m = 2;
			rx_config(cfg);
			g_rx.clear();
			rx_stage2_hook = rxhook;
			std::vector<scmplx> rx(g_tx.begin(), g_tx.end());
			for (int i = 0; i < 4096; i++) { scmplx z = {0, 0}; rx.push_back(z); }
			for (size_t i = 0; i < rx.size(); i += R_SAMPLES) {
				scmplx buf[R_SAMPLES];
				memset(buf, 0, sizeof(buf));
				int take = (int)((rx.size() - i) < R_SAMPLES ? (rx.size() - i) : R_SAMPLES);
				memcpy(buf, &rx[i], (size_t)take * sizeof(scmplx));
				rx_pre_samples(buf, R_SAMPLES);
			}
			rx_stage2_hook = 0;

			MConfig parsed{};
			std::vector<unsigned char> bits;
			bool ok = control_rx(bw, g_rx, parsed, bits);
			int n = nbits;
			int err = 0;
			if (!ok || (int)bits.size() < n) err = n;
			else {
				for (int i = 0; i < n; i++) {
					int want = (payload[i / 8] >> (7 - (i % 8))) & 1;
					int got = bits[(size_t)i] ? 1 : 0;
					if (want != got) err++;
				}
			}
			bool mode_ok = (parsed.wn == wn && parsed.ilen == I_S && parsed.ck == CK_7);
			printf("bw=%d wn=%d: tx=%d rx=%d mode=%d(%d/%d/%d) errors=%d/%d\n",
			       bw, wn, (int)txok, (int)ok, (int)mode_ok,
			       (int)parsed.wn, (int)parsed.ilen, (int)parsed.ck, err, n);
			if (!ok || !mode_ok || err != 0) fails++;
		}
	}
	printf("control interface: %s\n", fails ? "FAIL" : "PASS");
	return fails ? 1 : 0;
}
