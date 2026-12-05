// block_service_test.cpp : Gate 4 of the streaming plan -- the block service, 100 blocks.
//
// Loopback through BlockModem with an in-process sample queue: every transmitted block is
// captured, fed back through the receive front end, and decoded by receive_block().  The
// payloads are checked byte for byte.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <chrono>
#include <deque>
#include <vector>
#include "mdefs.h"
#include "block/block_modem.h"

static std::deque<scmplx> g_queue;

// Loopback source: hand up to n samples to the modem, without blocking.
static int queue_read(scmplx *out, int n)
{
	int got = 0;
	while (got < n && !g_queue.empty()) {
		out[got++] = g_queue.front();
		g_queue.pop_front();
	}
	return got;
}

// Loopback sink: append the transmitter's samples for the receiver to read.
static void queue_write(const scmplx *s, int n)
{
	g_queue.insert(g_queue.end(), s, s + n);
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(void)
{
	setbuf(stdout, NULL);
	BlockModem m;
	BlockProfile prof;
	prof.bandwidth_khz = 3;
	prof.waveform_id = 6;
	prof.interleaver = I_M;
	prof.constraint_length = CK_7;
	if (!m.configure(prof)) { printf("configure failed\n"); return 1; }
	m.set_io(queue_read, queue_write);

	const int nb = m.block_bytes();
	const int ns = m.block_samples();
	if (nb <= 0) { printf("bad profile\n"); return 1; }
	printf("profile: %d kHz WID %d ilen %d, %d bytes/block, %d samples/block\n",
	       prof.bandwidth_khz, prof.waveform_id, prof.interleaver, nb, ns);
	if (nb > 4096) { printf("test buffer too small\n"); return 1; }

	const int N = 100;
	int ok = 0, bad = 0, errs = 0;
	double tx_us = 0, rx_us = 0;
	const auto t_all = std::chrono::steady_clock::now();
	for (int i = 0; i < N; i++) {
		std::vector<uint8_t> payload((size_t)nb);
		for (int j = 0; j < nb; j++)
			payload[(size_t)j] = (uint8_t)((i * 7 + j * 31) & 0xFF);

		auto t0 = std::chrono::steady_clock::now();
		if (!m.transmit_block(payload, true)) { printf("block %d: TX failed\n", i + 1); bad++; break; }
		auto t1 = std::chrono::steady_clock::now();

		auto rx = m.receive_block(std::chrono::milliseconds(5000));
		auto t2 = std::chrono::steady_clock::now();
		tx_us += std::chrono::duration<double, std::micro>(t1 - t0).count();
		rx_us += std::chrono::duration<double, std::micro>(t2 - t1).count();

		if (!rx) { printf("block %d: no decode\n", i + 1); bad++; continue; }
		if ((int)rx->bytes.size() != nb) {
			printf("block %d: %zu bytes, expected %d\n", i + 1, rx->bytes.size(), nb);
			bad++;
			continue;
		}
		int e = 0;
		for (int j = 0; j < nb; j++)
			if (rx->bytes[(size_t)j] != payload[(size_t)j]) e++;
		if (e) { printf("block %d: %d byte errors\n", i + 1, e); bad++; }
		else ok++;
		errs += e;
	}
	const double all = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_all).count();
	printf("%d/%d blocks exact, %d bad, %d byte errors, %.1f s total (%.1f ms/block)\n",
	       ok, N, bad, errs, all, 1000.0 * all / (double)N);
	printf("mean transmit %.1f ms, mean receive %.1f ms\n", tx_us / 1000.0 / N, rx_us / 1000.0 / N);
	printf("gate 4: %s\n", (ok == N) ? "PASS" : "FAIL");
	return (ok == N) ? 0 : 1;
}
