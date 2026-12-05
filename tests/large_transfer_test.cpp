// large_transfer_test.cpp : how a payload larger than one block is carried.
//
// The modem moves fixed-size blocks (block_bytes(), e.g. 768 bytes at 3 kHz WID 6
// medium).  A larger array is split by the caller, one transmit_block() per chunk, and
// the receiver's blocks are concatenated in the order they decode.  The final chunk is
// zero-padded to a full block, so the receiver always gets whole blocks and the caller
// trims to the known length.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <chrono>
#include <deque>
#include <mutex>
#include <vector>
#include "mdefs.h"
#include "tables.h"
#include "block/block_modem.h"

static std::deque<scmplx> g_q;
static std::mutex g_qmu;

// Loopback source: hand up to n samples to the modem, without blocking.
static int queue_read(scmplx *out, int n)
{
	std::lock_guard<std::mutex> lk(g_qmu);
	int got = 0;
	while (got < n && !g_q.empty()) { out[got++] = g_q.front(); g_q.pop_front(); }
	return got;
}

// Loopback sink: append the transmitter's samples for the receiver to read.
static void queue_write(const scmplx *s, int n)
{
	std::lock_guard<std::mutex> lk(g_qmu);
	g_q.insert(g_q.end(), s, s + n);
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(int argc, char **argv)
{
	setbuf(stdout, NULL);
	const size_t total = (argc > 1) ? (size_t)atol(argv[1]) : 10000;   // bytes to send

	BlockModem modem;
	BlockProfile prof;
	prof.bandwidth_khz = 3;
	prof.waveform_id = 6;
	prof.interleaver = I_M;
	prof.constraint_length = CK_7;
	if (!modem.configure(prof)) { printf("configure failed\n"); return 1; }
	modem.set_io(queue_read, queue_write);
	const size_t nb = (size_t)modem.block_bytes();
	if (nb == 0) return 1;

	// The "file": a deterministic pattern, with the length carried by the caller.
	std::vector<uint8_t> data(total);
	for (size_t i = 0; i < total; i++) data[i] = (uint8_t)((i * 37 + (i >> 8) * 11) & 0xFF);

	std::vector<uint8_t> received;
	received.reserve(total + nb);
	size_t off = 0;
	int sent_blocks = 0;
	const auto t0 = std::chrono::steady_clock::now();
	while (off < total) {
		const size_t n = (total - off < nb) ? total - off : nb;
		std::vector<uint8_t> blk(data.begin() + (long)off, data.begin() + (long)(off + n));
		if (!modem.transmit_block(blk, true)) { printf("TX failed at %zu\n", off); return 1; }
		sent_blocks++;
		auto rx = modem.receive_block(std::chrono::milliseconds(5000));
		if (!rx) { printf("no decode for block %d\n", sent_blocks); return 1; }
		received.insert(received.end(), rx->bytes.begin(), rx->bytes.end());
		off += n;
	}
	const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

	if (received.size() < total) {
		printf("short: %zu of %zu bytes\n", received.size(), total);
		return 1;
	}
	int err = 0;
	for (size_t i = 0; i < total; i++) if (received[i] != data[i]) err++;

	printf("sent %zu bytes in %d blocks of %zu; received %zu bytes (%zu padded)\n",
	       total, sent_blocks, nb, received.size(), received.size() - total);
	printf("%d byte errors in the %zu bytes of payload, %.2f s, %.2f kB/s payload\n",
	       err, total, dt, (double)total / dt / 1000.0);
	printf("large transfer: %s\n", err == 0 ? "PASS" : "FAIL");
	return err == 0 ? 0 : 1;
}
