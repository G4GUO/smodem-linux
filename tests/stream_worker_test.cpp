// stream_worker_test.cpp : Gate 5 of the streaming plan -- the continuous receive worker.
//
// A sender block-modulates a numbered payload, an RxWorker decodes continuously, and the
// consumer checks every block is delivered once, in order, byte exact.  Runs in real time
// by default (one block per block period), or as fast as the DSP goes with --fast.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <atomic>
#include <chrono>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>
#include "mdefs.h"
#include "tables.h"
#include "block/block_modem.h"
#include "block/rx_worker.h"

static std::deque<scmplx> g_q;
static std::mutex g_qmu;

// Loopback source: hand up to n samples to the modem, without blocking.
static int queue_read(scmplx *out, int n)
{
	std::lock_guard<std::mutex> lk(g_qmu);
	int got = 0;
	while (got < n && !g_q.empty()) {
		out[got++] = g_q.front();
		g_q.pop_front();
	}
	return got;
}

// Loopback sink: append the transmitter's samples for the receiver to read.
static void queue_write(const scmplx *s, int n)
{
	std::lock_guard<std::mutex> lk(g_qmu);
	g_q.insert(g_q.end(), s, s + n);
}

// Append a big-endian 32-bit field to a byte buffer.
static void put_u32(std::vector<uint8_t> &b, uint32_t v)
{
	b[0] = (uint8_t)(v >> 24); b[1] = (uint8_t)(v >> 16);
	b[2] = (uint8_t)(v >> 8);  b[3] = (uint8_t)v;
}

// Read a big-endian 32-bit field from a byte buffer.
static uint32_t get_u32(const std::vector<uint8_t> &b)
{
	return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(int argc, char **argv)
{
	setbuf(stdout, NULL);
	double secs = (argc > 1) ? atof(argv[1]) : 30.0;
	bool fast = (argc > 2 && strcmp(argv[2], "--fast") == 0);

	BlockModem modem;
	BlockProfile prof;
	prof.bandwidth_khz = 3;
	prof.waveform_id = 6;
	prof.interleaver = I_M;
	prof.constraint_length = CK_7;
	if (!modem.configure(prof)) { printf("configure failed\n"); return 1; }
	modem.set_io(queue_read, queue_write);

	const int nb = modem.block_bytes();
	if (nb < 16) { printf("block too small\n"); return 1; }
	const double block_s = (double)modem.block_samples() / (double)(sr_off[0][0] * appd_rx_get_sps());
	printf("profile %d kHz WID %d ilen %d: %d bytes, %.2f s per block, %s\n",
	       prof.bandwidth_khz, prof.waveform_id, prof.interleaver, nb, block_s,
	       fast ? "as fast as possible" : "real time");

	RxWorker worker(modem);
	worker.start();

	std::atomic<bool> sending{true};
	std::atomic<uint32_t> sent{0};
	std::thread sender([&] {
		uint32_t idx = 0;
		auto next = std::chrono::steady_clock::now();
		while (sending.load()) {
			std::vector<uint8_t> payload((size_t)nb);
			for (int j = 4; j < nb; j++) payload[(size_t)j] = (uint8_t)((idx * 13 + j * 29) & 0xFF);
			put_u32(payload, idx);
			if (!modem.transmit_block(payload, true)) break;
			idx++;
			sent.store(idx);
			if (!fast) {
				next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
					std::chrono::duration<double>(block_s));
				std::this_thread::sleep_until(next);
			}
		}
	});

	const auto t0 = std::chrono::steady_clock::now();
	uint32_t expect = 0;
	long got = 0, missing = 0, dup = 0, order = 0, bytes_bad = 0;
	while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < secs) {
		RxBlock b;
		if (!worker.pop(b, std::chrono::milliseconds(500))) {
			continue;
		}
		uint32_t idx = get_u32(b.bytes);
		if (idx != expect) {
			if (idx > expect) { missing += (long)(idx - expect); }
			else dup++;
			order++;
		}
		for (int j = 4; j < (int)b.bytes.size() && j < nb; j++) {
			if (b.bytes[(size_t)j] != (uint8_t)((idx * 13 + j * 29) & 0xFF)) { bytes_bad++; break; }
		}
		expect = idx + 1;
		got++;
	}
	sending.store(false);
	if (sender.joinable()) sender.join();
	worker.stop();

	const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	printf("ran %.1f s: sent %u, received %ld, missing %ld, duplicate/out-of-order %ld, "
	       "payload errors %ld\n", dt, sent.load(), got, missing, dup, bytes_bad);
	printf("worker: decoded %ld, dropped %ld, queued %zu\n",
	       worker.decoded(), worker.dropped(), worker.queued());
	// One block in flight at the end is expected (sent but not yet decoded).
	const long unacked = (long)sent.load() - got - missing;
	printf("unacknowledged at the end: %ld\n", unacked);
	// One block may be in flight when the run ends; everything sent before that must
	// have arrived, once, in order, byte exact.
	const long short_by = (long)sent.load() - got;
	// In fast mode the sender deliberately outruns the decoder, so only the integrity
	// checks apply; in real time everything sent must arrive.
	const bool pass = (missing == 0 && dup == 0 && bytes_bad == 0 && got > 0 &&
	                   short_by >= 0 && (fast || short_by <= 1));
	printf("gate 5: %s\n", pass ? "PASS" : "FAIL");
	return pass ? 0 : 1;
}
