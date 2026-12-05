// modem_api_test.cpp : the simple interface an ARQ layer asked for.
//
//   sent = m.transmit_data(buffer, bits);   // stuffed, keyed, blocking
//   receive runs in a thread and signals DCD / loss of DCD
//
// The loopback carries the samples, so this exercises the same path the radio uses.
//
//   make RADIO=0 modematest [blocks]
//
// With no argument the payload is one and a third blocks, so the null stuffing is
// exercised.  With a block count the payload is exactly that many blocks, which drives
// one preamble and many interleaver blocks through the service, then a second one-block
// burst after a gap to check that the receiver acquires a new transmission.
//
// The loopback queues a whole burst at once, while the service keeps its sample ring at
// eight seconds; a long burst therefore needs SMODEM_NO_READER=1 to read the source
// directly, which is what the air test's decoder is given by the radio's own pacing.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>
#include "mdefs.h"
#include "tables.h"
#include "block/modem.h"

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
	Modem m;
	ModemConfig cfg;
	cfg.bandwidth_khz = 3;
	cfg.waveform_id = 6;
	cfg.interleaver = I_M;
	cfg.constraint_length = CK_7;
	if (m.configure(cfg) != MODEM_OK) { printf("configure failed\n"); return 1; }
	m.set_io(queue_read, queue_write);

	const size_t block_bits = m.block_bits();
	printf("block %zu bits (%zu bytes)\n", block_bits, block_bits / 8);

	// No argument: a payload that is not a whole number of blocks, so the modem must
	// stuff it.  A block count: exactly that many whole blocks.
	const int whole_blocks = (argc > 1) ? atoi(argv[1]) : 0;
	const size_t payload_bits = whole_blocks > 0 ? (size_t)whole_blocks * block_bits
	                                             : block_bits + block_bits / 3;
	std::vector<uint8_t> payload((payload_bits + 7) / 8, 0);
	for (size_t i = 0; i < payload_bits; i++)
		if ((i * 37 + (i >> 3)) % 7 < 3) payload[i / 8] = (uint8_t)(payload[i / 8] | (0x80u >> (i % 8)));

	std::vector<uint8_t> received;
	std::mutex rx_mu;
	std::atomic<size_t> rx_bytes{0};
	std::atomic<int> dcd_events{0};
	std::atomic<bool> dcd_state{false};
	const auto t_start = std::chrono::steady_clock::now();
	m.set_data_callback([&](const uint8_t *bits, size_t nbits) {
		const double t = std::chrono::duration<double>(
			std::chrono::steady_clock::now() - t_start).count();
		std::lock_guard<std::mutex> lk(rx_mu);
		received.insert(received.end(), bits, bits + nbits / 8);
		rx_bytes = received.size();
		printf("block %zu at %.2f s: %zu bits, total %zu bytes (%02X %02X %02X %02X)\n",
		       received.size() / (size_t)(block_bits / 8) + 1, t, nbits, received.size(),
		       bits[0], bits[1], bits[2], bits[3]);
	});
	m.set_dcd_callback([&](bool on) {
		dcd_events.fetch_add(1);
		dcd_state = on;
		printf("DCD %s\n", on ? "asserted" : "lost");
	});
	m.start_receive();

	const long sent = m.transmit_data(payload.data(), payload_bits);
	printf("transmit_data returned %ld bits (payload %zu, stuffed by %ld)\n",
	       sent, payload_bits, sent - (long)payload_bits);

	// Wait for the receiver to deliver both blocks.
	const size_t expect_bytes = (size_t)((sent > 0 ? sent : 0) / 8);
	// The loopback source has no pacing, so the receive thread decodes as fast as it can
	// but still in real time per block; allow for the whole transfer at roughly 2x.
	const auto deadline = std::chrono::steady_clock::now() +
	                      std::chrono::seconds(15 + 8 * (long)(whole_blocks > 0 ? whole_blocks : 1));
	while (rx_bytes.load() < expect_bytes && std::chrono::steady_clock::now() < deadline)
		std::this_thread::sleep_for(std::chrono::milliseconds(20));
	const size_t got_bytes = rx_bytes.load();

	// Then wait for DCD to drop (the receiver is idle).
	const auto dcd_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
	while (dcd_state.load() && std::chrono::steady_clock::now() < dcd_deadline)
		std::this_thread::sleep_for(std::chrono::milliseconds(20));

	// Bit errors between a payload and the received bytes, with a per-block map so a
	// continuation fault shows which interleaver block it started in.
	auto compare = [&](const std::vector<uint8_t> &rx, const std::vector<uint8_t> &want,
	                   size_t bits) -> size_t {
		size_t bad = 0;
		for (size_t i = 0; i < bits; i++) {
			const int w = (want[i / 8] >> (7 - (i % 8))) & 1;
			const int g = i / 8 < rx.size() ? (rx[i / 8] >> (7 - (i % 8))) & 1 : -1;
			if (w != g) {
				if (!bad) printf("  first wrong bit %zu\n", i);
				bad++;
			}
		}
		if (bad)
			for (size_t b = 0; b < (bits + block_bits - 1) / block_bits; b++) {
				const size_t lo = b * block_bits;
				const size_t hi = std::min(lo + block_bits, bits);
				size_t be = 0;
				for (size_t i = lo; i < hi; i++) {
					const int w = (want[i / 8] >> (7 - (i % 8))) & 1;
					const int g = i / 8 < rx.size() ? (rx[i / 8] >> (7 - (i % 8))) & 1 : -1;
					if (w != g) be++;
				}
				if (be) printf("  block %zu: %zu of %zu bits wrong\n", b + 1, be, hi - lo);
			}
		return bad;
	};

	int err = 0;
	if (sent < 0) { printf("transmit_data error %ld: %s\n", sent, m.error_text((int)sent)); err++; }
	if ((size_t)sent != expect_bytes * 8) { printf("sent %ld, expected %zu\n", sent, expect_bytes * 8); err++; }
	if (got_bytes < expect_bytes) { printf("received %zu of %zu bytes\n", got_bytes, expect_bytes); err++; }
	else {
		const size_t bad = compare(received, payload, payload_bits);
		if (bad) { printf("%zu bit errors of %zu\n", bad, payload_bits); err++; }
		// The stuffing must be zeros.
		for (size_t i = payload_bits; i < expect_bytes * 8; i++)
			if ((received[i / 8] >> (7 - (i % 8))) & 1) { printf("stuffing is not zero at bit %zu\n", i); err++; break; }
	}
	printf("dcd events %d, received %zu bytes, %d errors\n", dcd_events.load(), got_bytes, err);
	if (dcd_events.load() < 2) { printf("DCD did not assert and drop\n"); err++; }

	// A second transmission after the first has ended and the receiver has gone quiet:
	// the next burst has no relation to the first, so it must be acquired afresh.
	if (whole_blocks > 0) {
		std::this_thread::sleep_for(std::chrono::seconds(3));
		std::vector<uint8_t> payload2((size_t)block_bits / 8, 0);
		for (size_t i = 0; i < block_bits; i++)
			if ((i * 29 + 7) % 11 < 5) payload2[i / 8] = (uint8_t)(payload2[i / 8] | (0x80u >> (i % 8)));
		{
			std::lock_guard<std::mutex> lk(g_qmu);   // only the samples of the new burst
			g_q.clear();
		}
		{
			std::lock_guard<std::mutex> lk(rx_mu);
			received.clear();
			rx_bytes = 0;
		}
		const long sent2 = m.transmit_data(payload2.data(), block_bits);
		printf("second burst after a gap: transmit_data returned %ld bits\n", sent2);
		const auto dl2 = std::chrono::steady_clock::now() + std::chrono::seconds(30);
		while (rx_bytes.load() < (size_t)block_bits / 8 && std::chrono::steady_clock::now() < dl2)
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
		if ((size_t)block_bits / 8 > rx_bytes.load()) {
			printf("second burst: received %zu of %zu bytes\n", rx_bytes.load(),
			       (size_t)block_bits / 8);
			err++;
		} else {
			const size_t bad2 = compare(received, payload2, block_bits);
			if (bad2) { printf("second burst: %zu bit errors\n", bad2); err++; }
			else printf("second burst: 0 errors\n");
		}
	}
	m.stop_receive();
	printf("modem api: %s\n", err ? "FAIL" : "PASS");
	return err ? 1 : 0;
}
