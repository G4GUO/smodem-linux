// modem_api_test.cpp : the simple interface an ARQ layer asked for.
//
//   sent = m.transmit_data(buffer, bits);   // stuffed, keyed, blocking
//   receive runs in a thread and signals DCD / loss of DCD
//
// The loopback carries the samples, so this exercises the same path the radio uses.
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
#include "block/modem.h"

static std::deque<scmplx> g_q;
static std::mutex g_qmu;
static int queue_read(scmplx *out, int n)
{
	std::lock_guard<std::mutex> lk(g_qmu);
	int got = 0;
	while (got < n && !g_q.empty()) { out[got++] = g_q.front(); g_q.pop_front(); }
	return got;
}
static void queue_write(const scmplx *s, int n)
{
	std::lock_guard<std::mutex> lk(g_qmu);
	g_q.insert(g_q.end(), s, s + n);
}

int main(void)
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

	// A payload that is not a whole number of blocks; the modem must stuff it.
	const size_t payload_bits = block_bits + block_bits / 3;
	std::vector<uint8_t> payload((payload_bits + 7) / 8, 0);
	for (size_t i = 0; i < payload_bits; i++)
		if ((i * 37 + (i >> 3)) % 7 < 3) payload[i / 8] = (uint8_t)(payload[i / 8] | (0x80u >> (i % 8)));

	std::vector<uint8_t> received;
	std::atomic<int> dcd_events{0};
	std::atomic<bool> dcd_state{false};
	m.set_data_callback([&](const uint8_t *bits, size_t nbits) {
		received.insert(received.end(), bits, bits + nbits / 8);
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
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
	while (received.size() < expect_bytes && std::chrono::steady_clock::now() < deadline)
		std::this_thread::sleep_for(std::chrono::milliseconds(20));

	// Then wait for DCD to drop (the receiver is idle).
	const auto dcd_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
	while (dcd_state.load() && std::chrono::steady_clock::now() < dcd_deadline)
		std::this_thread::sleep_for(std::chrono::milliseconds(20));
	m.stop_receive();

	int err = 0;
	if (sent < 0) { printf("transmit_data error %ld: %s\n", sent, m.error_text((int)sent)); err++; }
	if ((size_t)sent != expect_bytes * 8) { printf("sent %ld, expected %zu\n", sent, expect_bytes * 8); err++; }
	if (received.size() < expect_bytes) { printf("received %zu of %zu bytes\n", received.size(), expect_bytes); err++; }
	else {
		for (size_t i = 0; i < payload_bits; i++) {
			int want = (payload[i / 8] >> (7 - (i % 8))) & 1;
			int got = (received[i / 8] >> (7 - (i % 8))) & 1;
			if (want != got) { err++; break; }
		}
		// The stuffing must be zeros.
		for (size_t i = payload_bits; i < expect_bytes * 8; i++)
			if ((received[i / 8] >> (7 - (i % 8))) & 1) { printf("stuffing is not zero at bit %zu\n", i); err++; break; }
	}
	printf("dcd events %d, received %zu bytes, %d errors\n", dcd_events.load(), received.size(), err);
	if (dcd_events.load() < 2) { printf("DCD did not assert and drop\n"); err++; }
	printf("modem api: %s\n", err ? "FAIL" : "PASS");
	return err ? 1 : 0;
}
