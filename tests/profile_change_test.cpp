// profile_change_test.cpp : can the interface be reconfigured between bursts?
//
//   make RADIO=0 profilechangetest      (run with SMODEM_NO_READER=1)
//
// Each profile change is stop / configure / start, which is the sequence the socket
// spec's SET_PROFILE asks for (profile changes happen between bursts, never during one).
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
static std::mutex g_mu;

// Loopback source: hand up to n samples to the modem, without blocking.
static int queue_read(scmplx *out, int n)
{
	std::lock_guard<std::mutex> lk(g_mu);
	int got = 0;
	while (got < n && !g_q.empty()) { out[got++] = g_q.front(); g_q.pop_front(); }
	return got;
}

// Loopback sink: append the transmitter's samples for the receiver to read.
static void queue_write(const scmplx *s, int n)
{
	std::lock_guard<std::mutex> lk(g_mu);
	g_q.insert(g_q.end(), s, s + n);
}

// One mismatch direction: a two-block medium burst, received by a service configured
// with a different interleaver.  Reports bytes delivered and the bit errors in them.
struct MismatchResult { size_t got; size_t expect; size_t bad; };

// One mismatch case: a medium burst received by a service configured for another
// interleaver; returns the bytes delivered and the bit errors in them.
static MismatchResult mismatch_run(int rx_ilen)
{
	MismatchResult res{0, 0, 0};
	ModemConfig a;
	a.bandwidth_khz = 3; a.waveform_id = 6; a.interleaver = I_M; a.constraint_length = CK_7;

	// Transmit with the receiver stopped, so the samples of the burst are just queued.
	Modem tx;
	tx.set_io(queue_read, queue_write);
	if (tx.configure(a) != MODEM_OK) return res;
	const size_t tb = tx.block_bits();
	std::vector<uint8_t> payload((2 * tb + 7) / 8, 0);
	for (size_t b = 0; b < 2 * tb; b++)
		if ((b * 37) % 13 < 6) payload[b / 8] = (uint8_t)(payload[b / 8] | (0x80u >> (b % 8)));
	{ std::lock_guard<std::mutex> lk(g_mu); g_q.clear(); }
	const long sent = tx.transmit_data(payload.data(), 2 * tb);
	res.expect = (size_t)(sent > 0 ? sent / 8 : 0);

	Modem rx;
	ModemConfig b = a;
	b.interleaver = (Ilen)rx_ilen;
	rx.set_io(queue_read, queue_write);
	if (rx.configure(b) != MODEM_OK) return res;

	std::mutex mu;
	std::vector<uint8_t> gotv;
	rx.set_data_callback([&](const uint8_t *bits, size_t nbits) {
		std::lock_guard<std::mutex> lk(mu);
		gotv.insert(gotv.end(), bits, bits + nbits / 8);
	});
	rx.start_receive();
	const auto dl = std::chrono::steady_clock::now() + std::chrono::seconds(30);
	while (std::chrono::steady_clock::now() < dl) {
		{ std::lock_guard<std::mutex> lk(mu); if (gotv.size() >= res.expect) break; }
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}
	rx.stop_receive();
	std::lock_guard<std::mutex> lk(mu);
	res.got = gotv.size();
	for (size_t i = 0; i < (gotv.size() < payload.size() ? gotv.size() : payload.size()); i++)
		for (int k = 0; k < 8; k++) {
			const int w = (payload[i] >> (7 - k)) & 1;
			const int g = (gotv[i] >> (7 - k)) & 1;
			if (w != g) res.bad++;
		}
	return res;
}


// Three bursts of different modes, generated back to back, received by one service whose
// configuration matches none of them.  This is the "cope with anything it receives" case.
struct MixedResult { size_t got; size_t expect; size_t bad; };

// Three bursts of different modes in one stream, received by a configuration that matches
// none of them.
static MixedResult mixed_run(void)
{
	MixedResult res{0, 0, 0};
	struct Burst { int wn, ilen; int blocks; };
	const Burst bursts[] = {
		{ 5, I_S, 1 },      // short blocks
		{ 6, I_L, 1 },      // long blocks, the widest window
		{ 5, I_M, 2 },      // medium, two blocks after one preamble
	};
	std::vector<uint8_t> expect_bits;
	std::vector<uint8_t> expect_bytes;
	size_t total_bits = 0;

	{ std::lock_guard<std::mutex> lk(g_mu); g_q.clear(); }
	for (const Burst &b : bursts) {
		Modem tx;
		ModemConfig cfg;
		cfg.bandwidth_khz = 3;
		cfg.waveform_id = b.wn;
		cfg.interleaver = b.ilen;
		cfg.constraint_length = CK_7;
		tx.set_io(queue_read, queue_write);
		if (tx.configure(cfg) != MODEM_OK) { printf("  tx configure failed\n"); return res; }
		const size_t bits = tx.block_bits() * (size_t)b.blocks;
		std::vector<uint8_t> payload((bits + 7) / 8, 0);
		for (size_t i = 0; i < bits; i++)
			if ((i * 37 + b.wn) % 13 < 6) payload[i / 8] = (uint8_t)(payload[i / 8] | (0x80u >> (i % 8)));
		if (tx.transmit_data(payload.data(), bits) < 0) { printf("  tx failed\n"); return res; }
		for (size_t i = 0; i < bits; i++)
			expect_bits.push_back((payload[i / 8] >> (7 - (i % 8))) & 1);
		total_bits += bits;
		printf("  burst: WID %d ilen %d, %d block(s), %zu bits\n", b.wn, b.ilen, b.blocks, bits);
	}
	res.expect = (total_bits + 7) / 8;

	Modem rx;
	ModemConfig cfg;
	cfg.bandwidth_khz = 3;
	cfg.waveform_id = 6;          // matches none of the bursts
	cfg.interleaver = I_M;
	cfg.constraint_length = CK_7;
	rx.set_io(queue_read, queue_write);
	if (rx.configure(cfg) != MODEM_OK) { printf("  rx configure failed\n"); return res; }
	std::mutex mu;
	std::vector<uint8_t> gotv;
	rx.set_data_callback([&](const uint8_t *bits, size_t nbits) {
		std::lock_guard<std::mutex> lk(mu);
		gotv.insert(gotv.end(), bits, bits + nbits / 8);
	});
	rx.start_receive();
	const auto dl = std::chrono::steady_clock::now() + std::chrono::seconds(120);
	while (std::chrono::steady_clock::now() < dl) {
		{ std::lock_guard<std::mutex> lk(mu); if (gotv.size() >= res.expect) break; }
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}
	rx.stop_receive();
	std::lock_guard<std::mutex> lk(mu);
	res.got = gotv.size();
	for (size_t i = 0; i < total_bits && i / 8 < gotv.size(); i++) {
		const int g = (gotv[i / 8] >> (7 - (i % 8))) & 1;
		if (g != expect_bits[i]) res.bad++;
	}
	if (res.got < res.expect) res.bad += (res.expect - res.got) * 8;
	return res;
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(void)
{
	setbuf(stdout, NULL);
	struct Profile { int bw, wn, ilen; const char *name; };
	const Profile profs[] = {
		{ 3, 5, I_M, "3 kHz WID 5 medium" },
		{ 3, 6, I_S, "3 kHz WID 6 short " },
		{ 6, 5, I_M, "6 kHz WID 5 medium" },
		{ 3, 5, I_M, "3 kHz WID 5 medium" },
	};

	Modem m;
	std::vector<uint8_t> received;
	std::mutex rx_mu;
	std::atomic<size_t> rx_bytes{0};
	bool callbacks_set = false;
	int err = 0;

	for (size_t i = 0; i < sizeof(profs) / sizeof(profs[0]); i++) {
		m.stop_receive();     // never reconfigure under a running demodulator

		ModemConfig cfg;
		cfg.bandwidth_khz = profs[i].bw;
		cfg.waveform_id = profs[i].wn;
		cfg.interleaver = profs[i].ilen;
		cfg.constraint_length = CK_7;
		const auto t0 = std::chrono::steady_clock::now();
		if (m.configure(cfg) != MODEM_OK) {
			printf("%s: configure rejected (%s)\n", profs[i].name, m.error_text(m.last_error()));
			err++;
			continue;
		}
		const double cfg_ms = std::chrono::duration<double, std::milli>(
			std::chrono::steady_clock::now() - t0).count();

		// A radio build reinstalls the radio source in configure(), so a loopback source
		// has to be set again after every call.
		m.set_io(queue_read, queue_write);
		if (!callbacks_set) {
			m.set_data_callback([&](const uint8_t *b, size_t n) {
				std::lock_guard<std::mutex> lk(rx_mu);
				received.insert(received.end(), b, b + n / 8);
				rx_bytes = received.size();
			});
			m.set_dcd_callback([](bool on) { printf("  DCD %s\n", on ? "on" : "off"); });
			callbacks_set = true;
		}

		const size_t bb = m.block_bits();
		const size_t want = 2 * bb;
		printf("%s: %zu bits/block, configure %.1f ms\n", profs[i].name, bb, cfg_ms);

		std::vector<uint8_t> payload((want + 7) / 8, 0);
		for (size_t b = 0; b < want; b++)
			if ((b * 37 + i * 11) % 13 < 6) payload[b / 8] = (uint8_t)(payload[b / 8] | (0x80u >> (b % 8)));
		{
			std::lock_guard<std::mutex> lk(rx_mu);
			received.clear();
			rx_bytes = 0;
		}
		{
			std::lock_guard<std::mutex> lk(g_mu);
			g_q.clear();      // nothing from the previous profile may reach the new one
		}

		m.start_receive();
		const long sent = m.transmit_data(payload.data(), want);
		if (sent < 0) {
			printf("  transmit_data: %s\n", m.error_text((int)sent));
			err++;
			continue;
		}
		const size_t expect = (size_t)sent / 8;
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(90);
		while (rx_bytes.load() < expect && std::chrono::steady_clock::now() < deadline)
			std::this_thread::sleep_for(std::chrono::milliseconds(20));

		const size_t got = rx_bytes.load();
		if (got < expect) {
			printf("  short: %zu of %zu bytes\n", got, expect);
			err++;
			continue;
		}
		std::lock_guard<std::mutex> lk(rx_mu);
		size_t bad = 0;
		for (size_t b = 0; b < want; b++) {
			const int w = (payload[b / 8] >> (7 - (b % 8))) & 1;
			const int g = (received[b / 8] >> (7 - (b % 8))) & 1;
			if (w != g) bad++;
		}
		printf("  %zu bytes, %zu bit errors of %zu\n", got, bad, want);
		if (bad) err++;
	}

	m.stop_receive();
	printf("profile change: %s\n", err ? "FAIL" : "PASS");

	// ---------------------------------------------------------------- mismatch
	// The service sizes its window in configure(); the demodulator takes the block length
	// from the preamble.  Show both directions of a disagreement.
	{
		struct Case { int ilen; const char *name; };
		const Case cases[] = { { I_S, "short " }, { I_M, "medium" }, { I_L, "long  " } };
		for (const Case &c : cases) {
			const MismatchResult r = mismatch_run(c.ilen);
			printf("\nreceiver configured %s against a medium burst: %zu of %zu bytes, "
			       "%zu bit errors\n", c.name, r.got, r.expect, r.bad);
		}
	}
	{
		printf("\nmixed stream: three bursts, receiver configured WID 6 medium for all of them\n");
		const MixedResult r = mixed_run();
		printf("  received %zu of %zu bytes, %zu bit errors\n", r.got, r.expect, r.bad);
		if (r.bad) err++;
		printf("mixed stream: %s\n", r.bad ? "FAIL" : "PASS");
	}
	return err ? 1 : 0;
}
