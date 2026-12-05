// air_test.cpp : the Modem interface over the air between two Radioberries.
//
// One board transmits, the other receives, in this process (SMODEM_TX_IP and
// SMODEM_RX_IP select them).  No loopback: the transmit samples go out of one radio and
// the receive thread decodes what the other radio hears.
//
//   SMODEM_TX_IP=10.168.1.33 SMODEM_RX_IP=10.168.1.23 ./obj/airtest [bw] [wn] [ilen] [bits]
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <chrono>
#include <mutex>
#include <thread>
#include <vector>
#include "mdefs.h"
#include "tables.h"
#include "radio.h"
#include "block/modem.h"

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(int argc, char **argv)
{
	setbuf(stdout, NULL);

	const int bw_khz = (argc > 1) ? atoi(argv[1]) : 3;
	const int wn = (argc > 2) ? atoi(argv[2]) : 6;
	const int ilen = (argc > 3) ? atoi(argv[3]) : I_M;

	if (radioberry_open() < 0) {
		printf("radio open failed\n");
		return 1;
	}

	Modem m;
	ModemConfig cfg;
	cfg.bandwidth_khz = bw_khz;
	cfg.waveform_id = wn;
	cfg.interleaver = ilen;
	cfg.constraint_length = CK_7;
	if (m.configure(cfg) != MODEM_OK) {
		printf("configure failed: %s\n", m.error_text(m.last_error()));
		radioberry_close();
		return 1;
	}
	const size_t block_bits = m.block_bits();
	const size_t payload_bits = (argc > 4) ? (size_t)atol(argv[4]) : block_bits + block_bits / 2;

	std::mutex mu;
	std::vector<uint8_t> received;
	int blocks = 0;
	int dcd_on = 0, dcd_off = 0;
	std::chrono::steady_clock::time_point t_dcd;
	const auto t_start = std::chrono::steady_clock::now();
	m.set_data_callback([&](const uint8_t *bits, size_t nbits) {
		std::lock_guard<std::mutex> lk(mu);
		const double t = std::chrono::duration<double>(
			std::chrono::steady_clock::now() - t_start).count();
		printf("block %d at %.1f s: %02X %02X %02X %02X\n", blocks + 1, t,
		       bits[0], bits[1], bits[2], bits[3]);
		received.insert(received.end(), bits, bits + nbits / 8);
		blocks++;
	});
	m.set_dcd_callback([&](bool on) {
		if (on) { dcd_on++; t_dcd = std::chrono::steady_clock::now(); }
		else dcd_off++;
		printf("DCD %s\n", on ? "asserted" : "lost");
	});

	// A numbered payload, so a mis-ordered or corrupted block shows up.
	std::vector<uint8_t> payload((payload_bits + 7) / 8, 0);
	for (size_t i = 0; i < payload_bits; i++) {
		const bool bit = ((i * 37 + (i >> 4) * 11) % 13) < 6;
		if (bit) payload[i / 8] = (uint8_t)(payload[i / 8] | (0x80u >> (i % 8)));
	}
	printf("%d kHz WID %d ilen %d: block %zu bits, payload %zu bits (%zu bytes)\n",
	       bw_khz, wn, ilen, block_bits, payload_bits, payload.size());

	// Wrap the radio read so the sample flow against wall time is visible.
	std::atomic<long> rx_total{0};
	const auto t_open = std::chrono::steady_clock::now();
	m.set_io([&](scmplx *buf, int n) {
		const int got = radioberry_receive_samples(buf, n);
		if (got > 0) {
			const long total = rx_total.fetch_add(got) + got;
			const double wall = std::chrono::duration<double>(
				std::chrono::steady_clock::now() - t_open).count();
			static long next_print = 0;
			if (total >= next_print) {
				printf("rx %.1f s of samples at %.1f s wall\n",
				       (double)total / 48000.0, wall);
				next_print = total + 48000 * 2;
			}
		}
		return got;
	}, BlockModem::WriteFn());

	m.start_receive();
	std::this_thread::sleep_for(std::chrono::milliseconds(300));   // let the receiver settle

	const auto t0 = std::chrono::steady_clock::now();
	const long sent = m.transmit_data(payload.data(), payload_bits);
	const auto t_tx = std::chrono::steady_clock::now();
	if (sent < 0) {
		printf("transmit_data failed: %s\n", m.error_text((int)sent));
		m.stop_receive();
		radioberry_close();
		return 1;
	}
	printf("transmit_data returned %ld bits (%ld stuffed)\n",
	       sent, sent - (long)payload_bits);

	// Wait for the far end to deliver the whole transmission (plus some margin).
	const size_t expect = (size_t)sent / 8;
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
	while (std::chrono::steady_clock::now() < deadline) {
		{
			std::lock_guard<std::mutex> lk(mu);
			if (received.size() >= expect) break;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(20));
	}
	const auto t_rx = std::chrono::steady_clock::now();
	printf("stopping the receive thread...\n");
	m.stop_receive();
	printf("receive thread stopped; closing the radio\n");
	radioberry_close();
	printf("radio closed\n");

	const double tx_s = std::chrono::duration<double>(t_tx - t0).count();
	const double rx_s = std::chrono::duration<double>(t_rx - t0).count();
	std::lock_guard<std::mutex> lk(mu);
	printf("payload starts %02X %02X %02X %02X\n", payload[0], payload[1], payload[2], payload[3]);
	printf("sent %ld bits, received %zu bytes in %d blocks (expected %zu), %.1f s air, %.1f s to decode\n",
	       sent, received.size(), blocks, expect, tx_s, rx_s);

	int err = 0;
	if (received.size() < expect) {
		printf("short: %zu of %zu bytes\n", received.size(), expect);
		err++;
	} else {
		size_t bit_errors = 0, stuff_errors = 0, first_bad = (size_t)-1;
		for (size_t i = 0; i < payload_bits; i++) {
			const int want = (payload[i / 8] >> (7 - (i % 8))) & 1;
			const int got = (received[i / 8] >> (7 - (i % 8))) & 1;
			if (want != got) { if (first_bad == (size_t)-1) first_bad = i; bit_errors++; }
		}
		for (size_t i = payload_bits; i < expect * 8; i++)
			if ((received[i / 8] >> (7 - (i % 8))) & 1) stuff_errors++;
		printf("payload: %zu bit errors of %zu (BER %.2e), first at %ld; stuffing: %zu non-zero\n",
		       bit_errors, payload_bits, (double)bit_errors / (double)payload_bits,
		       first_bad == (size_t)-1 ? (long)-1 : (long)first_bad, stuff_errors);
		// Per-block error map: a single bad block, a run of them, or an ordering error
		// each look different here, which localises a continuation fault quickly.
		for (size_t b = 0; b < expect * 8 / block_bits; b++) {
			const size_t lo = b * block_bits;
			const size_t hi = std::min(lo + block_bits, payload_bits);
			size_t be = 0, first = (size_t)-1;
			for (size_t i = lo; i < hi; i++) {
				const int want = (payload[i / 8] >> (7 - (i % 8))) & 1;
				const int got = (received[i / 8] >> (7 - (i % 8))) & 1;
				if (want != got) { if (first == (size_t)-1) first = i; be++; }
			}
			if (be)
				printf("  block %zu: %zu of %zu bits wrong, first at %ld\n",
				       b + 1, be, hi - lo, first == (size_t)-1 ? -1L : (long)(first - lo));
		}
		if (bit_errors || stuff_errors) err++;
	}
	printf("DCD: %d assertions, %d losses\n", dcd_on, dcd_off);
	printf("air test: %s\n", err ? "FAIL" : "PASS");
	return err ? 1 : 0;
}
