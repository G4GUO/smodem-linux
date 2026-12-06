// loopback_demo.cpp : the smallest complete integration of the in-process modem API.
//
// Transmits one interleaver block of bytes at 3 kHz, waveform 6, medium interleaver, K=7,
// loops the transmitter's samples straight back into the receiver (no radio), and checks that
// the decoded block comes back byte for byte.
//
// Build with the rest of the tree:
//   make demo && ./bin/loopback_demo
#include "block/modem.h"

#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

int main()
{
	Modem modem;
	ModemConfig cfg;
	cfg.bandwidth_khz = 3;
	cfg.waveform_id = 6;
	cfg.interleaver = I_M;
	cfg.constraint_length = CK_7;
	if (modem.configure(cfg) != MODEM_OK) {
		printf("configure failed: %s\n", modem.error_text(modem.last_error()));
		return 1;
	}

	// Sample loopback: the transmitter's samples go into a queue, the receiver pulls them out.
	std::mutex mu;
	std::condition_variable cv;
	std::deque<scmplx> q;
	std::vector<uint8_t> got;
	std::mutex got_mu;
	bool have_block = false, dcd_now = false;

	modem.set_io(
	    [&](scmplx *out, int n) -> int {
		    std::unique_lock<std::mutex> lk(mu);
		    cv.wait_for(lk, std::chrono::milliseconds(100),
		                [&] { return !q.empty() || !modem.receiving(); });
		    int k = 0;
		    while (k < n && !q.empty()) {
			    out[k++] = q.front();
			    q.pop_front();
		    }
		    return k;
	    },
	    [&](const scmplx *s, int n) {
		    std::lock_guard<std::mutex> lk(mu);
		    for (int i = 0; i < n; i++) q.push_back(s[i]);
		    cv.notify_one();
	    });

	modem.set_data_callback([&](const uint8_t *bits, size_t nbits) {
		std::lock_guard<std::mutex> lk(got_mu);
		got.assign(bits, bits + nbits / 8);   // the modem hands over whole bits/bytes
		have_block = true;
	});
	modem.set_dcd_callback([&](bool dcd) { dcd_now = dcd; });

	modem.start_receive();

	// One whole block so the payload needs no framing to be checked here.
	const size_t nbytes = modem.block_bits() / 8;
	std::vector<uint8_t> tx(nbytes);
	for (size_t i = 0; i < tx.size(); i++) tx[i] = (uint8_t)(i * 37u + 11u);

	const auto t0 = std::chrono::steady_clock::now();
	const long sent = modem.transmit_data(tx.data(), tx.size() * 8);
	if (sent < 0) {
		printf("transmit failed: %s\n", modem.error_text((int)sent));
		modem.stop_receive();
		return 1;
	}

	// Wait for the block to come back (one block is a few seconds at these rates).
	for (int i = 0; i < 300 && !have_block; i++)
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	modem.stop_receive();

	const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
	                    std::chrono::steady_clock::now() - t0).count();
	bool same = have_block && got.size() == tx.size() && !memcmp(got.data(), tx.data(), tx.size());
	printf("sent %ld bits (%zu bytes), decoded %zu bytes in %lld ms, DCD %d -> %s\n",
	       sent, tx.size(), got.size(), (long long)ms, (int)dcd_now, same ? "PASS" : "FAIL");
	return same ? 0 : 1;
}
