// radio_demo.cpp : attach the modem to a pair of Radioberry boards over UDP and send one
// interleaver block across the bench.
//
// This is the radio counterpart of examples/loopback_demo.cpp.  The difference is only how
// samples travel: no set_io() call, so the modem uses the Radioberry transport, which is
// HPSDR Protocol 1 over UDP.  Everything else -- configuration, callbacks, blocking
// transmit, the receive thread -- is identical.
//
// Point it at the boards with the environment (the defaults are the bench boards):
//
//   SMODEM_TX_IP=10.168.1.33   transmit board
//   SMODEM_RX_IP=10.168.1.23   receive board (defaults to the tx board, i.e. one radio)
//   SMODEM_RADIO_MODEL=radioberry|hermeslite2   board profile (default radioberry)
//   SMODEM_RADIO_PORT=1024     daemon UDP port, both boards
//   SMODEM_TX_PORT, SMODEM_RX_PORT   per-board overrides
//   SMODEM_RADIO_RATE=48000    ADC rate: 48000, 96000, 192000 or 384000
//   SMODEM_RADIO_FREQ=14000000 dial frequency, Hz
//   SMODEM_RADIO_DRIVE=64      tx drive word, SMODEM_RADIO_GAIN=96 receive gain
//   SMODEM_RADIO_KEYUP=600     key-up settling, ms (silence before the preamble)
//
// Build and run with the radio:
//
//   make RADIO=1 demo-radio
//
// A link check: the example transmits one block, the receiver decodes it, and the bytes are
// compared.  On one radio (TX_IP == RX_IP) it cannot work: transmitting means not receiving.
#include "block/modem.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#ifdef __RADIO__
#include "radio.h"
extern "C" {
#include "radioberry.h"
}
#endif

static const char *env_or(const char *name, const char *dflt)
{
	const char *v = getenv(name);
	return (v && *v) ? v : dflt;
}

int main()
{
#ifndef __RADIO__
	printf("built without the radio: rebuild with RADIO=1 (or without -DSMODEM_NO_RADIO)\n");
	return 2;
#else
	const char *model = env_or("SMODEM_RADIO_MODEL", "radioberry");
	const char *tx_ip = env_or("SMODEM_TX_IP", env_or("SMODEM_RADIO_IP", "10.168.1.33"));
	const char *rx_ip = env_or("SMODEM_RX_IP", env_or("SMODEM_RADIO_IP", tx_ip));
	const int port = atoi(env_or("SMODEM_RADIO_PORT", "0"));   // 0: the library default
	printf("radio: %s, tx %s:%d, rx %s:%d, rate %s Hz, dial %s Hz\n", model, tx_ip,
	       port ? port : RB_DEFAULT_PORT, rx_ip, port ? port : RB_DEFAULT_PORT,
	       env_or("SMODEM_RADIO_RATE", "48000"), env_or("SMODEM_RADIO_FREQ", "14000000"));

	// HPSDR Protocol 1 datagrams are fixed: 1032 bytes, 126 samples per packet.
	printf("protocol 1: %d-byte datagrams, %d samples per packet\n", RB_PACKET_SIZE,
	       RB_SAMPLES_PER_PACKET);

	// Discovery says whether the daemon is reachable before the modem uses it.
	{
		rb_info info;
		if (rb_discover(tx_ip, (uint16_t)port, &info, 500) == RB_OK)
			printf("discovery: tx board %s, gateware %d.%d, board id 0x%02X, %d receivers\n",
			       info.ip, info.gateware_major, info.gateware_minor, info.board_id,
			       info.nrx);
		else
			printf("discovery: no reply from %s (continuing; open will report the error)\n", tx_ip);
	}

	if (radioberry_open() < 0) {
		printf("radio open failed: %s\n", radioberry_error());
		return 1;
	}

	Modem modem;
	ModemConfig cfg;                 // 3 kHz, waveform 6, I_M, K=7
	cfg.bandwidth_khz = 3;
	cfg.waveform_id = 6;
	cfg.interleaver = I_M;
	cfg.constraint_length = CK_7;
	if (modem.configure(cfg) != MODEM_OK) {
		printf("configure failed: %s\n", modem.error_text(modem.last_error()));
		radioberry_close();
		return 1;
	}

	std::mutex mu;
	std::vector<uint8_t> got;
	bool have_block = false, dcd_now = false;
	modem.set_data_callback([&](const uint8_t *bits, size_t nbits) {
		std::lock_guard<std::mutex> lk(mu);
		got.assign(bits, bits + nbits / 8);
		have_block = true;
	});
	modem.set_dcd_callback([&](bool dcd) { dcd_now = dcd; });

	modem.start_receive();

	const size_t nbytes = modem.block_bits() / 8;
	std::vector<uint8_t> tx(nbytes);
	for (size_t i = 0; i < tx.size(); i++) tx[i] = (uint8_t)(i * 37u + 11u);

	const auto t0 = std::chrono::steady_clock::now();
	const long sent = modem.transmit_data(tx.data(), tx.size() * 8);
	if (sent < 0) {
		printf("transmit failed: %s\n", modem.error_text((int)sent));
		modem.stop_receive();
		radioberry_close();
		return 1;
	}

	// One block plus key-up and the receiver's interleaver: allow 30 s.
	for (int i = 0; i < 300 && !have_block; i++)
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	modem.stop_receive();
	radioberry_close();

	const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
	                    std::chrono::steady_clock::now() - t0).count();
	bool same = false;
	{
		std::lock_guard<std::mutex> lk(mu);
		same = have_block && got.size() == tx.size() && !memcmp(got.data(), tx.data(), tx.size());
	}
	printf("sent %ld bits (%zu bytes), decoded %zu bytes in %lld ms, DCD %d -> %s\n",
	       sent, tx.size(), got.size(), (long long)ms, (int)dcd_now, same ? "PASS" : "FAIL");
	return same ? 0 : 1;
#endif
}
