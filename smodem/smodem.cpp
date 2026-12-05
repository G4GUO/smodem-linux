// smodem.cpp : entry point and operator command loop.
//
// The application is driven by lines on stdin (or by -c "cmd; cmd"):
//
//   tx <bw_khz> <wn>       transmit one burst: bandwidth and waveform only
//   rx <bw_khz> [seconds]  capture and decode one burst (default 20 s)
//   freq <hz>              dial frequency, both boards
//   drive <0..255>         transmit PA drive word
//   gain <0..255>          receive gain word
//   help | quit
//
// TX configures the mode from the command; RX needs only the bandwidth because the
// mode travels in the preamble's waveform ID.  A decoded burst is compared with the
// last payload transmitted by this process when the modes match.
#include "stdafx.h"
#include <atomic>
#include <chrono>
#include <thread>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <string>
#include <iostream>
#include <vector>
#include "mdefs.h"
#include "tables.h"
#include "radio.h"
#include "control.h"

static std::atomic<bool> m_running{true};

// SIGINT handler: ask the command loop to stop.
static void on_signal(int)
{
	m_running = false;
}

// Sleep for a whole number of milliseconds.
static void sleep_ms(int ms)
{
	std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

// ---------------------------------------------------------------- RX capture

static std::vector<fcmplx> g_cap;

// Receive hook that stores the capture for the legacy rx command.
static void capture_hook(fcmplx s) { g_cap.push_back(s); }

static scmplx g_rx_buff[R_SAMPLES];

// ---------------------------------------------------------------- TX

static std::vector<unsigned char> g_last_payload;
static int g_last_bw = -1, g_last_wn = -1;
static long g_rx_errors = -1;      // -1: no burst decoded
static long g_rx_bits = 0;

// Transmit one payload (or a continuous stream) at a profile; the legacy CLI's tx command.
static bool do_tx(int bw_khz, int wn, int ilen = I_S, bool continuous = false,
                  bool quiet = false)
{
	MConfig cfg{};
	if (!control_bw_from_khz(bw_khz, cfg.bw)) {
		printf("tx: %d kHz is not one of 3, 6, 9, ..., 48\n", bw_khz);
		return false;
	}
	if (wn < 0 || wn > 13) {
		printf("tx: waveform %d is out of range 0..13\n", wn);
		return false;
	}
	if (wn == WN_4 && (bw_khz == 9 || bw_khz == 18)) {
		printf("tx: waveform 4 is not defined at %d kHz\n", bw_khz);
		return false;
	}
	if (ilen < I_S || ilen > I_L) {
		printf("tx: interleave %d is out of range 1..3\n", ilen);
		return false;
	}
	const int nbits = iinfo[cfg.bw][wn][ilen].n_in_bits;
	if (nbits <= 0) {
		printf("tx: waveform %d has no data at %d kHz with interleave %d\n",
		       wn, bw_khz, ilen);
		return false;
	}
	const int nbytes = nbits / 8;
	// A payload that differs from the last one but stays recognisable in a hex dump.
	std::vector<unsigned char> payload((size_t)nbytes);
	for (int i = 0; i < nbytes; i++)
		payload[(size_t)i] = (unsigned char)(0x5a ^ (i * 37) ^ (nbits & 0xFF));

#ifdef __RADIO__
	if (!continuous) {
		radioberry_got_to_receive();      // unkey if a previous burst was cut short
		sleep_ms(50);
	}
#endif
	if (!control_tx_ilen(bw_khz, wn, ilen, payload.data(), nbytes)) {
		printf("tx: the transmitter rejected this configuration\n");
		return false;
	}
#ifdef __RADIO__
	// Let the last block drain out of the PA before dropping PTT.  A continuous run
	// keeps the carrier up between bursts instead.
	if (!continuous) {
		sleep_ms(100);
		radioberry_got_to_receive();
	}
#endif

	g_last_payload = payload;
	g_last_bw = bw_khz;
	g_last_wn = wn;
	if (!quiet)
		printf("tx: %d kHz waveform %d, %d bytes (%d bits), interleave %d, K=7\n",
		       bw_khz, wn, nbytes, nbits, ilen);
	return true;
}

// Repeat bursts back to back for a fixed time.  Used when the transmitter is being
// monitored from another radio: the carrier stays up between bursts, so there is no
// key-up silence and the receiver can always find a preamble.
static void do_txloop(int bw_khz, int wn, double secs, int ilen = I_S)
{
	const auto t0 = std::chrono::steady_clock::now();
	int n = 0;
	printf("txloop: %d kHz waveform %d, interleave %d, for %.0f s\n",
	       bw_khz, wn, ilen, secs);
	while (m_running) {
		const double dt = std::chrono::duration<double>(
			std::chrono::steady_clock::now() - t0).count();
		if (dt >= secs) break;
		if (!do_tx(bw_khz, wn, ilen, true, true)) {
			printf("txloop: burst failed at %.1f s\n", dt);
			break;
		}
		n++;
		if (n % 10 == 0)
			printf("txloop: %d bursts, %.0f s\n", n, dt);
	}
#ifdef __RADIO__
	radioberry_got_to_receive();
#endif
	const double dt = std::chrono::duration<double>(
		std::chrono::steady_clock::now() - t0).count();
	printf("txloop: %d bursts in %.1f s\n", n, dt);
}

// ---------------------------------------------------------------- RX

static bool do_rx(int bw_khz, double secs)
{
	MConfig cfg{};
	if (!control_bw_from_khz(bw_khz, cfg.bw)) {
		printf("rx: %d kHz is not one of 3, 6, 9, ..., 48\n", bw_khz);
		return false;
	}
	cfg.wn = WN_2;
	cfg.ilen = I_S;
	cfg.ck = CK_7;
	cfg.n = 0;
	cfg.m = 1;

	// Set the front end up before capturing: the radio's receive rate follows the
	// bandwidth, so it has to match the stream that is being recorded.
	rx_config(cfg);
	const int sps = appd_rx_get_sps();
	const long want = (long)(secs * (double)sps * (double)sr_off[cfg.bw][0]) + 1;
	if (want <= 0) {
		printf("rx: bad capture length\n");
		return false;
	}

	g_cap.clear();
	g_cap.reserve((size_t)want);
	g_rx_errors = -1;
	g_rx_bits = 0;
	rx_stage2_hook = capture_hook;
#ifdef __RADIO__
	radioberry_got_to_receive();          // drop anything queued while transmitting
#endif
	while (m_running && (long)g_cap.size() < want) {
#ifdef __RADIO__
		if (radioberry_receive_samples(g_rx_buff, R_SAMPLES) != R_SAMPLES) {
			printf("rx: radio read failed: %s\n", radioberry_error());
			break;
		}
		rx_pre_samples(g_rx_buff, R_SAMPLES);
#else
		break;
#endif
	}
	rx_stage2_hook = 0;
	{
		double pw = 0, pk = 0;
		for (const fcmplx &q : g_cap) {
			const double a = (double)q.re * q.re + (double)q.im * q.im;
			pw += a;
			if (a > pk) pk = a;
		}
		const double rms = g_cap.empty() ? 0.0 : sqrt(pw / (double)g_cap.size());
		printf("rx: captured %zu samples (%.1f s at %d sps), rms %.4f peak %.4f\n",
		       g_cap.size(), (double)g_cap.size() / ((double)sps * (double)sr_off[cfg.bw][0]),
		       sps, rms, sqrt(pk));
	}
	if (g_cap.empty())
		return false;

	{
		const char *d = getenv("SMODEM_RXDUMP");
		if (d && *d) {
			FILE *f = fopen(d, "wb");
			if (f) {
				for (const fcmplx &q : g_cap) { fwrite(&q.re, 4, 1, f); fwrite(&q.im, 4, 1, f); }
				fclose(f);
				printf("rx: dumped %zu samples to %s\n", g_cap.size(), d);
			}
		}
	}

	MConfig parsed{};
	std::vector<unsigned char> bits;
	bool ok = control_rx(bw_khz, g_cap, parsed, bits);
	if (!ok) {
		printf("rx: no burst decoded\n");
		return false;
	}
	printf("rx: %d kHz waveform %d, interleave %d, K=%s, %zu bits, %d frames\n",
	       bw_khz, parsed.wn, (int)parsed.ilen, parsed.ck == CK_9 ? "9" : "7",
	       bits.size(), (int)iinfo[parsed.bw][parsed.wn][parsed.ilen].n_frames);

	if (g_last_bw == bw_khz && g_last_wn == parsed.wn &&
	    (int)g_last_payload.size() * 8 == (int)bits.size()) {
		int err = 0, first = -1;
		for (int i = 0; i < (int)bits.size(); i++) {
			const unsigned char want_bit =
				(unsigned char)((g_last_payload[(size_t)i / 8] >> (7 - (i % 8))) & 1);
			if (bits[(size_t)i] != want_bit) { err++; if (first < 0) first = i; }
		}
		printf("rx: payload %d/%d bit errors (first %d)\n", err, (int)bits.size(), first);
		g_rx_errors = err;
		g_rx_bits = (long)bits.size();
		return err == 0;
	}
	g_rx_errors = 0;
	g_rx_bits = 0;
	return true;
}

// Transmit and receive at the same time, on the two boards: the capture runs in a
// thread while the burst goes out, then the capture thread decodes it.
static bool do_txrx(int bw_khz, int wn, double secs)
{
	bool rx_ok = false;
	std::thread r([&] { rx_ok = do_rx(bw_khz, secs); });
	sleep_ms(300);                        // let the receiver settle before keying
	const bool tx_ok = do_tx(bw_khz, wn);
	r.join();
	return tx_ok && rx_ok;
}

// A long run: repeat transmit/capture/decode cycles and aggregate.  Used for soak
// tests and for BER runs that outlast a single burst.
static void do_soak(int bw_khz, int wn, int bursts, double secs)
{
	long total_err = 0, total_bits = 0;
	int decoded = 0, clean = 0, failed = 0;
	const auto t0 = std::chrono::steady_clock::now();
	for (int i = 0; i < bursts && m_running; i++) {
		const bool ok = do_txrx(bw_khz, wn, secs);
		if (g_rx_errors >= 0) {
			decoded++;
			total_err += g_rx_errors;
			total_bits += g_rx_bits;
			if (g_rx_errors == 0) clean++;
		} else {
			failed++;
		}
		printf("soak: burst %d/%d %s%s", i + 1, bursts, ok ? "ok" : "FAIL",
		       g_rx_errors >= 0 ? "" : " (no decode)\n");
		if (g_rx_errors >= 0) printf("\n");
	}
	const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	printf("soak: %d bursts in %.1f s, %d decoded (%d clean), %d undecoded, "
	       "%ld/%ld bit errors, BER %.3g\n",
	       bursts, dt, decoded, clean, failed, total_err, total_bits,
	       total_bits ? (double)total_err / (double)total_bits : 0.0);
}

// ---------------------------------------------------------------- commands

static void usage(void)
{
	printf("commands:\n"
	       "  tx <bw_khz> <wn>        transmit one burst (waveform 0..13)\n"
	       "  rx <bw_khz> [seconds]   capture and decode (default 20 s)\n"
	       "  txrx <bw_khz> <wn> [s]  transmit and capture at the same time\n"
	       "  soak <bw_khz> <wn> <n> [s]  repeat txrx n times and aggregate the BER\n"
	       "  txloop <bw_khz> <wn> <s>    transmit bursts back to back, carrier up\n"
	       "  freq <hz>               dial frequency, both boards\n"
	       "  drive <0..255>          transmit PA drive\n"
	       "  gain <0..255>           receive gain\n"
	       "  quit\n");
}

// Parse and run one command line (from -c or stdin).
static bool run_command(const std::string &line)
{
	char buf[256];
	snprintf(buf, sizeof(buf), "%s", line.c_str());
	char *tok = strtok(buf, " \t\r\n");
	if (!tok) return true;
	const std::string cmd(tok);

	if (cmd == "quit" || cmd == "exit" || cmd == "q")
		return false;
	if (cmd == "help" || cmd == "?") { usage(); return true; }

	if (cmd == "tx") {
		char *a = strtok(0, " \t\r\n");
		char *b = strtok(0, " \t\r\n");
		char *c = strtok(0, " \t\r\n");
		if (!a || !b) { printf("tx needs <bw_khz> <wn> [ilen]\n"); return true; }
		do_tx(atoi(a), atoi(b), c ? atoi(c) : I_S);
		return true;
	}
	if (cmd == "txloop") {
		char *a = strtok(0, " \t\r\n");
		char *b = strtok(0, " \t\r\n");
		char *c = strtok(0, " \t\r\n");
		char *e = strtok(0, " \t\r\n");
		if (!a || !b || !c) { printf("txloop needs <bw_khz> <wn> <seconds> [ilen]\n"); return true; }
		do_txloop(atoi(a), atoi(b), atof(c), e ? atoi(e) : I_S);
		return true;
	}
	if (cmd == "soak") {
		char *a = strtok(0, " \t\r\n");
		char *b = strtok(0, " \t\r\n");
		char *c = strtok(0, " \t\r\n");
		char *d = strtok(0, " \t\r\n");
		if (!a || !b || !c) { printf("soak needs <bw_khz> <wn> <bursts> [seconds]\n"); return true; }
		do_soak(atoi(a), atoi(b), atoi(c), d ? atof(d) : 6.0);
		return true;
	}
	if (cmd == "txrx") {
		char *a = strtok(0, " \t\r\n");
		char *b = strtok(0, " \t\r\n");
		char *c = strtok(0, " \t\r\n");
		if (!a || !b) { printf("txrx needs <bw_khz> <wn> [seconds]\n"); return true; }
		const double secs = c ? atof(c) : 20.0;
		const bool ok = do_txrx(atoi(a), atoi(b), secs);
		printf(ok ? "ok\n" : "failed\n");
		return true;
	}
	if (cmd == "rx") {
		char *a = strtok(0, " \t\r\n");
		char *b = strtok(0, " \t\r\n");
		if (!a) { printf("rx needs <bw_khz> [seconds]\n"); return true; }
		const double secs = b ? atof(b) : 20.0;
		const bool ok = do_rx(atoi(a), secs);
		printf(ok ? "ok\n" : "failed\n");
		return true;
	}
	if (cmd == "freq" || cmd == "drive" || cmd == "gain") {
		char *a = strtok(0, " \t\r\n");
		if (!a) { printf("%s needs a value\n", cmd.c_str()); return true; }
#ifdef __RADIO__
		if (cmd == "freq") {
			int rc = radioberry_set_frequency(atof(a));
			printf(rc < 0 ? "freq: failed\n" : "freq: %.6f MHz\n", atof(a) / 1e6);
		} else {
			printf("%s: set from the environment at open time; re-run with "
			       "SMODEM_RADIO_%s\n", cmd.c_str(), cmd == "drive" ? "DRIVE" : "GAIN");
		}
#else
		printf("%s: no radio in this build (RADIO=0)\n", cmd.c_str());
#endif
		return true;
	}
	printf("unknown command '%s'; try help\n", cmd.c_str());
	return true;
}

// CLI entry point: open the radio if built with it, then run the command loop.
int main(int argc, char **argv)
{
#ifdef __RADIO__
	if (radioberry_open() < 0)
		fprintf(stderr, "radio: %s (continuing without it)\n", radioberry_error());
	{
		const char *f = getenv("SMODEM_RADIO_FREQ");
		radioberry_set_frequency((f && *f) ? atof(f) : 14e6);
	}
	radioberry_got_to_duplex();
#endif
	tx_conv_init();
	tx_scrambler_init();
	tx_init();

	std::signal(SIGINT, on_signal);
	std::signal(SIGTERM, on_signal);

	setbuf(stdout, NULL);
	printf("smodem: %s build%s\n", __DATE__,
#ifdef __RADIO__
	       ", radio enabled"
#else
	       ", DSP only (RADIO=0)"
#endif
	);
	usage();

	// One-shot: -c "tx 3 5; rx 3 20"
	if (argc >= 3 && strcmp(argv[1], "-c") == 0) {
		std::string all(argv[2]);
		size_t pos = 0;
		while (m_running && pos <= all.size()) {
			size_t semi = all.find(';', pos);
			const std::string one = all.substr(pos, semi == std::string::npos ? std::string::npos : semi - pos);
			if (!one.empty() && !run_command(one)) break;
			if (semi == std::string::npos) break;
			pos = semi + 1;
		}
#ifdef __RADIO__
		radioberry_close();
#endif
		return 0;
	}

	// Interactive or piped: read commands until EOF or quit.
	std::string line;
	while (m_running) {
		printf("smodem> ");
		if (!std::getline(std::cin, line)) break;
		if (!run_command(line)) break;
	}
	printf("\n");
#ifdef __RADIO__
	radioberry_close();
#endif
	return 0;
}
