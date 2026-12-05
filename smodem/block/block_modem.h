// block_modem.h : a block-oriented modem service for a streaming caller.
//
// One preamble can be followed by any number of interleaver blocks (STREAMING-MODEM-PLAN.md,
// Gate 4); the receiver carries the demodulator's symbol timing and carrier state from one
// block to the next instead of re-acquiring.  The service hides that DSP:
//
//   BlockModem m;
//   m.configure({3, 6, I_M, CK_7});
//   m.transmit_block(bytes, true);                 // one burst
//   auto rx = m.receive_block(std::chrono::seconds(5));
//
// Samples come from and go to a pair of callbacks, so the same code runs against the
// radio (the defaults) and against an in-process loopback (the test).
#ifndef BLOCK_MODEM_H
#define BLOCK_MODEM_H

#include <stdint.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <optional>
#include <vector>
#include "mdefs.h"

struct BlockProfile {
	int bandwidth_khz = 3;
	int waveform_id = 6;
	int interleaver = I_M;          // I_S, I_M or I_L
	int constraint_length = CK_7;   // CK_7 or CK_9
};

struct RxBlock {
	BlockProfile profile;
	std::vector<uint8_t> bytes;
};

class BlockModem {
public:
	// Pull up to n samples at the modem rate.  Return the number produced, 0 on timeout.
	using ReadFn = std::function<int(scmplx *, int)>;
	// Hand over captured transmit samples.  With no write callback the transmitter sends
	// straight to the radio, as the command loop does.
	using WriteFn = std::function<void(const scmplx *, int)>;

	void set_io(ReadFn read, WriteFn write);

	bool configure(const BlockProfile &p);
	const BlockProfile &profile() const { return m_profile; }
	int block_bytes() const { return m_block_bytes; }
	int block_bits() const { return m_block_bits; }
	// The configured profile's block, in samples.  What the receiver actually waits for is
	// the block of the mode it detects; see last_block_samples().
	int block_samples() const { return m_block_samples; }
	int last_block_samples() const { return m_last_block_samples; }
	// Samples per second of the modem's own stream (symbol rate times samples/symbol).
	int modem_rate() const { return m_modem_rate; }

	// Zero-pads a short block to block_bytes().  end_of_burst unkeys the transmitter
	// after this block; consecutive blocks with false keep the carrier up.
	bool transmit_block(const std::vector<uint8_t> &block, bool end_of_burst);
	// One preamble followed by whole blocks: the continuous multi-block form.
	bool transmit_blocks(const std::vector<uint8_t> &data, bool end_of_burst);
	std::optional<RxBlock> receive_block(std::chrono::milliseconds timeout);

	// Optional reader thread: drains the sample source into a bounded ring so a slow
	// decode cannot starve the socket.  Without it, receive_block() reads the source
	// directly (used by the synchronous tests).
	void start_reader();
	void stop_reader();
	long ring_drops() const { return m_ring_drops; }

	long blocks_decoded() const { return m_decoded; }
	long blocks_failed() const { return m_failed; }

private:
	int read_samples(int want);
	void reader_loop();

	BlockProfile m_profile;
	ReadFn  m_read;
	WriteFn m_write;
	bool    m_configured = false;
	int     m_block_bytes = 0;
	int     m_block_bits = 0;
	int     m_block_samples = 0;      // the configured profile: preamble + one block
	int     m_max_block_samples = 0;  // longest block this bandwidth can carry
	int     m_preamble_samples = 0;
	int     m_modem_rate = 0;
	int     m_last_block_samples = 0; // block of the mode last decoded
	size_t  m_want = 0;               // samples the next decode needs before it is tried
	std::chrono::steady_clock::time_point m_last_probe;   // burst-presence check pacing
	std::chrono::steady_clock::time_point m_dry_since;    // first empty read of a dry spell
	bool    m_dry = false;
	int     m_sps = 1;
	std::vector<fcmplx> m_buf;
	std::deque<std::vector<uint8_t>> m_out;   // decoded blocks waiting for the caller
	long    m_decoded = 0;
	long    m_failed = 0;
	bool    m_padded = false;
	size_t  m_last_attempt = 0;

	std::thread m_reader;
	std::atomic<bool> m_reader_run{false};
	mutable std::mutex m_ring_mu;
	std::condition_variable m_ring_cv;
	std::deque<scmplx> m_ring;
	size_t m_ring_max = 48000 * 8;      // eight seconds of samples
	std::atomic<long> m_ring_drops{0};
};

#endif
