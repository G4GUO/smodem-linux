// modem.h : the modem-facing interface an ARQ layer wants.
//
//   Modem m;
//   m.configure({3, 6, I_M, CK_7});
//   long sent = m.transmit_data(buf, bits);      // null-stuffed, keyed, blocking
//   m.set_data_callback(...); m.set_dcd_callback(...);
//   m.start_receive();                           // receive runs in its own thread
//
// transmit_data() null-stuffs the caller's bits up to a whole number of interleaver
// blocks, keys the transmitter, sends the whole thing and blocks until it has gone, then
// unkeys.  It returns the number of bits transmitted (including the stuffing) or a
// negative ModemError.
//
// The receive thread signals DCD when blocks start to decode and drops it once no block
// has decoded for a couple of block periods.
#ifndef MODEM_H
#define MODEM_H

#include <stdint.h>
#include <atomic>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>
#include "mdefs.h"
#include "block_modem.h"

enum ModemError {
	MODEM_OK = 0,
	MODEM_ERR_CONFIG = -1,
	MODEM_ERR_TX = -2,
	MODEM_ERR_BUSY = -3,
	MODEM_ERR_STATE = -4,
};

struct ModemConfig {
	int bandwidth_khz = 3;
	int waveform_id = 6;
	int interleaver = I_M;
	int constraint_length = CK_7;
};

class Modem {
public:
	// One decoded block: nbits is block_bits() (the block is always whole; the caller's
	// framing carries any shorter length).
	using DataFn = std::function<void(const uint8_t *bits, size_t nbits)>;
	using DcdFn = std::function<void(bool dcd)>;

	Modem() = default;
	~Modem() { stop_receive(); }        // the receive thread must not outlive the object

	int configure(const ModemConfig &cfg);

	// Send length_in_bits from buffer, null-stuffed to whole blocks.  Blocks until the
	// transmission has completed.  Returns the transmitted bit count (>= length_in_bits)
	// or a negative ModemError.
	long transmit_data(const uint8_t *buffer, size_t length_in_bits);

	void start_receive();
	void stop_receive();
	bool receiving() const { return m_run.load(); }

	void set_data_callback(DataFn fn) { m_data = std::move(fn); }
	void set_dcd_callback(DcdFn fn) { m_dcd = std::move(fn); }
	bool dcd() const { return m_dcd_state.load(); }

	size_t block_bits() const { return (size_t)m_block.block_bits(); }
	// What the sample callbacks exchange: samples per second of the modem's own stream, and
	// the samples in one configured block (for timers).  A set_io transport must deliver
	// shaped, 16-bit I/Q at modem_rate().
	int modem_rate() const { return m_block.modem_rate(); }
	int block_samples() const { return m_block.block_samples(); }
	int last_error() const { return m_last_error.load(); }
	const char *error_text(int e) const;

	// Sample I/O override: the radio by default, an in-process loopback in tests.
	void set_io(BlockModem::ReadFn read, BlockModem::WriteFn write) { m_block.set_io(read, write); }

private:
	void rx_loop();
	// DCD loss interval for a block of this many samples: one and a half block periods.
	int block_period_ms(int samples) const;

	BlockModem m_block;
	std::thread m_thread;
	std::atomic<bool> m_run{false};
	std::atomic<bool> m_dcd_state{false};
	std::atomic<int>  m_last_error{MODEM_OK};
	std::atomic<bool> m_tx_busy{false};

	DataFn m_data;
	DcdFn  m_dcd;
	int    m_dcd_timeout_ms = 4000;
	bool   m_configured = false;
};

#endif
