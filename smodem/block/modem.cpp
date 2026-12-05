// modem.cpp : see modem.h.
#include "stdafx.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <chrono>
#include "mdefs.h"
#include "tables.h"
#include "radio.h"
#include "modem.h"

// Validate and install a profile.  May be called again between bursts (stop the receive
// thread first); a rejected profile leaves the previous one in place and returns MODEM_ERR_CONFIG.
int Modem::configure(const ModemConfig &c)
{
	BlockProfile p;
	p.bandwidth_khz = c.bandwidth_khz;
	p.waveform_id = c.waveform_id;
	p.interleaver = c.interleaver;
	p.constraint_length = c.constraint_length;
	if (!m_block.configure(p)) {
		m_last_error = MODEM_ERR_CONFIG;
		return MODEM_ERR_CONFIG;
	}
	if (m_block.block_bits() <= 0 || (m_block.block_bits() % 8) != 0) {
		m_last_error = MODEM_ERR_CONFIG;
		return MODEM_ERR_CONFIG;
	}

	m_dcd_timeout_ms = block_period_ms(m_block.block_samples());

#ifdef __RADIO__
	// The radio by default: the transmitter writes straight to it, the receiver reads it.
	m_block.set_io([](scmplx *s, int n) { return radioberry_receive_samples(s, n); },
	               BlockModem::WriteFn());
#endif
	m_configured = true;
	m_last_error = MODEM_OK;
	return MODEM_OK;
}

// Null-stuff the caller's bits to whole interleaver blocks, transmit them as one burst and
// block until the samples have gone out.  Returns the bits sent including the stuffing.
long Modem::transmit_data(const uint8_t *buffer, size_t length_in_bits)
{
	if (!m_configured) return MODEM_ERR_STATE;
	if (m_tx_busy.exchange(true)) return MODEM_ERR_BUSY;

	const size_t bb = (size_t)m_block.block_bits();
	if (bb == 0 || (bb % 8) != 0) { m_tx_busy = false; return MODEM_ERR_CONFIG; }

	// Null-stuff the caller's bits up to a whole number of interleaver blocks.
	const size_t nblocks = (length_in_bits == 0) ? 1 : (length_in_bits + bb - 1) / bb;
	const size_t total = nblocks * bb;
	std::vector<uint8_t> stuffed((total + 7) / 8, 0);
	for (size_t i = 0; i < length_in_bits; i++)
		if (buffer[i / 8] & (0x80u >> (i % 8)))
			stuffed[i / 8] = (uint8_t)(stuffed[i / 8] | (0x80u >> (i % 8)));

	// One preamble, then every block: the continuous multi-block transmission.
	long rc = (long)total;
	if (!m_block.transmit_blocks(stuffed, true))
		rc = MODEM_ERR_TX;
	m_tx_busy = false;
	m_last_error = (rc < 0) ? (int)rc : MODEM_OK;
	return rc;
}

// Start the receive thread (and the radio reader unless SMODEM_NO_READER is set).
void Modem::start_receive()
{
	if (m_run.exchange(true)) return;
	// A dedicated reader drains the radio into a ring; the decode thread consumes it.
	// SMODEM_NO_READER reads the radio directly from the decode thread instead.
	if (!getenv("SMODEM_NO_READER"))
		m_block.start_reader();
	m_thread = std::thread(&Modem::rx_loop, this);
}

// Stop the receive thread and the reader, cancelling a blocked radio read, and drop DCD.
void Modem::stop_receive()
{
	if (!m_run.exchange(false)) return;
#ifdef __RADIO__
	// The receive thread may be inside a blocking radio read; ask it to return.
	radioberry_cancel_receive(1);
#endif
	if (m_thread.joinable()) m_thread.join();
	m_block.stop_reader();
#ifdef __RADIO__
	radioberry_cancel_receive(0);
#endif
	if (m_dcd_state.exchange(false))
		if (m_dcd) m_dcd(false);
}

// One and a half block periods, in milliseconds.  The receive thread's stream runs at the
// modem rate (symbol rate times samples per symbol), not at a fixed 48 kHz.
int Modem::block_period_ms(int samples) const
{
	const int rate = m_block.modem_rate();
	if (rate <= 0 || samples <= 0) return 4000;
	return (int)(1500.0 * (double)samples / (double)rate);
}

// Receive thread body: pull decoded blocks, drive the data and DCD callbacks, and drop DCD
// after a block and a half with nothing decoded.
void Modem::rx_loop()
{
	auto last_block = std::chrono::steady_clock::now();
	while (m_run.load()) {
		std::optional<RxBlock> b = m_block.receive_block(std::chrono::milliseconds(200));
		if (b) {
			// The period follows the mode actually decoded, which can differ from the
			// configured profile when the far end changed format.
			const int detected = m_block.last_block_samples();
			if (detected > 0) m_dcd_timeout_ms = block_period_ms(detected);
			last_block = std::chrono::steady_clock::now();
			if (!m_dcd_state.exchange(true))
				if (m_dcd) m_dcd(true);
			// The block's own size: the mode that was decoded need not be the configured
			// one, so the configured block size cannot be used to describe this buffer.
			if (m_data) m_data(b->bytes.data(), b->bytes.size() * 8);
			continue;
		}
		const long quiet = (long)std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::steady_clock::now() - last_block).count();
		if (m_dcd_state.load() && quiet > m_dcd_timeout_ms) {
			m_dcd_state = false;
			if (m_dcd) m_dcd(false);
		}
	}
}

// Printable text for a ModemError code.
const char *Modem::error_text(int e) const
{
	switch (e) {
	case MODEM_OK: return "ok";
	case MODEM_ERR_CONFIG: return "configuration rejected";
	case MODEM_ERR_TX: return "transmission failed";
	case MODEM_ERR_BUSY: return "a transmission is already in progress";
	case MODEM_ERR_STATE: return "not configured";
	default: return "unknown error";
	}
}
