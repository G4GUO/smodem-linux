// block_modem.cpp : see block_modem.h.
#include "stdafx.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <algorithm>
#include <thread>
#include <condition_variable>
#include "mdefs.h"
#include "tables.h"
#include "control.h"
#include "radio.h"
#include "block_modem.h"

// Hooks are plain function pointers, so the active service is found through these.
static const BlockModem::WriteFn *g_write = 0;
static std::vector<fcmplx> *g_collect = 0;

static void tx_capture_hook(const scmplx *s, int n)
{
	if (g_write && *g_write) (*g_write)(s, n);
}

static void collect_hook(fcmplx s)
{
	if (g_collect) g_collect->push_back(s);
}

void BlockModem::set_io(ReadFn read, WriteFn write)
{
	m_read = std::move(read);
	m_write = std::move(write);
}

bool BlockModem::configure(const BlockProfile &p)
{
	MConfig cfg{};
	if (!control_bw_from_khz(p.bandwidth_khz, cfg.bw)) return false;
	if (p.waveform_id < 0 || p.waveform_id > 13) return false;
	if (p.interleaver < I_S || p.interleaver > I_L) return false;
	if (p.constraint_length != CK_7 && p.constraint_length != CK_9) return false;
	cfg.wn = (Wn)p.waveform_id;
	cfg.ilen = (Ilen)p.interleaver;
	cfg.ck = (Ck)p.constraint_length;
	cfg.n = 0;
	cfg.m = 1;
	if (!modem_verify_params(cfg)) return false;

	const int nbits = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_in_bits;
	const int frames = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_frames;
	if (nbits <= 0 || frames <= 0) return false;

	// The receive front end and the demodulator share one rate plan per bandwidth.
	rx_config(cfg);
	appd_rx_init(cfg);
	const int sps = appd_rx_get_sps();
	const int pre_syms = 2 * 5 * winpre[cfg.bw];   // single super-frame: Fixed + Count + WID
	const int block_syms = frames * (ksym[cfg.bw][cfg.wn] + usym[cfg.bw][cfg.wn]);
	// The window is the block itself; the decoder may want a few more samples past the
	// last frame to place the block end, and receive_block pads with silence when the
	// source has no more to give.

	m_profile = p;
	m_sps = sps;
	m_block_bits = nbits;
	m_block_bytes = nbits / 8;
	m_block_samples = (pre_syms + block_syms) * sps;
	m_block_span_samples = block_syms * sps;
	// A preamble may be followed by many blocks; decode what the stream holds.
	appd_rx_set_max_blocks(64);
	m_buf.clear();
	m_out.clear();
	appd_rx_cont_clear();
	m_decoded = 0;
	m_failed = 0;
	m_configured = true;
	return true;
}

void BlockModem::start_reader()
{
	if (m_reader_run.exchange(true)) return;
	m_reader = std::thread(&BlockModem::reader_loop, this);
}

void BlockModem::stop_reader()
{
	if (!m_reader_run.exchange(false)) return;
	m_ring_cv.notify_all();
	if (m_reader.joinable()) m_reader.join();
}

void BlockModem::reader_loop()
{
	std::vector<scmplx> tmp(R_SAMPLES);
	while (m_reader_run.load()) {
		const int n = m_read ? m_read(tmp.data(), R_SAMPLES) : 0;
		if (n <= 0) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			continue;
		}
		{
			std::lock_guard<std::mutex> lk(m_ring_mu);
			const size_t add = (size_t)n;
			if (m_ring.size() + add > m_ring_max) {
				// The decoder is behind: drop the oldest samples and say so.
				const size_t drop = m_ring.size() + add - m_ring_max;
				m_ring.erase(m_ring.begin(), m_ring.begin() + (long)drop);
				m_ring_drops.fetch_add((long)drop);
			}
			m_ring.insert(m_ring.end(), tmp.begin(), tmp.begin() + n);
		}
		m_ring_cv.notify_one();
	}
}

// Take up to want samples from the ring (or the source directly), run them through the
// receive front end, and append the resulting rate-plan stream to m_buf.
int BlockModem::read_samples(int want)
{
	if (want <= 0) return 0;
	// The receive front end processes at most R_SAMPLES at a time (its ring buffers are
	// sized for it), so never hand it more.
	if (want > R_SAMPLES) want = R_SAMPLES;
	std::vector<scmplx> in((size_t)want);

	int n = 0;
	if (m_reader.joinable()) {
		std::unique_lock<std::mutex> lk(m_ring_mu);
		if (m_ring.empty())
			m_ring_cv.wait_for(lk, std::chrono::milliseconds(5),
			                   [&] { return !m_ring.empty() || !m_reader_run.load(); });
		n = (int)std::min((size_t)want, m_ring.size());
		for (int i = 0; i < n; i++) { in[(size_t)i] = m_ring.front(); m_ring.pop_front(); }
	} else {
		if (!m_read) return 0;
		n = m_read(in.data(), want);
	}
	if (n <= 0) return 0;

	g_collect = &m_buf;
	rx_stage2_hook = collect_hook;
	rx_pre_samples(in.data(), n);
	rx_stage2_hook = 0;
	g_collect = 0;
	return n;
}

static void pack_bits(const std::vector<unsigned char> &bits, std::vector<uint8_t> &out)
{
	out.assign((bits.size() + 7) / 8, 0);
	for (size_t i = 0; i < bits.size(); i++)
		if (bits[i]) out[i / 8] = (uint8_t)(out[i / 8] | (0x80u >> (i % 8)));
}

// One decoded block's bits.  A preamble may be followed by several blocks, so the
// demodulator calls this once per block and the service queues them.
static std::vector<std::vector<uint8_t>> g_blocks;
static void block_hook(const uint8_t *b, int n)
{
	std::vector<unsigned char> bits(b, b + n);
	std::vector<uint8_t> bytes;
	pack_bits(bits, bytes);
	g_blocks.push_back(std::move(bytes));
}

bool BlockModem::transmit_block(const std::vector<uint8_t> &block, bool end_of_burst)
{
	if (!m_configured) return false;
	std::vector<uint8_t> b = block;
	if ((int)b.size() < m_block_bytes) b.resize((size_t)m_block_bytes, 0);  // tx_data cannot encode a partial block

	if (m_write) {
		g_write = &m_write;
		tx_sample_hook = tx_capture_hook;
	}
	const bool ok = control_tx_ilen(m_profile.bandwidth_khz, m_profile.waveform_id,
	                                m_profile.interleaver, b.data(), (int)b.size());
	tx_sample_hook = 0;
	g_write = 0;
#ifdef __RADIO__
	if (ok && end_of_burst)
		radioberry_got_to_receive();
#else
	(void)end_of_burst;
#endif
	return ok;
}

bool BlockModem::transmit_blocks(const std::vector<uint8_t> &data, bool end_of_burst)
{
	if (!m_configured) return false;
	if (data.size() % (size_t)m_block_bytes != 0) return false;   // whole blocks only

	if (m_write) {
		g_write = &m_write;
		tx_sample_hook = tx_capture_hook;
	}
	MConfig cfg{};
	if (!control_bw_from_khz(m_profile.bandwidth_khz, cfg.bw)) { tx_sample_hook = 0; g_write = 0; return false; }
	cfg.wn = (Wn)m_profile.waveform_id;
	cfg.ilen = (Ilen)m_profile.interleaver;
	cfg.ck = (Ck)m_profile.constraint_length;
	cfg.n = 0;
	cfg.m = 1;

	tx_conv_init();
	tx_scrambler_init();
	tx_init();
	tx_config(cfg);
	modem_set_tx_params(cfg);
	tx_preamble();
	tx_data_reset();
	tx_data(const_cast<uint8_t *>(data.data()), (int)data.size());
	tx_flush();
	tx_sample_hook = 0;
	g_write = 0;
#ifdef __RADIO__
	if (end_of_burst)
		radioberry_got_to_receive();
#else
	(void)end_of_burst;
#endif
	return true;
}

std::optional<RxBlock> BlockModem::receive_block(std::chrono::milliseconds timeout)
{
	if (!m_configured) return std::nullopt;
	const auto deadline = std::chrono::steady_clock::now() + timeout;
	const size_t need = (size_t)m_block_samples;

	// The decoder searches this window for a preamble; once locked, the probe positions
	// are arithmetic.  Keep the window to one block plus a margin so the search cost is
	// fixed, and slide it rather than letting the buffer grow without limit.
	for (;;) {
		// Already-decoded blocks waiting for the caller.
		if (!m_out.empty()) {
			RxBlock rb;
			rb.profile = m_profile;
			rb.bytes = std::move(m_out.front());
			m_out.pop_front();
			return rb;
		}

		// One attempt per quarter block of new samples: the search costs about half of
		// that, so the decoder stays ahead of the radio.  A continuation has no preamble
		// to search for, so it is ready one preamble earlier than a search is -- which is
		// what lets the last block of a burst decode from the samples that remain.
		const size_t ready = appd_rx_cont_armed() ? (size_t)m_block_span_samples : need;
		if (m_buf.size() >= ready && m_buf.size() - m_last_attempt >= need / 4) {
			m_last_attempt = m_buf.size();
			MConfig parsed{};
			int bo = 0, start = 0, consumed = 0;
			g_blocks.clear();
			modem_set_output_hook(block_hook);
			// A burst that is still being received continues from the state the block
			// that just decoded left behind.  Only when there is no continuation does
			// the decoder search for a preamble -- a new burst, or the end of this one.
			bool ok = false;
			if (appd_rx_cont_armed())
				ok = appd_rx_process_cont_ex(m_buf.data(), (int)m_buf.size(), parsed, bo,
				                             start, consumed);
			if (!ok) {
				appd_rx_cont_clear();
				ok = appd_rx_process_ex(m_buf.data(), (int)m_buf.size(), parsed, bo,
				                        start, consumed);
			}
			if (getenv("SMODEM_BLOCK_DEBUG"))
				fprintf(stderr, "block: attempt len=%zu start=%d consumed=%d ok=%d blocks=%zu\n",
				        m_buf.size(), start, consumed, (int)ok, g_blocks.size());
			modem_set_output_hook(0);
			if (ok && consumed > 0) {
				// The rest of the buffer starts where this decode stopped, which is the
				// point the demodulator's continuation state describes.
				const size_t take = std::min((size_t)consumed, m_buf.size());
				m_buf.erase(m_buf.begin(), m_buf.begin() + (long)take);
				m_decoded += (long)g_blocks.size();
				for (auto &b : g_blocks) m_out.push_back(std::move(b));
				m_last_attempt = 0;
				if (!m_out.empty()) {
					RxBlock rb;
					rb.profile = m_profile;
					rb.bytes = std::move(m_out.front());
					m_out.pop_front();
					return rb;
				}
			} else {
				// Nothing decoded.  Whatever the state described, the buffer no longer
				// starts at it, so the next attempt has to search.
				appd_rx_cont_clear();
				m_failed++;
				const int lock = appd_rx_last_sync();
				if (lock > 0) {
					// A preamble was found but the block was not complete: keep the buffer
					// from the preamble (the probe positions follow arithmetically) and wait
					// for the rest instead of sliding the lock away.
					m_buf.erase(m_buf.begin(), m_buf.begin() + lock);
					m_last_attempt = 0;
				} else if (m_buf.size() > need) {
					// Nothing locked: advance a quarter block so the next search covers new
					// ground rather than the same noise.
					m_buf.erase(m_buf.begin(), m_buf.begin() + (long)(need / 4));
					m_last_attempt = 0;
				}
			}
		}
		// A failed decode can take longer than the timeout, so the deadline must not
		// stop the loop while there is still work to do: read first, and only give up
		// when the source is dry and nothing more can be tried.
		const int want = R_SAMPLES;
		const int got = read_samples(want);
		if (got > 0) {
			m_padded = false;
			continue;
		}
		if (!m_padded && m_buf.size() >= ready) {
			// The source has run dry but the decoder still wants a few samples past the
			// last frame to place the block end; a real receiver would hear the gap
			// between bursts, so pad with silence and try again.
			m_buf.insert(m_buf.end(), 2048, fcmplx{0.0f, 0.0f});
			m_padded = true;
			continue;
		}
		if (std::chrono::steady_clock::now() >= deadline) return std::nullopt;
		// A source with nothing ready: wait briefly rather than spin.
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	}
}
