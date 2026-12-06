// LEGACY API -- the single-instance, global-state modem interface.
//
// modem_transmit(), modem_receive() and the configuration getters that the waveform builders
// read.  The streaming service uses Modem/BlockModem in block/.  This file is still in use:
// the CLI's transmit helper and several tests drive it.  See LEGACY.md.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"
#include "tables.h"

static MConfig m_config;
static void (*m_output_hook)(const uint8_t *bits, int len) = 0;

// Current transmit bandwidth (the waveform builders take no configuration argument).
Bw modem_get_tx_bw(void) {
	return m_config.bw;
}

// Current transmit waveform ID.
Wn modem_get_tx_wn(void) {
	return m_config.wn;
}

// Current transmit modulation for that waveform.
Mod modem_get_tx_mod(void) {
	Mod m = (Mod)mode[m_config.wn];
	return m;
}

// Current transmit super-frame repeat count.
uint16_t modem_get_tx_m(void) {
	return m_config.m;
}

// Current transmit TLC block count.
uint16_t modem_get_tx_n(void) {
	return m_config.n;
}

// Current transmit code rate.
Crate modem_get_tx_coderate(void) {
	Crate cr = (Crate)crate[m_config.bw][m_config.wn];
	return cr;
}

// Current transmit constraint length.
Ck modem_get_cov_k(void) {
	return m_config.ck;
}

// Current transmit interleaver setting.
Ilen modem_get_interleaver_depth(void) {
	return m_config.ilen;
}

// Install the callback that receives decoded bits from the FEC decoder.
void modem_set_output_hook(void (*fn)(const uint8_t *bits, int len)) {
	m_output_hook = fn;
}

void (*modem_get_output_hook(void))(const uint8_t *, int) {
	return m_output_hook;
}

// Deliver decoded bits to the installed callback.
void modem_data_output(uint8_t *b, int len) {
	// Received data goes to the test/loopback consumer when one is attached.
	if (m_output_hook)
		m_output_hook(b, len);
}

// Reject parameter combinations the standard does not define: waveform 13 only at 3 kHz,
// waveform 4 not at 9 or 18 kHz, waveform 0 not with the ultra-short interleaver.
bool modem_verify_params(MConfig cfg) {

	if ((cfg.wn == WN_13) && (cfg.bw != BW_3)) return false;
	if ((cfg.wn == WN_4) && (cfg.bw == BW_9)) return false;
	if ((cfg.wn == WN_4) && (cfg.bw == BW_18)) return false;
	if ((cfg.wn == WN_0) && (cfg.ilen == I_US)) return false;

	return true;
}

// Apply a configuration to every transmit stage: probes, data framing, interleaver,
// convolutional code and the frame mapper.
bool modem_set_tx_params(MConfig cfg) {
	if (modem_verify_params(cfg) == true) {
		m_config = cfg;
		tx_mini_probe_config(cfg);
		tx_data_conf(cfg);
		tx_interleave_config(cfg);
		tx_conv_conf(cfg);
		tx_frames_config(cfg);
		return true;
	}
	return false;
}

// Configure the receive side to join a burst that is already running.
bool modem_set_rx_late_entry(MConfig cfg) {
	if (modem_verify_params(cfg) == true) {
		rx_stage_a_late_entry(cfg);
		return true;
	}
	return false;
}

// Return the receiver to hunting after a late-entry burst.
void modem_leave_late_entry(void) {
	rx_stage_a_leave_late_entry();
}

// Legacy CLI entry point: transmit with the current configuration.
void modem_transmit(void) {

}

// Legacy CLI entry point: receive with the current configuration.
void modem_receive(void) {

}
