#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"
#include "tables.h"

static MConfig m_config;
static void (*m_output_hook)(const uint8_t *bits, int len) = 0;

Bw modem_get_tx_bw(void) {
	return m_config.bw;
}
Wn modem_get_tx_wn(void) {
	return m_config.wn;
}
Mod modem_get_tx_mod(void) {
	Mod m = (Mod)mode[m_config.wn];
	return m;
}
uint16_t modem_get_tx_m(void) {
	return m_config.m;
}
uint16_t modem_get_tx_n(void) {
	return m_config.n;
}
Crate modem_get_tx_coderate(void) {
	Crate cr = (Crate)crate[m_config.bw][m_config.wn];
	return cr;
}
Ck modem_get_cov_k(void) {
	return m_config.ck;
}
Ilen modem_get_interleaver_depth(void) {
	return m_config.ilen;
}

void modem_set_output_hook(void (*fn)(const uint8_t *bits, int len)) {
	m_output_hook = fn;
}

void (*modem_get_output_hook(void))(const uint8_t *, int) {
	return m_output_hook;
}

void modem_data_output(uint8_t *b, int len) {
	// Received data goes to the test/loopback consumer when one is attached.
	if (m_output_hook)
		m_output_hook(b, len);
}
bool modem_verify_params(MConfig cfg) {

	if ((cfg.wn == WN_13) && (cfg.bw != BW_3)) return false;
	if ((cfg.wn == WN_4) && (cfg.bw == BW_9)) return false;
	if ((cfg.wn == WN_4) && (cfg.bw == BW_18)) return false;
	if ((cfg.wn == WN_0) && (cfg.ilen == I_US)) return false;

	return true;
}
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

bool modem_set_rx_late_entry(MConfig cfg) {
	if (modem_verify_params(cfg) == true) {
		rx_stage_a_late_entry(cfg);
		return true;
	}
	return false;
}

void modem_leave_late_entry(void) {
	rx_stage_a_leave_late_entry();
}
void modem_transmit(void) {

}
void modem_receive(void) {

}
