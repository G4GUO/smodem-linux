// control.cpp : see control.h.
#include "stdafx.h"
#include <stdio.h>
#include <string.h>
#include "mdefs.h"
#include "control.h"

// Map a bandwidth in kHz to the standard's Bw index.
bool control_bw_from_khz(int khz, Bw &bw)
{
	switch (khz) {
	case 3:  bw = BW_3;  return true;
	case 6:  bw = BW_6;  return true;
	case 9:  bw = BW_9;  return true;
	case 12: bw = BW_12; return true;
	case 15: bw = BW_15; return true;
	case 18: bw = BW_18; return true;
	case 21: bw = BW_21; return true;
	case 24: bw = BW_24; return true;
	case 30: bw = BW_30; return true;
	case 36: bw = BW_36; return true;
	case 42: bw = BW_42; return true;
	case 48: bw = BW_48; return true;
	default: return false;
	}
}

// Transmit one payload with the short interleaver (the old control interface).
bool control_tx(int bw_khz, int wn, const unsigned char *payload, int len)
{
	return control_tx_ilen(bw_khz, wn, I_S, payload, len);
}

// Transmit one payload at a profile: initialise the transmit chain, send a preamble and the
// data, and flush the shaper.
bool control_tx_ilen(int bw_khz, int wn, int ilen,
                     const unsigned char *payload, int len)
{
	MConfig cfg{};
	if (!control_bw_from_khz(bw_khz, cfg.bw)) return false;
	if (wn < WN_0 || wn > WN_13) return false;
	cfg.wn = (Wn)wn;
	if (ilen < I_S || ilen > I_L) return false;
	cfg.ilen = (Ilen)ilen;
	cfg.ck = CK_7;
	cfg.n = 0;
	cfg.m = 1;   // single super-frame: the form appd_rx_process() searches
	if (!modem_verify_params(cfg)) return false;

	tx_conv_init();
	tx_scrambler_init();
	tx_init();
	tx_config(cfg);
	modem_set_tx_params(cfg);

	tx_preamble();
	tx_data_reset();
	if (payload && len > 0)
		tx_data((uint8_t *)payload, len);
	tx_flush();
	return true;
}

static std::vector<unsigned char> g_rx_bits;

// Decoded-bit hook used by the legacy control receive path.
static void control_out_hook(const uint8_t *bits, int len)
{
	g_rx_bits.assign(bits, bits + len);
}

// Decode a capture with the offline single-burst path (the legacy control interface).
bool control_rx(int bw_khz, const std::vector<fcmplx> &rx,
                MConfig &parsed, std::vector<unsigned char> &bits)
{
	MConfig cfg{};
	if (!control_bw_from_khz(bw_khz, cfg.bw)) return false;
	// The receive mode comes from the WID; these fields only have to be valid.
	cfg.wn = WN_2;
	cfg.ilen = I_S;
	cfg.ck = CK_7;
	cfg.n = 0;
	cfg.m = 1;   // single super-frame: the form appd_rx_process() searches

	rx_config(cfg);
	appd_rx_init(cfg);

	g_rx_bits.clear();
	modem_set_output_hook(control_out_hook);
	int bo = 0;
	bool ok = appd_rx_process(rx.data(), (int)rx.size(), parsed, bo);
	modem_set_output_hook(0);
	bits = g_rx_bits;
	return ok;
}
