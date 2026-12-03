// control.h : the operator-facing TX/RX configuration.
//
// TX needs the bandwidth and the waveform (modulation); the interleave and
// constraint length use the defaults below.  RX needs only the bandwidth: the
// receive preamble carries the WID, and appd_rx_process() derives the mode from
// it, so the operator does not have to know what was transmitted.
#ifndef CONTROL_H
#define CONTROL_H

#include <vector>
#include "mdefs.h"

// Map a bandwidth in kHz (3, 6, 9, ..., 48) to the Bw enum.
bool control_bw_from_khz(int khz, Bw &bw);

// Configure the transmitter and emit one burst (preamble + payload).
// ilen = I_S and ck = CK_7 are the control defaults.
bool control_tx(int bw_khz, int wn, const unsigned char *payload, int len);

// Same, with an explicit interleave depth (I_S, I_M or I_L).  A long-interleave block
// is one continuous transmission of the whole block -- about 12.5 s at 3 kHz.
bool control_tx_ilen(int bw_khz, int wn, int ilen,
                     const unsigned char *payload, int len);

// Configure the receiver for the given bandwidth and decode one captured burst
// (the matched-RRC stream at the rate plan's samples per symbol).  Returns the
// parsed configuration (mode deduced from the WID) and the decoded bits.
bool control_rx(int bw_khz, const std::vector<fcmplx> &rx,
                MConfig &parsed, std::vector<unsigned char> &bits);

#endif
