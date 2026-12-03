// rate_plan.h : the modem<->radio sample-rate plan for each bandwidth.
//
// The Radioberry runs at 48, 96, 192 or 384 kHz.  The modem's symbol rate is
// 800 * bandwidth.  This module factors radio_rate / symbol_rate into
//
//     tx:  symbol_rate -> RRC (sps) -> halfband x 2^hb -> rational resampler L/M
//     rx:  radio_rate  -> rational resampler M/L -> halfband / 2^hb -> RRC (sps)
//
// The RRC supplies the non-power-of-two numerator factor (5 in practice), the
// halfbands the power of two, and the rational resampler whatever is left.  The
// 3 and 7 that divide the 9/18/21/36/42 kHz symbol rates do not divide any
// supported radio rate, so those bands necessarily carry a residual 1/3 or 1/7;
// the function reports it rather than pretending it can vanish.
#ifndef RATE_PLAN_H
#define RATE_PLAN_H

#include "mdefs.h"

#define RATE_PLAN_HB_MAX 4

struct RatePlan {
	bool valid;
	int  bw;              // Bw enum value
	int  symbol_rate;     // 800 * bandwidth_kHz
	int  radio_rate;      // 48000, 96000, 192000, 384000

	// Transmit
	int  tx_rrc_sps;      // RRC samples per symbol
	int  tx_hb;           // halfband interpolation stages (x 2^tx_hb)
	int  tx_res_l;        // rational resampler after the halfbands
	int  tx_res_m;
	int  tx_modem_rate;   // symbol_rate * tx_rrc_sps
	int  tx_hb_rate;      // tx_modem_rate * 2^tx_hb

	// Receive: the front end runs at the same RRC rate as the transmitter and
	// the matched RRC decimates to the demodulator's two samples per symbol.
	int  rx_rrc_sps;      // demodulator raster (always 2)
	int  rx_front_sps;    // matched-RRC front-end samples per symbol (= tx_rrc_sps)
	int  rx_hb;           // halfband decimation stages (0 in the RRC-only plan)
	int  rx_res_l;        // rational resampler from the radio to the RRC rate
	int  rx_res_m;
	int  rx_modem_rate;   // symbol_rate * rx_front_sps
	int  rx_hb_rate;      // radio_rate * rx_res_l / rx_res_m (the RRC rate)
};

// Lowest supported radio rate that gives at least RATE_MIN_OVERSAMPLE * symbol_rate.
bool rate_plan_for(Bw bw, RatePlan &plan);

// A specific radio rate (0 for the automatic choice).
bool rate_plan_for_rate(Bw bw, int radio_rate, RatePlan &plan);

const char *rate_plan_bandwidth_name(int bw);

#endif
