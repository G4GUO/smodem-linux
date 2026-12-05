// rate_plan.cpp : see rate_plan.h.
#include "stdafx.h"
#include <stdio.h>
#include "mdefs.h"
#include "rrc.h"
#include "rate_plan.h"

// The two-sided RRC bandwidth is (1 + rolloff) * symbol_rate = 1.35 R_s.  A 1.4
// factor leaves a small guard at the band edge.
#define RATE_MIN_OVERSAMPLE 1.4

static const int kSupported[4] = { 48000, 96000, 192000, 384000 };
static const int kBandwidthKhz[12] = { 3, 6, 9, 12, 15, 18, 21, 24, 30, 36, 42, 48 };

// Greatest common divisor.
static int gcd_i(int a, int b)
{
	while (b) { int t = a % b; a = b; b = t; }
	return a > 0 ? a : 1;
}

// True for the ADC rates the Radioberry gateware implements.
static bool supported_rate(int r)
{
	for (int i = 0; i < 4; i++) if (kSupported[i] == r) return true;
	return false;
}

// Build a rate plan for a bandwidth and radio rate: symbol rate, converter ratios, the
// modem stream rate and the samples per symbol the demodulator will see.
static bool build(Bw bw, int radio_rate, RatePlan &p)
{
	p = RatePlan{};
	p.bw = (int)bw;
	if ((unsigned)bw >= 12 || !supported_rate(radio_rate)) return false;

	const int S = 800 * kBandwidthKhz[bw];
	const long long need = (long long)S * 14 / 10;   // 1.4 * S, exact in integers
	if ((long long)radio_rate < need) return false;

	// Q = radio_rate / symbol_rate = L / M, reduced.
	int g = gcd_i(radio_rate, S);
	int L = radio_rate / g;
	int M = S / g;

	// RRC-only plan: the RRC runs at the full numerator L (no halfbands); the
	// residual 1/M is the rational conversion between the RRC rate and the radio.
	const int sps = L;
	if (sps < 1 || sps > RRC_SPS_MAX) return false;

	p.valid        = true;
	p.symbol_rate  = S;
	p.radio_rate   = radio_rate;
	p.tx_rrc_sps   = sps;
	p.tx_hb        = 0;
	p.tx_res_l     = 1;
	p.tx_res_m     = M;
	p.tx_modem_rate = S * sps;
	p.tx_hb_rate   = S * sps;

	// Receive: radio -> x M -> the same RRC rate; the matched RRC then decimates
	// by sps/2 to the demodulator's two samples per symbol.
	p.rx_rrc_sps   = sps;   // demodulate at the matched RRC's rate
	p.rx_front_sps = sps;
	p.rx_hb        = 0;
	p.rx_res_l     = M;
	p.rx_res_m     = 1;
	p.rx_modem_rate = S * sps;
	p.rx_hb_rate   = S * sps;
	return true;
}

// Rate plan for an explicitly chosen radio rate.
bool rate_plan_for_rate(Bw bw, int radio_rate, RatePlan &plan)
{
	return build(bw, radio_rate, plan);
}

// Rate plan for a bandwidth, using the lowest supported radio rate that carries the signal.
bool rate_plan_for(Bw bw, RatePlan &plan)
{
	if ((unsigned)bw >= 12) return false;
	// The lowest supported rate that carries the signal; the 48 kHz path is the
	// proved one, so only the 48 kHz-wide mode needs the 96 kHz radio.
	for (int i = 0; i < 4; i++) {
		RatePlan p;
		if (build(bw, kSupported[i], p)) { plan = p; return true; }
	}
	return false;
}

// Text for a bandwidth index.
const char *rate_plan_bandwidth_name(int bw)
{
	static const char *names[12] = { "3", "6", "9", "12", "15", "18",
	                                 "21", "24", "30", "36", "42", "48" };
	return ((unsigned)bw < 12) ? names[bw] : "?";
}
