#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include "tables.h"
#include "rrc.h"
#include "rate_plan.h"
#include <stdlib.h>

#define HBN 63

// The RRC makes as many samples per symbol as the bandwidth needs (see rrc.h); the
// halfband chain multiplies that up to the rate the radio runs at.
#define TX_RATE 48000

static FLT  m_hbc[((HBN+1)/4)+1];

// Final output array
#define TX_BUFF_LEN T_SAMPLES
static int m_tx_bp;
static int m_tx_rate = 0;
void (*tx_sample_hook)(const scmplx *s, int len) = 0;
static scmplx m_tx_array[TX_BUFF_LEN];

// Hand one full block of shaped samples to the test sink or the radio, then reset the block
// pointer.  A test sink takes the block instead of the radio, so a loopback is resampled by
// the caller.
static void tx_emit(void) {
	// A test sink takes the whole block and the signal is not fed anywhere else:
	// the sample-level loopback resamples it itself before presenting it to the
	// receiver.
	if (tx_sample_hook) {
		tx_sample_hook(m_tx_array, TX_BUFF_LEN);
		m_tx_bp = 0;
		return;
	}
#ifdef __RADIO__
	// Straight to the radio: the channel simulator models air, so it must not
	// touch a signal that is about to go on air for real.
	radioberry_transmit_samples(m_tx_array, TX_BUFF_LEN);
#else
	rx_pre_samples(m_tx_array, TX_BUFF_LEN);
#endif
	m_tx_bp = 0;
}

// Store one shaped sample (after the sub-carrier offset) and emit the block when it fills.
static void tx_sample(fcmplx s) {
	m_tx_array[m_tx_bp++] = tx_offset(s);
	if (m_tx_bp >= TX_BUFF_LEN)
		tx_emit();
}

// Emit the last partial block, zero padded.  Without this the tail of a burst
// (which is not a whole 1024-sample block) never reaches the radio or a test sink.
void tx_flush(void) {
	// Emit the pulse tail of the last symbols before padding the final block.
	fcmplx tail[256];
	int n = rrc_flush(tail, 256);
	for (int i = 0; i < n; i++)
		tx_sample(tail[i]);
	if (m_tx_bp <= 0)
		return;
	for (int i = m_tx_bp; i < TX_BUFF_LEN; i++) {
		m_tx_array[i].re = 0;
		m_tx_array[i].im = 0;
	}
	tx_emit();
}

// One stage of the halfband interpolator: the even phase is the delayed input, the odd phase
// the even-tap low-pass, so the TX+RX cascade stays linear phase and has one DC gain.
static void hbf_sub(fcmplx *in, fcmplx *out, FLT *c, int n) {
	// Two phases of a halfband interpolator.  The even output is the even-tap
	// (0.5 lowpass) phase; the odd output is the centre tap on the centre input.
	// Emitting the raw input as the even phase instead gives the two phases
	// different DC gains (1 and 0.5) and places a half-rate image in the band,
	// which the QAM modes see but the PSK modes do not.
	fcmplx s;
	s.re = s.im = 0;
	for (int i = 0; i < (n + 1) / 2; i++) {
		s.re += c[i] * (in[i].re + in[n - i].re);
		s.im += c[i] * (in[i].im + in[n - i].im);
	}
	// Standard halfband interpolation: the even phase is the (delayed) input, the
	// odd phase is the even-tap low-pass.  This makes the TX+RX cascade a
	// linear-phase 1.5*H, which a short magnitude equaliser can invert.
	out[0] = in[(n / 2)];
	out[1] = s;
}

// Shift a delay line one sample left and append s.
static void f_shift(fcmplx s, fcmplx *inout, int len) {
	for (int i = 0; i < len - 1; i++) {
		inout[i] = inout[i + 1];
	}
	inout[len - 1] = s;
}

//
// Bank of interpolation filters
//

void(*m_interp_func)(fcmplx s);

// Emit the symbol at the base rate (rate conversion of 1).
void interpolate_x1(fcmplx s) {
	tx_sample(s);
}

// Emit the symbol at twice the base rate.
void interpolate_x2(fcmplx s) {
	// + 1: hbf_sub() reads in[n - i] down to in[n], so it needs n + 1 inputs.
	// The extra element is never written here and stays zero, which is what the
	// Windows build happened to read from adjacent static storage.
	static fcmplx mm[HBN/2 + 1];
	fcmplx out[2];
	f_shift(s, mm, HBN/2 + 1);
	hbf_sub(mm, out, m_hbc, HBN/2);
	tx_sample(out[0]);
	tx_sample(out[1]);
}

// Emit the symbol at four times the base rate.
void interpolate_x4(fcmplx s) {
	// + 1: hbf_sub() reads in[n - i] down to in[n], so it needs n + 1 inputs.
	// The extra element is never written here and stays zero, which is what the
	// Windows build happened to read from adjacent static storage.
	static fcmplx mm[HBN/2 + 1];
	fcmplx out[2];

	f_shift(s, mm, HBN/2 + 1);
	hbf_sub(mm, out, m_hbc, HBN/2);
	interpolate_x2(out[0]);
	interpolate_x2(out[1]);
}

// Emit the symbol at eight times the base rate.
void interpolate_x8(fcmplx s) {
	// + 1: hbf_sub() reads in[n - i] down to in[n], so it needs n + 1 inputs.
	// The extra element is never written here and stays zero, which is what the
	// Windows build happened to read from adjacent static storage.
	static fcmplx mm[HBN/2 + 1];
	fcmplx out[2];

	f_shift(s, mm, HBN/2 + 1);
	hbf_sub(mm, out, m_hbc, HBN/2);
	interpolate_x4(out[0]);
	interpolate_x4(out[1]);
}

// Emit the symbol at sixteen times the base rate.
void interpolate_x16(fcmplx s) {
	// + 1: see interpolate_x2 -- hbf_sub() needs n + 1 inputs.
	static fcmplx mm[HBN / 2 + 1];
	fcmplx out[2];

	f_shift(s, mm, HBN / 2 + 1);
	hbf_sub(mm, out, m_hbc, HBN / 2);
	interpolate_x8(out[0]);
	interpolate_x8(out[1]);
}

// Emit the symbol at 32 times the base rate.
void interpolate_x32(fcmplx s) {
	// + 1: see interpolate_x2 -- hbf_sub() needs n + 1 inputs.
	static fcmplx mm[HBN / 2 + 1];
	fcmplx out[2];

	f_shift(s, mm, HBN / 2 + 1);
	hbf_sub(mm, out, m_hbc, HBN / 2);
	interpolate_x16(out[0]);
	interpolate_x16(out[1]);
}

void (*tx_symbol_hook)(fcmplx s) = 0;
int tx_dsp_bypass = 0;

// Accept one transmitted symbol: pulse-shape it, pass it to the symbol hook (tests) and send
// the resulting samples on.
void tx_symbol(fcmplx s) {
	if (tx_symbol_hook)
		tx_symbol_hook(s);
	if (tx_dsp_bypass)
		return;
	fcmplx m[RRC_SPS_MAX];
	// RRC filter, rrc_sps() samples per symbol out
	rrc_push(s, m);
	for (int i = 0; i < rrc_sps(); i++)
		m_interp_func(m[i]);
}

// The transmitter's output rate, in samples per second.
int tx_get_rate(void) { return m_tx_rate; }

// Reset the transmitter's state (buffers, rate converter, shaper) for a new burst.
void tx_init(void) {

	// Create the raised cosine filter.  tx_config() rebuilds it if the bandwidth wants
	// a different number of phases.
	rrc_set_sps(2);

	// Create the halfband filter
	FLT fil[HBN];
	build_lpf_filter( fil, 0.5f, HBN);
	kaiser_window( fil, HBN, 7.0 );
	compact_hbf( fil, m_hbc, HBN );

	// Default interpolation 
	m_interp_func = interpolate_x1;
}

// Select the rate converter and shaper for a profile and reset them.
void tx_config(MConfig cfg) {

	// Rate plan: choose the radio rate and factor it into the RRC phases and
	// halfbands; the radio layer's resampler performs the residual.  The
	// interface-level loopback (SMODEM_TX_2SPS) bypasses the radio chain and emits
	// exactly two samples per symbol.
	RatePlan plan;
	if (!rate_plan_for(cfg.bw, plan)) {
		printf("Transmit set up error\n");
		return;
	}
	int sps = plan.tx_rrc_sps;
	int mult = 1 << plan.tx_hb;
	if (getenv("SMODEM_TX_2SPS")) {
		sps = 2;
		mult = 1;
	}
	switch (mult) {
	case 16: m_interp_func = interpolate_x16; break;
	case 8:  m_interp_func = interpolate_x8;  break;
	case 4:  m_interp_func = interpolate_x4;  break;
	case 2:  m_interp_func = interpolate_x2;  break;
	default: m_interp_func = interpolate_x1;  break;
	}
	rrc_set_sps(sps);
	int sr = (mult == 1 && sps == 2) ? sr_off[cfg.bw][0] * 2 : plan.tx_hb_rate;
	m_tx_rate = sr;
#ifdef __RADIO__
	radioberry_set_radio_rate(plan.radio_rate);
#endif
	if (getenv("SMODEM_DEBUG")) printf("SY %d (%d sps)\n", sr, sps);
	chansim_sample_rate(sr);
	phy_symbol_rate(sr);
	// Table D-I's sub-carrier.  It centres the waveform in an audio-band interface
	// (1800 Hz for 2400 Bd); on an SDR the natural choice is 0, so that the signal sits
	// on the dial frequency.  SMODEM_SUBCARRIER_HZ overrides the table for both ends.
	int subcarrier = sr_off[cfg.bw][1];
	if (getenv("SMODEM_SUBCARRIER_HZ")) subcarrier = atoi(getenv("SMODEM_SUBCARRIER_HZ"));
	tx_offset((int)sr, (int)subcarrier);
}