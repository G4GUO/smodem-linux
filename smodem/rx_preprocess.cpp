#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include "tables.h"
#include "rrc.h"
#include "rate_plan.h"
#include "hb_eq.h"
#include "resample.h"

#define HBN 63
#define RCN 71
static fcmplx m_sama[R_SAMPLES+HBN];
static fcmplx m_samb[(R_SAMPLES / 2) + HBN];
static fcmplx m_samc[(R_SAMPLES / 4) + HBN];
static fcmplx m_samd[(R_SAMPLES / 8) + HBN];
static fcmplx m_rrc_in[R_SAMPLES + 128];
static fcmplx m_sam_out[R_SAMPLES];

static FLT m_hbc[HBN];
static FLT m_rrc[256];
static Resampler m_rx_rs;
static int m_front_sps = 0;
static FLT m_srate;
static int m_rx_sps = 2;
static int m_rrc_len = RCN;
static FLT m_offset;
static FLT m_acc;
static FLT m_delta;
int(*m_dec_func)(void);
void (*rx_stage2_hook)(fcmplx s) = 0;

// Rate of the demodulator's own stream, in samples per second (the rate plan's modem rate).
int rx_get_rate(void) { return (int)m_srate; }

//
// Decimate by 2
//
int hbf(fcmplx *in, fcmplx *out, int len) {
	fcmplx s;
	int op = 0;
	for (int i = 0; i < len; i += 2) {
		s.re = in[i + (HBN/2)].re * m_hbc[HBN/2];
		s.im = in[i + (HBN/2)].im * m_hbc[HBN/2];
		for (int j = 0; j < HBN; j += 2) {
			s.re += in[i + j].re * m_hbc[j];
			s.im += in[i + j].im * m_hbc[j];
		}
		out[op++] = s;
	}
	return op;
}

// Mix the complex stream by -delta radians per sample to remove the Table D-I sub-carrier
// offset.  The NCO phase is carried across calls, so the stream can be fed in chunks.
void rx_freq_adj(fcmplx *in, fcmplx *out, FLT delta, int len) {
	fcmplx nco;
	fcmplx s;
	for (int i = 0; i < len; i++) {
		nco.re = (FLT)cos(m_acc);
		nco.im = (FLT)sin(m_acc);
		s.re = cmultReal(in[i], nco);
		s.im = cmultImag(in[i], nco);
		out[i] = s;
		m_acc += delta;
	}
	// Check for accumulator overflow
	double iptr;
	double frac = modf(m_acc / (2 * M_PI), &iptr);
	m_acc = (FLT)(2 * M_PI*frac);
}

// Slide the last fn samples of a filter-history buffer to the front and return the write
// pointer for new samples (memmove: source and destination overlap when fn > n).
fcmplx *buff_update(fcmplx *in, int n, int fn) {
	// memmove, not memcpy: when fn > n the source and destination overlap, and an
	// overlapping memcpy is undefined (AddressSanitizer aborts on it).  memmove
	// copies exactly as the forward-copying Windows build did, but definedly.
	memmove(in, &in[n], sizeof(fcmplx)*fn);
	return &in[fn];
}

// Complex FIR: one output sample from len taps and the matching history.
fcmplx fir(fcmplx *in, FLT *c, int len) {
	fcmplx s;
	s.re = in[0].re*c[0];
	s.im = in[0].im*c[0];
	for (int i = 1; i < len; i++) {
		s.re += in[i].re*c[i];
		s.im += in[i].im*c[i];
	}
	return s;
}

// Legacy decimation selector: pass the block through unchanged.
int decimate_x1(void) {
	for (int i = 0; i < R_SAMPLES; i++) m_sam_out[i] = m_sama[i];
	return R_SAMPLES;
}

// Legacy decimation by two via the halfband filter.
int decimate_x2(void) {
	int n = R_SAMPLES;
	// Decimate by 2 and write to output array
	n = hbf(m_sama, m_sam_out, n);
	return n;
}

// Legacy decimation by four: two halfband stages.
int decimate_x4(void) {
	int n = R_SAMPLES;
	// Decimate by 2 and write to output array
	n = hbf(m_sama, buff_update(m_samb, n / 2, HBN), n);
	n = hbf(m_samb, m_sam_out, n);
    return n;
}

// Legacy decimation by eight: three halfband stages.
int decimate_x8(void) {
	int n = R_SAMPLES;
	// Decimate by 2 and write to output array
	n = hbf(m_sama, buff_update(m_samb, n / 2, HBN), n);
	n = hbf(m_samb, buff_update(m_samc, n / 2, HBN), n);
	n = hbf(m_samc, m_sam_out, n);
	return n;

}

// Legacy decimation by sixteen: four halfband stages.
int decimate_x16(void) {
	int n = R_SAMPLES;
	// Decimate by 2 and write to output array
	n = hbf(m_sama, buff_update(m_samb, n / 2, HBN), n);
	n = hbf(m_samb, buff_update(m_samc, n / 2, HBN), n);
	n = hbf(m_samc, buff_update(m_samd, n / 2, HBN), n);
	n = hbf(m_samd, m_sam_out, n);
	return n;
}
//
// Configure the decimator
//
void rx_config(MConfig cfg) {

	RatePlan plan;
	if (!rate_plan_for(cfg.bw, plan)) {
		printf("Rx plan error\n");
		return;
	}
	// No halfbands.  The matched RRC runs at the same samples per symbol as the
	// transmitter and the demodulator samples that stream directly; the earlier
	// experiments showed that decimating it to two samples per symbol aliases the
	// QAM band (the RRC is not a steep enough anti-alias filter).
	m_front_sps = plan.rx_front_sps;
	m_srate = plan.rx_modem_rate;
	m_rrc_len = rrc_shape_taps(m_front_sps);
	rrc_design(m_rrc, m_front_sps);
	m_rx_sps = plan.rx_rrc_sps;
	m_offset = sr_off[cfg.bw][1];
	if (getenv("SMODEM_SUBCARRIER_HZ")) m_offset = atoi(getenv("SMODEM_SUBCARRIER_HZ"));
	m_delta = 2 * M_PI * m_offset / m_srate;
	appd_rx_set_sps(plan.rx_rrc_sps);
	if (getenv("APPDRX_DEBUG"))
		fprintf(stderr, "rx_config: rate=%.0f offset=%.0f delta=%.5f\n", m_srate, m_offset, m_delta);
#ifdef __RADIO__
	// The RX front end runs at the plan's halfband output rate; the radio layer
	// performs the residual rational conversion from the radio rate to it.
	radioberry_set_rx_rate(m_srate);
#endif
	rx_stage_a_bw(cfg.bw);
}

// Receive front end: scale the radio's int16 samples, remove the sub-carrier offset, apply
// the matched RRC, and hand each output sample to rx_stage2_hook (the streaming path) or to
// the legacy stage A state machine.
void rx_pre_samples(scmplx *in, int len) {
	if (len <= 0) return;
	std::vector<fcmplx> s((size_t)len);
	for (int i = 0; i < len; i++) {
		s[(size_t)i].re = (FLT)(in[i].re * 0.00003);
		s[(size_t)i].im = (FLT)(in[i].im * 0.00003);
	}
	rx_freq_adj(s.data(), s.data(), -m_delta, len);
	fcmplx *rr = buff_update(m_rrc_in, len, m_rrc_len);
	for (int i = 0; i < len; i++) rr[i] = s[(size_t)i];
	for (int i = 0; i < len; i++) {
		fcmplx y = fir(&m_rrc_in[i], m_rrc, m_rrc_len);
		if (rx_stage2_hook)
			rx_stage2_hook(y);
		else
			rx_stage_a(y);
	}
}

