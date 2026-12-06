// LEGACY -- the original sample-at-a-time receive state machine.
//
// Hunting, preamble, Count/WID and frame states, fed one symbol at a time.  The shipped
// service installs rx_stage2_hook(), which receives the front end's samples instead; this
// machine only runs when no hook is installed (the legacy modem_receive() API).  See
// LEGACY.md.
#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include "tables.h"

// Size of max preamble WALSH symbol
#define TLEN 512

static int m_sz;// size of walsh symbol
static fcmplx m_buff_a[TLEN*4];// 2 samples per symbol, 2 symbols long
static int m_ptr_a = 0;
static fcmplx m_fixed[4][512];
static fcmplx m_fixed_diff[4][512];
static fcmplx m_diff_samples[512];

typedef enum { STATE_HUNT, STATE_FIXED, STATE_LATE, 
               STATE_C0, STATE_C1, STATE_C2, STATE_C3, 
	           STATE_W0, STATE_W1, STATE_W2, STATE_W3, STATE_W4,
	           STATE_FRAME 
}RxaState;

RxaState m_state = STATE_HUNT;

// Calculates the sums of all the magnitudes
FLT mag(fcmplx *in, int len ) {
	FLT sum = 0;
	for (int i = 0; i < len; i++) {
		int j = i * 2;
		sum += in[j].re*in[j].re + in[j].im*in[j].im;
	}
	sum = sqrt(sum / len);
	return sum;
}

// Circular buffer of the most recent TLEN symbols for the legacy preamble detector.
fcmplx *fixed_buffer(fcmplx s) {
	// Input new sample
	m_buff_a[(TLEN * 2) + m_ptr_a] = s;
	// Update buffer pointer
	m_ptr_a++;
	if (m_ptr_a >= (TLEN*2)) {
		memcpy(m_buff_a, &m_buff_a[TLEN*2], sizeof(fcmplx)*(TLEN*2));
		m_ptr_a = 0;
	}
	// Return pointer to oldest sample
	return(&m_buff_a[m_ptr_a]);
}
//
// Creates the scrambled 8 PSK symbols ids in the fixed section 
// Used for references
//
void create_fixed(fcmplx *out, int sylen, uint8_t val ) {
	for (int i = 0; i < sylen; i++) {
		out[i] = symbol_map_8psk[(dibit_walsh[val][i % 4] + fixedPN[i%256]) % 8];
	}
}

// Build the differentially decoded reference the frequency-tolerant detector correlates
// against.
void create_fixed_diff_ref(fcmplx *in, fcmplx *out, int len) {

	for (int i = 0; i < len - 1; i++) {
		out[i].re = cmultReal(in[i], in[i + 1]);
		out[i].im = cmultImag(in[i], in[i + 1]);
	}
}

// Set the legacy state machine's symbol size from the bandwidth.
void rx_stage_a_bw(int bw) {
    // Calculate from the BW the size of the Walsh symbols etc
	m_sz = winpre[bw];
	printf("BW %d SZ %d\n", bw,m_sz);

	for (int i = 0; i < 4; i++) {
		create_fixed(m_fixed[i], m_sz, i);
	}
	for (int i = 0; i < 4; i++) {
		create_fixed_diff_ref(m_fixed[i], m_fixed_diff[i], m_sz);
	}
	//for (int j = 0; j < m_sz-1; j++) printf("%f %f \t %f %f \t %f %f \t %f %f\n", m_fixed_diff[0][j].re, m_fixed_diff[0][j].im, m_fixed_diff[1][j].re, m_fixed_diff[1][j].im, m_fixed_diff[2][j].re, m_fixed_diff[2][j].im, m_fixed_diff[3][j].re, m_fixed_diff[3][j].im);
	//printf("\n");
}
// Differential rxed samples
void diff_samples(fcmplx *in, fcmplx *out, int len) {
	for (int i = 0; i < len - 1; i++) {
		int j = i * 2;
		out[i].re = cmultRealConj(in[j], in[j + 2]);
		out[i].im = cmultImagConj(in[j], in[j + 2]);
	}
}

// Correlate the differential samples against the Fixed reference; the result magnitude is
// the detection metric.
fcmplx correlate_fixed_section(fcmplx *in, fcmplx *ref, int len) {
	fcmplx s;
	s.re = cmultRealConj( in[0], ref[0] );
	s.im = cmultImagConj( in[0], ref[0] );
	for (int i = 1; i < len - 1; i++) {
		s.re += cmultRealConj( in[i], ref[i] );
		s.im += cmultImagConj( in[i], ref[i] );
	}
	return s;
}

// Count the reference positions the correlation agrees with: a confidence for the legacy
// detector rather than a single correlation peak.
int vote_fixed_section(fcmplx *in, fcmplx *ref, int len) {
	fcmplx s;
	int votes = 0;
	s.re = cmultRealConj(in[0], ref[0]);
	if (s.re > 0) votes++;
	for (int i = 1; i < len - 1; i++) {
		s.re = cmultRealConj(in[i], ref[i]);
		if (s.re > 0) votes++;
	}
	return votes;
}

// Enter the legacy free-running receive state for a profile.
void rx_stage_a_late_entry(MConfig cfg) {
	rx_frame_config(cfg);
	deinterleave_config(cfg);
	depuncture_config(cfg);
	viterbi_config(cfg);
	m_state = STATE_LATE;
}

// Return the legacy state machine to hunting.
void rx_stage_a_leave_late_entry(void) {
	m_state = STATE_HUNT;
}

// Legacy preamble detector: differential correlation against the Fixed section.  It never
// accepts in this port (the shipped path finds the preamble in appd_rx.cpp); kept as the
// skeleton of the streaming design.
bool rx_detect_preamble(fcmplx *p, int &mp) {
	// Correlate the rx seq differential vs reference diff
	// Compensates for frequency error
	diff_samples(p, m_diff_samples, m_sz);
	fcmplx t[4];
	for (int i = 0; i < 4; i++) {
		t[i] = correlate_fixed_section(m_diff_samples, m_fixed_diff[i], m_sz);
		//printf("T %f\n", t[i].re*t[i].re + t[i].im*t[i].im);
	}
	// Find which walsh symbol is the most likely
	float max = 0;
	mp = 0;
	for (int i = 0; i < 4; i++) {
		float v = sqrt((t[i].re*t[i].re) + (t[i].im*t[i].im));
		if (v > max) {
			max = v;
			mp  = i;
		}
	}
	// See if passes thresholds
	FLT sm = mag(p, m_sz);
	int votes = vote_fixed_section(m_diff_samples, m_fixed_diff[mp], m_sz);
	if (votes > (m_sz - (m_sz / 4))) {
		if(mp != 4 ) printf("Votes %d %d\n", votes, mp);
	}
	return false;
}

// Legacy free-running receive state machine, fed one symbol at a time.  Incomplete in this
// port and not used by the shipped decode path, which drives appd_rx.cpp over a window.
void rx_stage_a(fcmplx s) {
	static int     m_sample_count;
	static uint8_t m_dibit[10];
	int mp;
	// Update the circular buffer
	fcmplx *p = fixed_buffer(s);
	// Update the sample counter
	m_sample_count = (m_sample_count + 1);
	if (m_state == STATE_HUNT) {
		if( rx_detect_preamble(p, mp) == true ){
			if ( mp == 3)
				m_state = STATE_C3;
			else
				m_state = STATE_FIXED;
		}
	}
	else {
		// Remove frequency error
	}

	switch (m_state) {
	case STATE_HUNT:
		// Do nothing, handled above
	    break;
	case STATE_FIXED:
		if (m_sample_count == (m_sz * 2)) {
			// When found
			m_dibit[0] = parse_fixed_section(p, m_sz);
			m_sample_count = 0;
			// See if last 
			if (m_dibit[0] == 0x03) m_state = STATE_C3;
		}
		break;
	case STATE_LATE:
		// To be added later
		break;
	case STATE_C3:
		if (m_sample_count == (m_sz * 2)) {
			m_dibit[3] = parse_count_section(p, m_sz);
			m_sample_count = 0;
			m_state = STATE_C2;
		}
		break;
	case STATE_C2:
		if (m_sample_count == (m_sz * 2)) {
			m_dibit[2] = parse_count_section(p, m_sz);
			m_sample_count = 0;
			m_state = STATE_C1;
		}
		break;
	case STATE_C1:
		if (m_sample_count == (m_sz * 2)) {
			m_dibit[1] = parse_count_section(p, m_sz);
			m_sample_count = 0;
			m_state = STATE_C0;
		}
		break;
	case STATE_C0:
		if (m_sample_count == (m_sz * 2)) {
			m_dibit[0] = parse_count_section(p, m_sz);
			m_sample_count = 0;
			uint8_t cnt;
			parse_count(m_dibit, cnt);
			if (cnt == 0)
				m_state = STATE_W4;
			else
				m_state = STATE_C3;
		}
		break;
	case STATE_W4:
		if (m_sample_count == (m_sz * 2)) {
			m_dibit[4] = parse_wid_section(p, m_sz);
			m_sample_count = 0;
			m_state = STATE_W3;
		}
		break;
	case STATE_W3:
		if (m_sample_count == (m_sz * 2)) {
			m_dibit[3] = parse_wid_section(p, m_sz);
			m_sample_count = 0;
			m_state = STATE_W2;
		}
		break;
	case STATE_W2:
		if (m_sample_count == (m_sz * 2)) {
			m_dibit[2] = parse_wid_section(p, m_sz);
			m_sample_count = 0;
			m_state = STATE_W1;
		}
		break;
	case STATE_W1:
		if (m_sample_count == (m_sz * 2)) {
			m_dibit[1] = parse_wid_section(p, m_sz);
			m_sample_count = 0;
			m_state = STATE_W0;
		}
		break;
	case STATE_W0:
		if (m_sample_count == (m_sz * 2)) {
			m_dibit[0] = parse_wid_section(p, m_sz);
			m_sample_count = 0;
			MConfig cfg;
			parse_wid(m_dibit, cfg);
			// Configure the frame receive module 
			rx_frame_config(cfg);
			rx_frame_preamble(p, m_sz);
			deinterleave_config(cfg);
			depuncture_config(cfg);
			viterbi_config(cfg);
			m_state = STATE_FRAME;
		}
		break;
	case STATE_FRAME:
		rx_frame_sample(p[0]);
		break;
	default:
		break;
	}
}