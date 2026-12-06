#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include "tables.h"

//
// This is not the most elegant way to do it but ....
//

uint8_t walsh_churn4(FLT *m) {
	FLT s[4];
	s[0] = m[0] + m[1] + m[2] + m[3];
	s[1] = m[0] - m[1] + m[2] - m[3];
	s[2] = m[0] + m[1] - m[2] - m[3];
	s[3] = m[0] - m[1] - m[2] + m[3];
	FLT mf = s[0];
	int mi = 0;
	for (uint8_t i = 1; i < 4; i++) {
		if (s[i] > mf) {
			mf = s[i];
			mi = i;
		}
	}
	return mi;
}

// Correlate one 32-chip Walsh symbol against the four scrambled di-bit patterns and return
// the best one (the legacy preamble/chip demodulator).
uint8_t walsh_decode4(fcmplx *in, int len) {
	FLT m[4];

	m[0] = m[1] = m[2] = m[3] = 0;

	for (int i = 0; i < len; i += 4) {
		m[0] += in[i].re;
		m[1] += in[i+1].re;
		m[2] += in[i+2].re;
		m[3] += in[i+3].re;
	}
	return walsh_churn4(m);
}

// As walsh_decode4 for the 8-way (quad-bit) chip form.
uint8_t walsh_decode8(fcmplx *in, int len) {
	FLT m[4];

	m[0] = m[1] = m[2] = m[3] = 0;

	for (int i = 0; i < len; i += 8) {
		m[0] += in[i].re     - in[i + 4].re;
		m[1] += in[i + 1].re - in[i + 5].re;
		m[2] += in[i + 2].re - in[i + 6].re;
		m[3] += in[i + 3].re - in[i + 7].re;
	}
	return walsh_churn4(m);	FLT s[4];
}

// Fast 16-point Walsh-Hadamard transform of sixteen soft metrics.
int walsh_churn16(FLT *m) {

	FLT s[16];
	s[0]  = m[0] + m[1] + m[2] + m[3] + m[4] + m[5] + m[6] + m[7] - m[8] - m[9] - m[10] - m[11] - m[12] - m[13] - m[14] - m[15];
	s[1]  = m[0] - m[1] + m[2] - m[3] + m[4] - m[5] + m[6] - m[7] - m[8] + m[9] - m[10] + m[11] - m[12] + m[13] - m[14] + m[15];
	s[2]  = m[0] + m[1] - m[2] - m[3] + m[4] + m[5] - m[6] - m[7] - m[8] - m[9] + m[10] + m[11] - m[12] - m[13] + m[14] + m[15];
	s[3]  = m[0] - m[1] - m[2] + m[3] + m[4] - m[5] - m[6] + m[7] + m[8] - m[9] - m[10] + m[11] + m[12] - m[13] - m[14] + m[15];
	s[4]  = m[0] + m[1] + m[2] + m[3] - m[4] - m[5] - m[6] - m[7] + m[8] + m[9] + m[10] + m[11] - m[12] - m[13] - m[14] - m[15];
	s[5]  = m[0] - m[1] + m[2] - m[3] - m[4] + m[5] - m[6] + m[7] + m[8] - m[9] + m[10] - m[11] - m[12] + m[13] - m[14] + m[15];
	s[6]  = m[0] + m[1] - m[2] - m[3] - m[4] - m[5] + m[6] + m[7] + m[8] + m[9] - m[10] - m[11] - m[12] - m[13] + m[14] + m[15];
	s[7]  = m[0] - m[1] - m[2] + m[3] - m[4] + m[5] + m[6] - m[7] + m[8] - m[9] - m[10] + m[11] - m[12] + m[13] + m[14] - m[15];
	s[8]  = m[0] + m[1] + m[2] + m[3] + m[4] + m[5] + m[6] + m[7] - m[8] - m[9] - m[10] - m[11] - m[12] - m[13] - m[14] - m[15];
	s[9]  = m[0] - m[1] + m[2] - m[3] + m[4] - m[5] + m[6] - m[7] - m[8] + m[9] - m[10] + m[11] - m[12] + m[13] - m[14] + m[15];
	s[10] = m[0] + m[1] - m[2] - m[3] + m[4] + m[5] - m[6] - m[7] - m[8] - m[9] + m[10] + m[11] - m[12] - m[13] + m[14] + m[15];
	s[11] = m[0] - m[1] - m[2] + m[3] + m[4] - m[5] - m[6] + m[7] - m[8] + m[9] + m[10] - m[11] - m[12] + m[13] + m[14] - m[15];
	s[12] = m[0] + m[1] + m[2] + m[3] - m[4] - m[5] - m[6] - m[7] - m[8] - m[9] - m[10] - m[11] + m[12] + m[13] + m[14] + m[15];
	s[13] = m[0] - m[1] + m[2] - m[3] - m[4] + m[5] - m[6] + m[7] - m[8] + m[9] - m[10] + m[11] + m[12] - m[13] + m[14] - m[15];
	s[14] = m[0] + m[1] - m[2] - m[3] - m[4] - m[5] + m[6] + m[7] - m[8] - m[9] + m[10] + m[11] + m[12] + m[13] - m[14] - m[15];
	s[15] = m[0] - m[1] - m[2] + m[3] - m[4] + m[5] + m[6] - m[7] - m[8] + m[9] + m[10] - m[11] + m[12] - m[13] - m[14] + m[15];

	FLT mf = s[0];
	int mi = 0;
	for (uint8_t i = 1; i < 16; i++) {
		if (s[i] > mf) {
			mf = s[i];
			mi = i;
		}
	}
	return mi;
}

// Decode one Walsh symbol against 16 scrambled patterns.
uint8_t walsh_decode16(fcmplx *in, int len) {
	FLT m[16];

	memset(m, 0, sizeof(FLT) * 16);

	for (int i = 0; i < len; i += 16) {
		m[0]  += in[i].re;
		m[1]  += in[i + 1].re;
		m[2]  += in[i + 2].re;
		m[3]  += in[i + 3].re;
		m[4]  += in[i + 4].re;
		m[5]  += in[i + 5].re;
		m[6]  += in[i + 6].re;
		m[7]  += in[i + 7].re;
		m[8]  += in[i + 8].re;
		m[9]  += in[i + 9].re;
		m[10] += in[i + 10].re;
		m[11] += in[i + 11].re;
		m[12] += in[i + 12].re;
		m[13] += in[i + 13].re;
		m[14] += in[i + 14].re;
		m[15] += in[i + 15].re;
	}
	return walsh_churn16(m);
}

// Decode one Walsh symbol against 32 scrambled patterns (the quad-bit high-bandwidth form).
uint8_t walsh_decode32(fcmplx *in, int len) {
	FLT m[16];

	memset(m, 0, sizeof(FLT) * 16);

	for (int i = 0; i < len; i += 32) {
		m[0] += in[i].re       - in[i + 16].re;
		m[1] += in[i + 1].re   - in[i + 17].re;
		m[2] += in[i + 2].re   - in[i + 18].re;
		m[3] += in[i + 3].re   - in[i + 19].re;
		m[4] += in[i + 4].re   - in[i + 20].re;
		m[5] += in[i + 5].re   - in[i + 21].re;
		m[6] += in[i + 6].re   - in[i + 22].re;
		m[7] += in[i + 7].re   - in[i + 23].re;
		m[8] += in[i + 8].re   - in[i + 24].re;
		m[9] += in[i + 9].re   - in[i + 25].re;
		m[10] += in[i + 10].re - in[i + 26].re;
		m[11] += in[i + 11].re - in[i + 27].re;
		m[12] += in[i + 12].re - in[i + 28].re;
		m[13] += in[i + 13].re - in[i + 29].re;
		m[14] += in[i + 14].re - in[i + 30].re;
		m[15] += in[i + 15].re - in[i + 31].re;
	}
	return walsh_churn16(m);
}
static fcmplx m_wbuff[4096];
//
// in  = samples at 2x symbol rate
// len = length of walsh symbol

uint8_t parse_fixed_section(fcmplx *in, int len) {
	uint8_t db;
	// Descramble
	for (int i = 0; i < len; i++) {
		m_wbuff[i].re = cmultRealConj(in[i * 2], symbol_map_8psk[fixedPN[i % 256]]);
		m_wbuff[i].im = cmultImagConj(in[i * 2], symbol_map_8psk[fixedPN[i % 256]]);
	}
	db = walsh_decode4( m_wbuff, len);
	return db;
}

// De-scramble the Count section with the count PN sequence and decode its Walsh symbol.
// LEGACY: used only by the legacy stage A chain (rx_stage_a.cpp).
uint8_t parse_count_section(fcmplx *in, int len) {
	uint8_t db;
	// Descramble
	for (int i = 0; i < len; i++) {
		m_wbuff[i].re = cmultRealConj(in[i * 2], symbol_map_8psk[cntPN[i % 256]]);
		m_wbuff[i].im = cmultImagConj(in[i * 2], symbol_map_8psk[cntPN[i % 256]]);
	}
	db = walsh_decode4(m_wbuff, len);
	return db;
}

// De-scramble the WID section with the WID PN sequence and decode its Walsh symbol.
uint8_t parse_wid_section(fcmplx *in, int len) {
	uint8_t db;
	// Descramble
	for (int i = 0; i < len; i++) {
		m_wbuff[i].re = cmultRealConj(in[i * 2], symbol_map_8psk[widPN[i % 256]]);
		m_wbuff[i].im = cmultImagConj(in[i * 2], symbol_map_8psk[widPN[i % 256]]);
	}
	db = walsh_decode4(m_wbuff, len);
	return db;
}

// Assemble the Count di-bits into the number of remaining super-frames, checking the three
// parity bits; false when they disagree (a corrupted read).
bool parse_count(uint8_t *c, uint8_t &cnt) {
	uint8_t b[8];
	b[7] = c[3] >> 1;
	b[6] = c[3] & 1;
	b[5] = c[2] >> 1;
	b[4] = c[2] & 1;
	b[3] = c[1] >> 1;
	b[2] = c[1] & 1;
	b[1] = c[0] >> 1;
	b[0] = c[0] & 1;
	cnt  = b[4]  << 4;
	cnt |= b[3] << 3;
	cnt |= b[2] << 2;
	cnt |= b[1] << 1;
	cnt |= b[0];
	if (b[7] ^ b[1] ^ b[2] ^ b[3]) return false;
	if (b[6] ^ b[2] ^ b[3] ^ b[4]) return false;
	if (b[5] ^ b[0] ^ b[1] ^ b[2]) return false;
	return true;
}

// Decode the WID di-bits into waveform, interleaver and constraint length, checking the parity
// bits.  The bandwidth is the caller's, since nothing in the preamble carries it.
bool parse_wid(uint8_t *w, MConfig &cfg) {
	uint8_t d[10];
	// D.5.2.1.3.2: w4 holds d9,d8 ... w0 holds d1,d0.
	d[9] = (w[4] >> 1) & 1;
	d[8] = w[4] & 1;
	d[7] = (w[3] >> 1) & 1;
	d[6] = w[3] & 1;
	d[5] = (w[2] >> 1) & 1;
	d[4] = w[2] & 1;
	d[3] = (w[1] >> 1) & 1;
	d[2] = w[1] & 1;
	d[1] = (w[0] >> 1) & 1;
	d[0] = w[0] & 1;

	if (d[2] ^ d[9] ^ d[8] ^ d[7]) return false;
	if (d[1] ^ d[7] ^ d[6] ^ d[5]) return false;
	if (d[0] ^ d[5] ^ d[4] ^ d[3]) return false;

	cfg.wn   = (Wn)((d[9] << 3) | (d[8] << 2) | (d[7] << 1) | d[6]);
	cfg.ilen = (Ilen)((d[5] << 1) | d[4]);
	cfg.ck   = (Ck)d[3];
	return true;
}
