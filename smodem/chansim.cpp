// LEGACY -- not on the shipped receive path.
//
// The original channel simulator (fading, noise, multipath) used by the legacy receive tests.
// The tests now use hfchan.cpp.  Nothing calls this file.  See LEGACY.md.
#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include "tables.h"
#include "chansim.h"


uint32_t s0a, s1a, s2a;
uint32_t s0b, s1b, s2b, s3b;
float m_r, m_f;

double m_sample_rate;
#define MAX_PATHS 20
#define MAX_SAMPLES 0xFFFFFF

#define DELAY_N 2000

fcmplx m_delay[DELAY_N];
int m_delay_ptr;
int m_n_paths;

// Seed the legacy channel simulator's generators.
void random_init(void) {
	s0a = 0x12345;
	s1a = 0x56789;
	s2a = 0xabcdef;

	s0b = 0xF1DEDDB;
	s1b = 0x271567A;
	s2b = 0x197BCDE;
	s3b = 0xAB123CD;
}

// Uniform random number in [-1,1].
double random_a(void) {

	s0a = ((s0a & 0xFFFFFFFE) << 12) ^ (((s0a << 13) ^ s0a) >> 19);
	s1a = ((s1a & 0xFFFFFFF8) << 4) ^ (((s1a << 2) ^ s1a) >> 25);
	s2a = ((s2a & 0xFFFFFFF0) << 17) ^ (((s2a << 3) ^ s2a) >> 11);
	double m = s0a^s1a^s2a;
	return m / 0xFFFFFFFF;
}

// Uniform random number in [0,1).
double random_b(void) {

	s0b = ((s0b & 0xFFFFFFFE) << 18) ^ (((s0b << 6) ^ s0b) >> 13);
	s1b = ((s1b & 0xFFFFFFF8) << 2) ^ (((s1b << 2) ^ s1b) >> 27);
	s2b = ((s2b & 0xFFFFFFF0) << 7) ^ (((s2b << 13) ^ s2b) >> 21);
	s3b = ((s3b & 0xFFFFFF80) << 13) ^ (((s3b << 3) ^ s3b) >> 12);

	double m = s0b^s1b^s2b^s3b;
	return ((m / 0xFFFFFFFF)*(2 * M_PI));
}

// One complex Gaussian noise sample.
fcmplx noise(void) {
	fcmplx n;
	float a = (float)sqrt(-2 * log10(random_a()));
	float b = (float)random_b();
	n.re = (float)a*cosf(b);
	n.im = (float)a*sinf(b);

	return n;
}

// Reset the noise generator.
void noise_init(void) {
	random_init();
}

// Set the noise level from an SNR in dB.
void noise_set_sn(double sn) {
	m_r = (float)pow(10, sn / 18);
	m_f = 1.0f / (1 + m_r);
}

// Add the current noise level to one sample.
fcmplx noise_add(fcmplx s) {
	s.re = (float)(s.re*m_r + noise().re)*m_f;
	s.im = (float)(s.im*m_r + noise().im)*m_f;
	return s;
}

static PathVars m_paths[MAX_PATHS];

// Apply a frequency offset to one sample, carrying the phase accumulator across calls.
fcmplx chansim_freq_offset(fcmplx s, float &acc, float delta) {
	fcmplx nco;
	fcmplx out;
	nco.re = cosf(acc);
	nco.im = sinf(acc);
	out.re = cmultReal(s, nco);
	out.im = cmultImag(s, nco);
	acc += delta;
	double iptr;
	double frac = modf(acc / (2 * M_PI), &iptr);
	acc = (FLT)(2 * M_PI*frac);
	return out;
}

// Apply a sinusoidal fade of the given depth to one sample.
fcmplx chansim_fade(fcmplx s, float &acc, float delta, float mag) {
	float x = (1.0f + cos(acc))/2.0f;
	x = x * (1 - mag);
	s.re = s.re*(x+mag);
	s.im = s.im*(x+mag);

	acc += delta;
	double iptr;
	double frac = modf(acc / (2 * M_PI), &iptr);
	acc = (FLT)(2 * M_PI*frac);
	return s;
}

// Advance one multipath tap and return its contribution for the next sample.
fcmplx chansim_path(int id) {
	fcmplx p;
	// Get the delayed sample
	p = m_delay[(m_delay_ptr + DELAY_N - m_paths[id].delay_inc) % DELAY_N];
	p = chansim_freq_offset(p, m_paths[id].offset_acc, m_paths[id].offset_inc);

	// Apply the magnitude
	p.re *= m_paths[id].mag;
	p.im *= m_paths[id].mag;
	return p;
}

// Load a multipath channel description (paths, offsets, fades).
void chansim_config(ChannelSim chan) {
	m_n_paths = chan.n_p;
	noise_init();
	noise_set_sn(chan.snr);
	for (int i = 0; i < chan.n_p; i++) {
		m_paths[i].delay_inc = (chan.p[i].delay*m_sample_rate);
		m_paths[i].mag       = (float)(pow(10,chan.p[i].mag / 10.0f));
		m_paths[i].offset_inc = (float)(2.0f * M_PI*chan.p[i].offset_freq / m_sample_rate);
		m_paths[i].fade_acc = 0;
		m_paths[i].fade_inc = (float)(2.0f * M_PI*chan.p[i].fade_freq / m_sample_rate);
		m_paths[i].fade_mag = (float)(pow(10, -chan.p[i].fade_depth/20.0f));
		printf("Fade Mag %f\n", m_paths[i].fade_mag);
	}
}

// Set the legacy simulator's sample rate.
void chansim_sample_rate(int sr) {
	m_sample_rate = sr;
}

// Run a block through the legacy multipath channel simulator.
void chansim(scmplx *in, int len) {
	fcmplx s;
	for (int i = 0; i < len; i++)
	{
		m_delay[m_delay_ptr].re = (float)(in[i].re*0.00003f);
		m_delay[m_delay_ptr].im = (float)(in[i].im*0.00003f);
		// Do processing
		s.re = s.im = 0;
		for (int j = 0; j < m_n_paths; j++) {
			fcmplx pth = chansim_path(j);
			pth = chansim_fade(pth, m_paths[j].fade_acc, m_paths[j].fade_inc, m_paths[j].fade_mag);
			s.re += pth.re;
			s.im += pth.im;
		}
		s = noise_add(s);
		// Update 
		in[i].re = (short)(s.re * 0x7FFF);
		in[i].im = (short)(s.im * 0x7FFF);
		m_delay_ptr = (m_delay_ptr + 1) % DELAY_N;
	}
}