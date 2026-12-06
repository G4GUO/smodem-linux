// SIMULATION SUPPORT -- not used by the receiver or the transmitter.
//
// The ITU-R F.1487 / MIL-STD-188-110D channel simulator (Watterson two-path and the Table
// D-LXV static profiles) used by the tests.  See LEGACY.md.
// hfchan.cpp : HF channel simulator for receiver testing.  See hfchan.h.
//
// Two-path Watterson model: each path is an independent complex Gaussian process with a
// Gaussian Doppler spectrum, multiplying a fractionally delayed copy of the input.  The
// F.1487 frequency spread is 2-sigma of the Gaussian PSD.  Static profiles use fixed,
// equal-power taps for the Table D-LXV delay sets.
#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include <string.h>
#include <vector>
#include "hfchan.h"
#include "fft.h"

static unsigned long long g_rng = 0x9e3779b97f4a7c15ull;

// Uniform random number in [0,1) from the simulator's xorshift generator.
static double urand(void)
{
	g_rng ^= g_rng << 13;
	g_rng ^= g_rng >> 7;
	g_rng ^= g_rng << 17;
	return (double)((g_rng >> 11) & 0xFFFFFFFFull) / 4294967296.0;
}

// Box-Muller: unit-variance real Gaussian.
static double gauss(void)
{
	double u1 = urand();
	if (u1 < 1e-12) u1 = 1e-12;
	double u2 = urand();
	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

// Smallest power of two not below n.
static int next_pow2(int n)
{
	int p = 1;
	while (p < n) p <<= 1;
	return p;
}

// One complex fading process of n samples, unit mean power, Gaussian Doppler PSD
// with 2-sigma = spread_hz.
//
// The process is generated on a coarse grid whose sample rate resolves the Doppler
// spectrum (a short burst at 4800 Hz with 0.1 Hz spread would otherwise keep only the
// DC bin of the FFT, i.e. produce a static channel), then interpolated to the rate the
// caller needs.
static void fading_gains(int n, double fs, double spread_hz, std::vector<fcmplx> &g)
{
	g.assign((size_t)n, fcmplx{1.0f, 0.0f});
	if (spread_hz <= 0.0) return;
	const double sigma = 0.5 * spread_hz;       // 2-sigma is the spread
	double fsf = 200.0 * sigma;
	if (fsf < 20.0) fsf = 20.0;
	if (fsf > fs) fsf = fs;
	const int nf = (int)((double)n * fsf / fs) + 16;
	const int N = next_pow2(nf + 64);
	if (N > 262144) {                            // Fft class limit
		for (int i = 0; i < n; i++) g[(size_t)i] = fcmplx{1.0f, 0.0f};
		return;
	}
	Fft fft;
	fft.size(N);
	std::vector<fcmplx> a((size_t)N);
	for (int i = 0; i < N; i++)
		a[(size_t)i] = fcmplx{(float)(gauss() / sqrt(2.0)), (float)(gauss() / sqrt(2.0))};
	fft.fft(a.data());
	for (int k = 0; k < N; k++) {
		double f = (k <= N / 2) ? (double)k * fsf / N : (double)(k - N) * fsf / N;
		double h = exp(-f * f / (4.0 * sigma * sigma));
		a[(size_t)k].re = (float)(a[(size_t)k].re * h);
		a[(size_t)k].im = (float)(a[(size_t)k].im * h);
	}
	fft.ifft(a.data());
	double p = 0;
	for (int i = 0; i < nf; i++) p += (double)a[(size_t)i].re * a[(size_t)i].re + (double)a[(size_t)i].im * a[(size_t)i].im;
	double norm = p > 0 ? 1.0 / sqrt(p / nf) : 1.0;
	// Linear interpolation to the caller's rate; the process is smooth on this grid.
	for (int i = 0; i < n; i++) {
		double t = (double)i * fsf / fs;
		int i0 = (int)t;
		double fr = t - i0;
		if (i0 >= nf - 1) i0 = nf - 2 > 0 ? nf - 2 : 0;
		fcmplx a0 = a[(size_t)i0], a1 = a[(size_t)(i0 + 1 < nf ? i0 + 1 : i0)];
		g[(size_t)i].re = (float)((a0.re + fr * (a1.re - a0.re)) * norm);
		g[(size_t)i].im = (float)((a0.im + fr * (a1.im - a0.im)) * norm);
	}
}

// Fill a channel description from a profile name: the F.1487 mid-latitude paths or a
// MIL-STD-188-110D Table D-LXV static profile.
bool hfchan_profile(const char *name, HfChan *c)
{
	if (!c) return false;
	memset(c, 0, sizeof(*c));
	c->n_paths = 1;
	c->delay_ms[0] = 0.0;
	c->gain_db[0] = 0.0;
	if (!name || !*name || !strcmp(name, "awgn")) return true;
	if (!strcmp(name, "quiet")) {                 // F.1487 mid-lat quiet
		c->n_paths = 2; c->delay_ms[1] = 0.5; c->gain_db[1] = 0.0; c->doppler_hz = 0.1;
		return true;
	}
	if (!strcmp(name, "moderate")) {              // F.1487 mid-lat moderate
		c->n_paths = 2; c->delay_ms[1] = 1.0; c->gain_db[1] = 0.0; c->doppler_hz = 0.5;
		return true;
	}
	if (!strcmp(name, "poor") || !strcmp(name, "disturbed")) { // F.1487 mid-lat disturbed
		c->n_paths = 2; c->delay_ms[1] = 2.0; c->gain_db[1] = 0.0; c->doppler_hz = 1.0;
		return true;
	}
	if (!strcmp(name, "nvis")) {                  // F.1487 mid-lat disturbed NVIS
		c->n_paths = 2; c->delay_ms[1] = 7.0; c->gain_db[1] = 0.0; c->doppler_hz = 1.0;
		return true;
	}
	if (!strcmp(name, "lowlat")) {                // F.1487 low-lat disturbed
		c->n_paths = 2; c->delay_ms[1] = 6.0; c->gain_db[1] = 0.0; c->doppler_hz = 10.0;
		return true;
	}
	if (!strcmp(name, "static3")) {               // D-LXV 3 kHz WID 2
		c->n_paths = 3; c->delay_ms[1] = 3.0; c->delay_ms[2] = 9.0;
		c->gain_db[1] = 0.0; c->gain_db[2] = 0.0;
		return true;
	}
	if (!strcmp(name, "static3b")) {              // D-LXV 3 kHz WID 10
		c->n_paths = 3; c->delay_ms[1] = 2.0; c->delay_ms[2] = 4.5;
		c->gain_db[1] = 0.0; c->gain_db[2] = 0.0;
		return true;
	}
	if (!strcmp(name, "static48a")) {             // D-LXV 48 kHz WID 10
		c->n_paths = 4; c->delay_ms[1] = 1.5; c->delay_ms[2] = 3.0; c->delay_ms[3] = 4.0;
		c->gain_db[1] = 0.0; c->gain_db[2] = 0.0; c->gain_db[3] = 0.0;
		return true;
	}
	if (!strcmp(name, "static48b")) {             // D-LXV 48 kHz WID 5
		c->n_paths = 3; c->delay_ms[1] = 2.5; c->delay_ms[2] = 4.0;
		c->gain_db[1] = 0.0; c->gain_db[2] = 0.0;
		return true;
	}
	return false;
}

// Apply a channel to a block in place: each path a faded, fractionally delayed copy, the sum
// normalised to unit power, then the carrier offset.
void hfchan_apply(fcmplx *x, int n, double fs, const HfChan &c, unsigned seed,
                  double *out_peak)
{
	if (!x || n <= 0 || fs <= 0 || c.n_paths <= 0) return;
	g_rng = 0x9e3779b97f4a7c15ull ^ ((unsigned long long)seed * 0x2545F4914F6CDD1Dull);

	const int S = 8;                              // fractional-delay half-length
	std::vector<fcmplx> out((size_t)n, fcmplx{0, 0});
	std::vector<fcmplx> g;
	double psum = 0;

	for (int p = 0; p < c.n_paths && p < HFCHAN_MAX_PATHS; p++) {
		fading_gains(n, fs, c.doppler_hz, g);
		// The interpolation kernel spans k = -S..S, so add S samples of common delay:
		// that makes the simulated channel causal (a real channel is), and the probe
		// tail is then not contaminated by the following data block.
		const double d = c.delay_ms[p] * 1e-3 * fs;
		const int di = (int)floor(d) + S;
		const double frac = d - floor(d);
		double tap[2 * 8 + 1];
		double tn = 0;
		for (int k = -S; k <= S; k++) {
			double t = (double)k - frac;
			double w = 0.5 * (1.0 + cos(M_PI * t / (S + 1)));   // Hann window
			tap[k + S] = (t == 0.0) ? 1.0 : sin(M_PI * t) / (M_PI * t) * w;
			tn += tap[k + S];
		}
		if (tn != 0) for (int k = 0; k < 2 * S + 1; k++) tap[k] /= tn;    // unity DC gain

		const double amp = pow(10.0, c.gain_db[p] / 20.0);
		psum += pow(10.0, c.gain_db[p] / 10.0);

		for (int j = 0; j < n; j++) {
			double ar = 0, ai = 0;
			for (int k = -S; k <= S; k++) {
				int idx = j - di - k;
				if (idx < 0 || idx >= n) continue;
				const double t = tap[k + S];
				ar += t * x[idx].re;
				ai += t * x[idx].im;
			}
			const fcmplx gj = g[(size_t)j];
			out[(size_t)j].re += (float)(amp * (gj.re * ar - gj.im * ai));
			out[(size_t)j].im += (float)(amp * (gj.re * ai + gj.im * ar));
		}
	}

	const double norm = psum > 0 ? 1.0 / sqrt(psum) : 1.0;
	const double off = 2.0 * M_PI * c.offset_hz / fs;
	double peak = 0;
	for (int i = 0; i < n; i++) {
		double ph = off * i;
		double cph = cos(ph), sph = sin(ph);
		double re = norm * (out[(size_t)i].re * cph - out[(size_t)i].im * sph);
		double im = norm * (out[(size_t)i].re * sph + out[(size_t)i].im * cph);
		x[i].re = (float)re;
		x[i].im = (float)im;
		double a = fabs(re) > fabs(im) ? fabs(re) : fabs(im);
		if (a > peak) peak = a;
	}
	if (out_peak) *out_peak = peak;
}
