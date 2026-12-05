// sense_test.cpp : the phase-coherence detector (smodem/signal_sense.h) on its own.
//
// Checks the three things the algorithm promises:
//   - a stream with a coherent phase trajectory reads as busy, at any amplitude;
//   - noise reads as quiet, with a low false-alarm rate;
//   - on an 8PSK waveform the detection rate against Es/N0, and under the F.1487 Poor channel.
//
// The signal is synthesised here (8PSK, 20 samples/symbol, RRC roll-off 0.35), so the check
// does not depend on the modem's transmit chain.
#include "stdafx.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include "mdefs.h"
#include "tables.h"
#include "hfchan.h"
#include "signal_sense.h"

static uint32_t g_seed = 0x13579bdfu;
static uint32_t rnd(void) { g_seed = g_seed * 1664525u + 1013904223u; return g_seed; }
static double urand(void) { return (double)(rnd() >> 8) / 16777216.0; }
static double gauss(void)
{
	double u1 = urand(), u2 = urand();
	if (u1 < 1e-12) u1 = 1e-12;
	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

// Root-raised-cosine pulse, the shape that makes the phase trajectory band-limited.
static std::vector<double> rrc(int sps, double beta)
{
	const int half = 25 * sps;
	std::vector<double> h((size_t)(2 * half + 1));
	double e = 0;
	for (int i = -half; i <= half; i++) {
		const double t = (double)i / (double)sps;
		double v;
		if (fabs(t) < 1e-9) v = 1.0;
		else v = sin(M_PI * t) / (M_PI * t) * cos(M_PI * beta * t) / (1.0 - pow(2.0 * beta * t, 2.0));
		h[(size_t)(i + half)] = v;
		e += v * v;
	}
	const double s = 1.0 / sqrt(e);
	for (double &v : h) v *= s;
	return h;
}

// 8PSK at sps samples per symbol, unit mean power, with complex Gaussian noise for the given
// Es/N0.  snr_db < 0 gives noise only.
static std::vector<fcmplx> make_stream(int blocks, int block_samples, int sps, double snr_db,
                                       bool noise_only)
{
	const int n = blocks * block_samples;
	std::vector<fcmplx> x((size_t)n, fcmplx{0.0f, 0.0f});
	if (!noise_only) {
		const int nsym = n / sps + 1;
		std::vector<fcmplx> up((size_t)(nsym * sps), fcmplx{0.0f, 0.0f});
		for (int i = 0; i < nsym; i++) {
			const int k = (int)(rnd() % 8u);
			up[(size_t)(i * sps)] = symbol_map_8psk[k];
		}
		const std::vector<double> h = rrc(sps, 0.35);
		const int half = (int)h.size() / 2;
		for (int i = 0; i < n; i++) {
			double ar = 0, ai = 0;
			for (int j = 0; j < (int)h.size(); j++) {
				const int k = i - half + j;
				if (k < 0 || k >= (int)up.size()) continue;
				ar += h[(size_t)j] * up[(size_t)k].re;
				ai += h[(size_t)j] * up[(size_t)k].im;
			}
			x[(size_t)i].re = (float)ar;
			x[(size_t)i].im = (float)ai;
		}
		double p = 0;
		for (const fcmplx &q : x) p += (double)q.re * q.re + (double)q.im * q.im;
		const double s = p > 0 ? 1.0 / sqrt(p / (double)n) : 1.0;
		for (fcmplx &q : x) { q.re = (float)(q.re * s); q.im = (float)(q.im * s); }
	}
	// Complex noise of variance 1/(2 Es/N0) per dimension gives the requested Es/N0 for a
	// unit-power signal.
	const double sigma = sqrt(1.0 / (2.0 * pow(10.0, snr_db / 10.0)));
	for (fcmplx &q : x) {
		q.re += (float)(gauss() * sigma);
		q.im += (float)(gauss() * sigma);
	}
	return x;
}

// Fraction of blocks the detector calls busy.
static double busy_fraction(const std::vector<fcmplx> &x, SignalSense &sense)
{
	sense.reset();
	sense.push(x.data(), (int)x.size());
	return sense.blocks() ? (double)sense.busy_blocks() / (double)sense.blocks() : 0.0;
}

int main(void)
{
	setbuf(stdout, NULL);
	const int sps = 20;
	const int block = 480;                 // 10 ms at 48 kSa/s
	const int blocks = 200;
	const double fs = 48000.0;
	SignalSenseConfig cfg;
	cfg.block_samples = block;
	SignalSense sense(cfg);
	int err = 0;

	// --- coherent stream: a constant phase step (a carrier offset) reads as busy at any level
	{
		std::vector<fcmplx> tone((size_t)(block * blocks));
		for (size_t i = 0; i < tone.size(); i++) {
			const double ph = 0.2 * (double)i;
			const float a = (i < tone.size() / 2) ? 1.0f : 0.01f;   // two levels: scale free
			tone[i].re = a * (float)cos(ph);
			tone[i].im = a * (float)sin(ph);
		}
		const double f = busy_fraction(tone, sense);
		printf("constant phase step:       busy %.3f of %d blocks\n", f, blocks);
		if (f < 0.99) { printf("  FAIL: coherent stream not detected\n"); err++; }
	}

	// --- noise only: the false-alarm rate
	{
		const std::vector<fcmplx> nz = make_stream(blocks, block, sps, 0.0, true);
		const double f = busy_fraction(nz, sense);
		const SignalSenseResult r = signal_sense_measure(nz.data(), (int)nz.size(),
		                                                 cfg.step_rad, cfg.busy_incoherent);
		printf("noise only:                busy %.3f (incoherent %.3f, median step %+.3f rad)\n",
		       f, r.incoherent, r.median_step_rad);
		if (f > 0.02) { printf("  FAIL: false alarms on noise\n"); err++; }
	}

	// --- 8PSK against Es/N0
	printf("8PSK, %d samples/symbol, RRC 0.35, %d blocks of %d samples:\n", sps, blocks, block);
	for (double db = -5.0; db <= 20.0; db += 5.0) {
		const std::vector<fcmplx> x = make_stream(blocks, block, sps, db, false);
		sense.reset();
		sense.push(x.data(), (int)x.size());
		const SignalSenseResult &r = sense.result();
		printf("  Es/N0 %+5.1f dB: busy %.3f  incoherent %.3f (signal)  median step %+.4f rad\n",
		       db, busy_fraction(x, sense), r.incoherent, r.median_step_rad);
	}

	// --- under the F.1487 Poor channel (2 ms, 1 Hz), at a comfortable SNR
	{
		const std::vector<fcmplx> x0 = make_stream(blocks, block, sps, 100.0, false);
		std::vector<fcmplx> x = x0;
		HfChan hc;
		if (hfchan_profile("poor", &hc)) {
			double peak = 0;
			hfchan_apply(x.data(), (int)x.size(), fs, hc, 7u, &peak);
			// Add noise for 20 dB Es/N0 relative to the faded mean power.
			double p = 0;
			for (const fcmplx &q : x) p += (double)q.re * q.re + (double)q.im * q.im;
			const double sigma = sqrt((p / (double)x.size()) / (2.0 * pow(10.0, 2.0)));
			for (fcmplx &q : x) {
				q.re += (float)(gauss() * sigma);
				q.im += (float)(gauss() * sigma);
			}
			const double f = busy_fraction(x, sense);
			printf("F.1487 Poor, 20 dB Es/N0:  busy %.3f\n", f);
			if (f < 0.90) { printf("  FAIL: too many misses under fading\n"); err++; }
		}
	}

	// --- hysteresis: one coherent block opens the squelch for hold_blocks
	{
		SignalSense s2(cfg);
		std::vector<fcmplx> x;
		std::vector<fcmplx> tone((size_t)block), noise((size_t)(block * 4));
		for (size_t i = 0; i < tone.size(); i++) {
			tone[i].re = (float)cos(0.2 * (double)i);
			tone[i].im = (float)sin(0.2 * (double)i);
		}
		for (size_t i = 0; i < noise.size(); i++) {
			noise[i].re = (float)(gauss() * 0.7);
			noise[i].im = (float)(gauss() * 0.7);
		}
		x = tone;
		x.insert(x.end(), noise.begin(), noise.end());
		s2.push(x.data(), 2 * block);            // one coherent block: must be busy
		const bool open = s2.busy();
		s2.push(noise.data(), (int)noise.size());
		printf("hysteresis:                busy after coherent %d, busy after noise %d\n",
		       (int)open, (int)s2.busy());
		if (!open || s2.busy()) { printf("  FAIL: hysteresis did not open then close\n"); err++; }
	}

	printf("signal sense: %s\n", err ? "FAIL" : "PASS");
	return err ? 1 : 0;
}
