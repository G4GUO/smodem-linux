// LEGACY -- not on the shipped receive path.
//
// A short magnitude equaliser that inverted the halfband/RRC cascade for the legacy
// equaliser.  Nothing calls it.  See LEGACY.md.
// hb_eq.cpp : equaliser for the transmit+receive halfband cascade.
//
// The cascade's response is measured by simulating the same interpolator and
// decimator the chains use (same compact filter, same polyphase phase
// assignment), not by an idealised model: the centre-tap path has a different
// delay from the even-tap path, and getting that relative delay wrong makes the
// equaliser worse than none.  A short symmetric FIR then inverts the measured
// magnitude over the RRC band.
#include "stdafx.h"
#include <math.h>
#include <string.h>
#include "mdefs.h"
#include "hb_eq.h"

#define HBEQ_HBN 63
#define HBEQ_NF  33
#define HBEQ_LEN 512

static FLT  h_eq[HBEQ_HBN];   // full halfband taps
static FLT  c_eq[(HBEQ_HBN + 1) / 4 + 1];   // compact interpolator taps
static int  hb_ready = 0;

// Build the halfband decimator's coefficient table once.
static void hb_init(void)
{
	if (hb_ready) return;
	build_lpf_filter(h_eq, 0.5f, HBEQ_HBN);
	kaiser_window(h_eq, HBEQ_HBN, 7.0);
	int j = 0;
	for (int i = 0; i < HBEQ_HBN / 2; i += 2) c_eq[j++] = h_eq[i];
	c_eq[j] = h_eq[HBEQ_HBN / 2];
	hb_ready = 1;
}

// One transmit 2x stage: the same polyphase assignment as hbf_sub().
static void tx2(const double *in, int n, double *out, int cap, int &nout)
{
	double mm[HBEQ_HBN / 2 + 1];
	memset(mm, 0, sizeof(mm));
	for (int k = 0; k < n; k++) {
		for (int i = 0; i < HBEQ_HBN / 2; i++) mm[i] = mm[i + 1];
		mm[HBEQ_HBN / 2] = in[k];
		double s = 0;
		const int half = (HBEQ_HBN / 2 + 1) / 2;   // 16
		for (int i = 0; i < half; i++)
			s += c_eq[i] * (mm[i] + mm[HBEQ_HBN / 2 - i]);
		if (nout < cap) out[nout++] = mm[HBEQ_HBN / 4];
		if (nout < cap) out[nout++] = s;
	}
}

// One receive 2x stage: the same full-filter decimation as hbf().
static void rx2(const double *in, int n, double *out, int cap, int &nout)
{
	for (int i = 0; i + HBEQ_HBN <= n; i += 2) {
		double s = in[i + HBEQ_HBN / 2] * h_eq[HBEQ_HBN / 2];
		for (int j = 0; j < HBEQ_HBN; j += 2) s += in[i + j] * h_eq[j];
		if (nout < cap) out[nout++] = s;
	}
}

// Solve a small dense real linear system by Gaussian elimination.
static int solve(double a[][32], double *b, int n)
{
	for (int i = 0; i < n; i++) {
		int p = i;
		for (int r = i + 1; r < n; r++)
			if (fabs(a[r][i]) > fabs(a[p][i])) p = r;
		if (fabs(a[p][i]) < 1e-12) return -1;
		if (p != i) {
			for (int c = 0; c < n; c++) { double t = a[i][c]; a[i][c] = a[p][c]; a[p][c] = t; }
			double t = b[i]; b[i] = b[p]; b[p] = t;
		}
		for (int r = i + 1; r < n; r++) {
			double f = a[r][i] / a[i][i];
			if (f == 0) continue;
			for (int c = i; c < n; c++) a[r][c] -= f * a[i][c];
			b[r] -= f * b[i];
		}
	}
	for (int i = n - 1; i >= 0; i--) {
		double s = b[i];
		for (int c = i + 1; c < n; c++) s -= a[i][c] * b[c];
		b[i] = s / a[i][i];
	}
	return 0;
}

// Design a short magnitude equaliser that inverts the halfband/RRC cascade, for the legacy
// equaliser path.
int hb_equalizer(FLT *e, int max_taps, int sps, int hb, FLT rolloff)
{
	if (max_taps < 3) max_taps = 3;
	if ((max_taps & 1) == 0) max_taps--;
	if (sps < 1 || hb < 0) return 0;
	if (hb == 0) { e[0] = 1; return 1; }

	hb_init();
	const int half = (max_taps - 1) / 2;

	// Impulse through the actual chain: TX 2x hb times, then RX /2 hb times.
	static double a[HBEQ_LEN], b[HBEQ_LEN * 4];
	memset(a, 0, sizeof(a));
	a[HBEQ_LEN / 2] = 1.0;
	double *x = a, *y = b;
	int nx = HBEQ_LEN, ny = 0;
	for (int s = 0; s < hb; s++) {
		ny = 0;
		tx2(x, nx, y, HBEQ_LEN * 4, ny);
		double *t = x; x = y; y = t;
		nx = ny;
	}
	for (int s = 0; s < hb; s++) {
		ny = 0;
		rx2(x, nx, y, HBEQ_LEN * 4, ny);
		double *t = x; x = y; y = t;
		nx = ny;
	}
	// x now holds the base-rate impulse response.  Its phase is linear (the
	// original interpolation and the decimator share the same even-tap filter),
	// so a magnitude inverse over the RRC band is sufficient and stable.
	const int N = max_taps;
	const double fmax = (1.0 + rolloff) / (2.0 * sps);
	static double A[HBEQ_NF][32];
	static double rhs[HBEQ_NF];
	for (int i = 0; i < HBEQ_NF; i++) {
		double f = (double)i / (HBEQ_NF - 1) * fmax;
		double w = 2.0 * M_PI * f;
		double re = 0, im = 0;
		for (int n = 0; n < nx; n++) { re += x[n] * cos(w * n); im -= x[n] * sin(w * n); }
		double mag = sqrt(re * re + im * im);
		if (mag < 1e-9) mag = 1e-9;
		A[i][0] = 1.0;
		for (int k = 1; k <= half; k++) A[i][k] = 2.0 * cos(w * k);
		rhs[i] = 1.0 / mag;
	}

	double Norm[32][32], r[32];
	memset(Norm, 0, sizeof(Norm));
	memset(r, 0, sizeof(r));
	for (int i = 0; i < HBEQ_NF; i++) {
		for (int k = 0; k <= half; k++) {
			r[k] += A[i][k] * rhs[i];
			for (int l = 0; l <= half; l++) Norm[k][l] += A[i][k] * A[i][l];
		}
	}
	if (solve(Norm, r, half + 1) != 0) return 0;
	for (int k = 0; k <= half; k++) {
		e[half + k] = (FLT)r[k];
		e[half - k] = (FLT)r[k];
	}
	double dc = 0;
	for (int i = 0; i < N; i++) dc += e[i];
	if (fabs(dc) > 1e-9)
		for (int i = 0; i < N; i++) e[i] = (FLT)(e[i] / dc);
	return max_taps;
}
