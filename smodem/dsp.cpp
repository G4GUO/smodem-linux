#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"

// Scale a filter's taps so that its DC gain is the requested value.
void set_filter_gain(FLT *filter, FLT gain, int ntaps) {
	FLT sum = 0;
	for (int i = 0; i < ntaps; i++) {
		sum += filter[i];
	}
	gain = gain / sum;
	for (int i = 0; i < ntaps; i++) {
		filter[i] = filter[i] * gain;
	}
}

// Apply a Hamming window to a filter's taps.
void window_filter(FLT *filter, int N) {
	// Build the window
	for (int i = -N / 2, j = 0; i <= N / 2; i++, j++)
	{
		filter[j] = (0.5f*(1.0f + cosf((2.0f*(float)M_PI*i) / N)))*filter[j];
	}
}

// Modified Bessel function of the first kind, for the Kaiser window.
static double bessel_i0(double x)
{
	double s = 1.0, t = 1.0;
	for (int k = 1; k <= 32; k++) {
		t *= (x / (2.0 * k)) * (x / (2.0 * k));
		s += t;
		if (t < 1e-14 * s) break;
	}
	return s;
}

// Apply a Kaiser window with the given beta.
void kaiser_window(FLT *filter, int N, double beta)
{
	if (N < 2) return;
	const double den = bessel_i0(beta);
	for (int i = 0; i < N; i++) {
		double r = 2.0 * i / (N - 1) - 1.0;
		double w = bessel_i0(beta * sqrt(1.0 - r * r)) / den;
		filter[i] = (FLT)(filter[i] * w);
	}
}

// Drop the zero taps of a halfband filter (legacy compact representation).
void compact_hbf(FLT *in, FLT *out, int len) {
	int j = 0;
	for (int i = 0; i < len / 2; i += 2) {
		out[j++] = in[i];
	}
	out[j] = in[len / 2];
}

// Design a root-raised-cosine filter for the given roll-off, length and samples per symbol.
void build_rrc_filter(FLT *filter, FLT rolloff, int ntaps, int samples_per_symbol) {
	double a, b, c, d;
	double B = rolloff + 0.0001;// Rolloff factor .0001 stops infinite filter coefficient with 0.25 rolloff
	double t = -(ntaps - 1) / 2;// First tap
	double Ts = samples_per_symbol;// Samples per symbol
								   // Create the filter
	for (int i = 0; i < (ntaps); i++) {
		a = 2.0 * B / (M_PI*sqrt(Ts));
		b = cos((1.0 + B)*M_PI*t / Ts);
		// Check for infinity in calculation (computers don't have infinite precision)
		if (t == 0)
			c = (1.0 - B)*M_PI / (4 * B);
		else
			c = sin((1.0 - B)*M_PI*t / Ts) / (4.0*B*t / Ts);

		d = (1.0 - (4.0*B*t / Ts)*(4.0*B*t / Ts));
		//filter[i] = (b+c)/(a*d);//beardy
		filter[i] = (float)(a*(b + c) / d);//nasa
		t = t + 1.0;
	}
}

// Design a low-pass filter for the given bandwidth and length.
void build_lpf_filter(FLT *filter, FLT bw, int ntaps) {
	double a;
	double B = bw;// filter bandwidth
	double t = -(ntaps - 1) / 2;// First tap
								// Create the filter
	for (int i = 0; i < ntaps; i++) {
		if (t == 0)
			a = 2.0 * B;
		else
			a = 2.0 * B * sin(M_PI * t * B) / (M_PI * t * B);
		filter[i] = (FLT)a;
		t = t + 1.0;
	}
}
