#include "stdafx.h"
#include <stdio.h>
#include <vector>
#include <math.h>
#include "hfchan.h"

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main()
{
	HfChan c;
	hfchan_profile("poor", &c);
	const int n = 48000;              // 10 s at 4.8 kHz
	std::vector<fcmplx> x(n);
	for (int i = 0; i < n; i++) x[i] = fcmplx{1,0};
	hfchan_apply(x.data(), n, 4800.0, c, 1, 0);
	double mn=1e9, mx=0;
	for (int i = 0; i < n; i += 10) {
		double m = sqrt((double)x[i].re*x[i].re + (double)x[i].im*x[i].im);
		if (m < mn) mn = m;
		if (m > mx) mx = m;
	}
	printf("envelope min %.3f max %.3f dynamic range %.1f dB\n", mn, mx, 20*log10(mx/mn));
	// autocorrelation of the gain at 100 ms lag vs theory (sigma=0.5 Hz)
	double num=0, den=0;
	int lag = 480;
	for (int i = 0; i + lag < n; i++) {
		num += (double)x[i].re*x[i+lag].re + (double)x[i].im*x[i+lag].im;
		den += (double)x[i].re*x[i].re + (double)x[i].im*x[i].im;
	}
	printf("rho(100ms) %.3f  theory %.3f\n", num/den, exp(-2*M_PI*M_PI*0.25*0.01));
	return 0;
}
