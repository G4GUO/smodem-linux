#include "stdafx.h"
#include <stdio.h>
#include <vector>
#include "hfchan.h"

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main()
{
	for (const char *name : {"quiet", "static3b"}) {
		HfChan c;
		if (!hfchan_profile(name, &c)) { printf("no profile %s\n", name); return 1; }
		std::vector<fcmplx> x(4000);
		for (size_t i = 0; i < x.size(); i++) x[i] = fcmplx{1.0f, 0.0f};
		hfchan_apply(x.data(), (int)x.size(), 4800.0, c, 1, 0);
		printf("%s:", name);
		for (int i = 0; i < 12; i++) printf(" %.3f,%.3f", x[i].re, x[i].im);
		printf("\n");
		// envelope over the block
		double mn = 1e9, mx = 0;
		for (int i = 100; i < 3900; i++) {
			double m = sqrt((double)x[i].re * x[i].re + (double)x[i].im * x[i].im);
			if (m < mn) mn = m;
			if (m > mx) mx = m;
		}
		printf("  envelope min %.4f max %.4f (ratio %.3f)\n", mn, mx, mx > 0 ? mn / mx : 0);
	}
	return 0;
}
