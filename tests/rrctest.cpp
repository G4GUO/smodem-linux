// rrctest.cpp : check that the five-phase RRC is the same filter as the two-phase one.
//
// Changing the filter to make five samples per symbol instead of two is only safe if it
// is the same impulse response sampled more often.  If the phases were ordered wrongly
// the waveform would still occupy a few kilohertz, but it would be a scrambled version
// of the signal the receiver expects, and the mistake would be invisible on a spectrum
// analyser.
//
// So: put one symbol through each filter, resample the two-sample-per-symbol response up
// to five, and compare.  The same filter sampled at two rates must agree sample for
// sample apart from the interpolating filter's own error.
#include <stdio.h>
#include <math.h>
#include <vector>
#include "mdefs.h"
#include "rrc.h"
#include "resample.h"

// The shaped impulse response the test expects, in symbol periods.
static std::vector<fcmplx> impulse_response(int sps, int symbols)
{
    std::vector<fcmplx> out;
    fcmplx o[RRC_SPS_MAX];

    rrc_set_sps(sps);
    rrc_reset();

    for (int n = 0; n < symbols; n++) {
        fcmplx s;
        s.re = (n == symbols / 2) ? 1.0f : 0.0f;   // a single symbol, in the middle
        s.im = 0.0f;
        rrc_push(s, o);
        for (int i = 0; i < sps; i++)
            out.push_back(o[i]);
    }
    return out;
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(void)
{
    const int SYMBOLS = 120;

    std::vector<fcmplx> h2 = impulse_response(2, SYMBOLS);
    std::vector<fcmplx> h5 = impulse_response(5, SYMBOLS);

    // 2 samples per symbol -> 5 samples per symbol is a ratio of 5/2.
    std::vector<float> in((size_t)h2.size() * 2);
    for (size_t i = 0; i < h2.size(); i++) {
        in[2 * i]     = h2[i].re;
        in[2 * i + 1] = h2[i].im;
    }

    Resampler rs;
    rs.setup(2, 5);                     // rates in samples per symbol
    std::vector<float> up((size_t)rs.max_out((int)h2.size()) * 2);
    int got = rs.push(in.data(), (int)h2.size(), up.data());

    // Best lag, then agreement at that lag.
    int    best_lag = 0;
    double best     = -2.0;
    for (int lag = -40; lag <= 40; lag++) {
        double num = 0, den_a = 0, den_b = 0;
        for (int i = 60; i < got - 60; i++) {
            int j = i + lag;
            if (j < 0 || j >= (int)h5.size()) continue;
            double a_re = up[2 * i],     a_im = up[2 * i + 1];
            double b_re = h5[j].re,      b_im = h5[j].im;
            num   += a_re * b_re + a_im * b_im;
            den_a += a_re * a_re + a_im * a_im;
            den_b += b_re * b_re + b_im * b_im;
        }
        double c = num / sqrt(den_a * den_b + 1e-30);
        if (c > best) { best = c; best_lag = lag; }
    }

    // Peak of each response should sit at the same place in symbol time, and the peak
    // amplitudes should agree.
    double p2 = 0, p5 = 0;
    int i2 = 0, i5 = 0;
    for (size_t i = 0; i < h2.size(); i++)
        if (hypot(h2[i].re, h2[i].im) > p2) { p2 = hypot(h2[i].re, h2[i].im); i2 = (int)i; }
    for (size_t i = 0; i < h5.size(); i++)
        if (hypot(h5[i].re, h5[i].im) > p5) { p5 = hypot(h5[i].re, h5[i].im); i5 = (int)i; }

    printf("2 sps: %zu samples, peak %.4f at sample %d (symbol %.2f)\n",
           h2.size(), p2, i2, i2 / 2.0);
    printf("5 sps: %zu samples, peak %.4f at sample %d (symbol %.2f)\n",
           h5.size(), p5, i5, i5 / 5.0);
    printf("correlation of 5 sps against the 2 sps response interpolated: %.5f at lag %d\n",
           best, best_lag);

    int ok = (best > 0.99) && fabs(p5 / p2 - 1.0) < 0.02;
    printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
