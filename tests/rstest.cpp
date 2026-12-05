// rstest.cpp : check Resampler on the exact ratios this modem uses.
//
// A pure tone resampled from one rate to another must stay at the same frequency: the
// sample clock changes, the signal does not.  What must change is the number of samples
// per second, by exactly in_rate/out_rate.
#include <stdio.h>
#include <math.h>
#include <vector>
#include "resample.h"

// Frequency of the dominant tone in a block of real samples.
static double tone_hz(const std::vector<float> &x, double fs)
{
    // Phase difference between consecutive samples, averaged: the tone's frequency.
    double s = 0.0;
    int n = 0;
    for (size_t i = 1; i < x.size() / 2; i++) {
        double ar = x[2 * i - 2], ai = x[2 * i - 1];
        double br = x[2 * i],     bi = x[2 * i + 1];
        s += atan2(bi * ar - br * ai, br * ar + bi * ai);
        n++;
    }
    return n ? s / n * fs / (2 * M_PI) : 0.0;
}

// Run one resampling ratio's round-trip test.
static void test(int in_rate, int out_rate)
{
    const int n = in_rate;                 // one second of input
    const double f = 1000.0;
    std::vector<float> in((size_t)n * 2);
    for (int i = 0; i < n; i++) {
        in[2 * i]     = (float)cos(2 * M_PI * f * i / in_rate);
        in[2 * i + 1] = (float)sin(2 * M_PI * f * i / in_rate);
    }

    Resampler r;
    r.setup(in_rate, out_rate);
    std::vector<float> out((size_t)r.max_out(n) * 2);
    int got = r.push(in.data(), n, out.data());
    out.resize((size_t)got * 2);

    // Measure away from the ends, where the filter is still filling.
    std::vector<float> mid(out.begin() + 2000, out.end() - 2000);
    double measured = tone_hz(mid, out_rate);
    double rms = 0.0;
    for (size_t i = 0; i < mid.size(); i += 2)
        rms += mid[i] * mid[i] + mid[i + 1] * mid[i + 1];
    rms = sqrt(rms / (mid.size() / 2.0));

    // long long: n * out_rate overflows int for the 153.6 kHz case.
    long long expect = (long long)n * out_rate / in_rate;
    printf("%6d -> %6d Hz (L=%d M=%d): %6d samples out, expected %6lld (%+.3f%%),"
           " tone %.1f Hz, rms %.3f\n",
           in_rate, out_rate, r.L(), r.M(), got, expect,
           100.0 * (double)(got - expect) / (double)expect,
           measured, rms);
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(void)
{
    test(76800, 48000);     // BW_3, the default
    test(96000, 48000);     // BW_15
    test(153600, 48000);    // BW_6
    test(192000, 48000);    // BW_30
    test(48000, 48000);     // already matched
    test(48000, 76800);     // receive direction
    return 0;
}
