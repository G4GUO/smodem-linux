// resample.h : rational sample-rate conversion by any ratio L/M.
//
// The modem runs at its own sample rate (76.8 kHz at BW_3, 153.6 kHz at BW_6 and so
// on) and the Radioberry runs at one of four fixed rates.  Converting between them
// needs a filter: dropping or repeating samples on its own puts the aliases straight
// into the passband.
//
// The structure is the standard polyphase one.  Output sample n comes from input
// position n*M/L, so with p = n*M, k = p/L and phase = p - k*L:
//
//     y[n] = sum over j of  h[phase + j*L] * x[k - j]
//
// That is one dot product of K taps per output sample, whatever the ratio, and it
// works unchanged for pure decimation (L=1) and pure interpolation (M=1).  The filter
// is a windowed sinc with its cutoff at the lower of the two Nyquist frequencies, and
// each of the L phases is normalised to unity DC gain.
//
// State is kept across calls, so consecutive blocks join seamlessly.
#ifndef RESAMPLE_H
#define RESAMPLE_H

#include <vector>

class Resampler {
public:
    Resampler();

    // in_rate and out_rate in Hz.  K is the filter length per phase: 24 is ample for
    // the ratios here and costs 24 multiply-adds per output sample.
    void setup(int in_rate, int out_rate, int taps_per_phase = 24);

    // Use caller-supplied taps (at the input rate) as the polyphase filter instead
    // of the internal low-pass.  The receive matched RRC uses this so the only
    // filtering between the air and the demodulator is the raised cosine itself,
    // with no extra low-pass to distort the QAM passband.  No per-phase DC
    // normalisation is applied: the taps are the matched root.
    void setup_filter(int in_rate, int out_rate, const float *taps, int ntaps);

    void reset();

    // True when in_rate == out_rate: the caller can then skip the filter entirely.
    bool passthrough() const { return m_L == 1 && m_M == 1; }

    int in_rate()  const { return m_in_rate; }
    int out_rate() const { return m_out_rate; }
    int L() const { return m_L; }
    int M() const { return m_M; }

    // How many output samples the buffer must hold for n input samples.
    int max_out(int n) const { return (n * m_L) / m_M + 2; }

    // Push n interleaved input samples, append the output samples produced to the
    // caller's buffers, and return how many that was (at most max_out(n)).
    int push(const float *in, int n, float *out);

    // Push n int16 interleaved samples and append as int16.
    int push_int16(const short *in, int n, short *out);

private:
    int m_L, m_M, m_K, m_N;
    int m_in_rate, m_out_rate;
    std::vector<float> m_h;      // L*K taps
    std::vector<float> m_ring;   // last K input samples, interleaved
    long long m_written;         // input samples written so far
    long long m_produced;        // output samples produced so far
    // Scratch for push_int16(), members rather than statics: transmit and receive
    // each own a Resampler and they run on different threads.
    std::vector<float> m_fin, m_fout;
};

#endif
