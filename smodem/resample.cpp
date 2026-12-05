#include "stdafx.h"
#include "resample.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Greatest common divisor.
static int gcd_int(int a, int b)
{
    while (b) {
        int t = a % b;
        a = b;
        b = t;
    }
    return a;
}

// Construct an identity resampler (1:1) with no history.
Resampler::Resampler()
    : m_L(1), m_M(1), m_K(0), m_N(0), m_in_rate(0), m_out_rate(0),
      m_written(0), m_produced(0)
{
}

// Clear the history ring and the sample counters.
void Resampler::reset()
{
    m_written = 0;
    m_produced = 0;
    for (size_t i = 0; i < m_ring.size(); i++)
        m_ring[i] = 0.0f;
}

// Configure a rational L/M resampler, designing a Kaiser-windowed sinc with the given taps
// per phase.
void Resampler::setup(int in_rate, int out_rate, int taps_per_phase)
{
    m_in_rate  = in_rate;
    m_out_rate = out_rate;

    int g = gcd_int(in_rate, out_rate);
    m_L = out_rate / g;          // interpolation factor
    m_M = in_rate / g;           // decimation factor
    m_K = taps_per_phase;
    m_N = m_L * m_K;

    if (m_N < 1) m_N = 1;
    m_h.assign(m_N, 0.0f);
    m_ring.assign((size_t)(m_K > 1 ? m_K : 1) * 2, 0.0f);
    reset();

    // Cutoff at the lower of the two Nyquist frequencies, in cycles per sample of the
    // upsampled stream, with a little margin for the transition band.
    double fc = 0.5 / (double)(m_L > m_M ? m_L : m_M) * 0.92;
    double c  = (double)(m_N - 1) / 2.0;

    for (int i = 0; i < m_N; i++) {
        double t = (double)i - c;
        double s = (t == 0.0) ? 2.0 * fc
                              : sin(2.0 * M_PI * fc * t) / (M_PI * t);
        // Blackman window: -74 dB sidelobes, enough that the stopband cannot be heard.
        double w = 0.42 - 0.5 * cos(2.0 * M_PI * i / (double)(m_N - 1))
                        + 0.08 * cos(4.0 * M_PI * i / (double)(m_N - 1));
        m_h[i] = (float)(s * w);
    }

    // Normalise each phase to unity DC gain, so neither direction changes the level.
    for (int p = 0; p < m_L; p++) {
        double sum = 0.0;
        for (int j = 0; j < m_K; j++)
            sum += m_h[p + j * m_L];
        if (sum != 0.0) {
            float k = (float)(1.0 / sum);
            for (int j = 0; j < m_K; j++)
                m_h[p + j * m_L] *= k;
        }
    }
}

// Configure the resampler with explicit filter taps instead of designing them.
void Resampler::setup_filter(int in_rate, int out_rate, const float *taps, int ntaps)
{
    m_in_rate  = in_rate;
    m_out_rate = out_rate;

    int g = gcd_int(in_rate, out_rate);
    m_L = out_rate / g;
    m_M = in_rate / g;
    m_K = (ntaps + m_L - 1) / m_L;
    if (m_K < 1) m_K = 1;
    m_N = m_L * m_K;
    m_h.assign((size_t)m_N, 0.0f);
    for (int i = 0; i < ntaps && i < m_N; i++)
        m_h[(size_t)i] = taps[i];
    m_ring.assign((size_t)m_K * 2, 0.0f);
    reset();
}

// Resample n float samples, writing as many outputs as the ratio allows; returns the count.
int Resampler::push(const float *in, int n, float *out)
{
    const int ring = (int)(m_ring.size() / 2);
    int produced = 0;

    for (int i = 0; i < n; i++) {
        int slot = (int)(m_written % ring);
        m_ring[2 * slot]     = in[2 * i];
        m_ring[2 * slot + 1] = in[2 * i + 1];
        m_written++;

        // Emit every output whose input position has now been reached.
        for (;;) {
            long long p = m_produced * (long long)m_M;
            long long k = p / m_L;
            if (k >= m_written)          // needs a sample not yet written
                break;
            if (k < 0) {
                m_produced++;
                continue;
            }
            int phase = (int)(p - k * m_L);

            float acc_re = 0.0f, acc_im = 0.0f;
            for (int j = 0; j < m_K; j++) {
                long long idx = k - j;
                if (idx < 0)
                    break;
                float h = m_h[phase + j * m_L];
                int s = (int)(idx % ring);
                acc_re += h * m_ring[2 * s];
                acc_im += h * m_ring[2 * s + 1];
            }
            out[2 * produced]     = acc_re;
            out[2 * produced + 1] = acc_im;
            produced++;
            m_produced++;
        }
    }
    return produced;
}

// As push(), for interleaved int16 I/Q pairs.
int Resampler::push_int16(const short *in, int n, short *out)
{
    m_fin.resize((size_t)n * 2);
    for (int i = 0; i < 2 * n; i++)
        m_fin[i] = (float)in[i];

    m_fout.resize((size_t)max_out(n) * 2);
    int got = push(m_fin.data(), n, m_fout.data());

    for (int i = 0; i < 2 * got; i++) {
        float v = m_fout[i];
        if (v > 32767.0f)  v = 32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        out[i] = (short)(v >= 0.0f ? v + 0.5f : v - 0.5f);
    }
    return got;
}
