// appd_rx.cpp : synchronise to an Appendix D waveform and decode one block.
//
// Input is the receiver's RRC output at the rate plan's samples per symbol
// (the output of rx_pre_samples).  The processor correlates the known Fixed section to find the
// symbol timing and carrier phase, reads the Count and Waveform ID of the preamble,
// then demodulates every data frame using the mini-probe that precedes it as a
// one-tap channel estimate.  It is deliberately an offline processor: the caller
// collects a burst and hands it over, which keeps synchronisation, demodulation and
// decoding testable without a streaming state machine.
#include "stdafx.h"
#include <stdint.h>
#include <math.h>
#include <vector>
#include "mdefs.h"
#include "tables.h"

extern uint16_t scram_tab[SCRAM_SEQ_N];

void (*appd_llr_hook)(const FLT *llr, int len) = 0;
void (*appd_z_hook)(fcmplx z) = 0;
fcmplx (*appd_oracle_hook)(int frame, int u) = 0;

static int  m_bw, m_wn, m_ilen, m_ck;
static int  m_L, m_K, m_U, m_frames, m_n, m_depth;
static int  m_P;   // configured number of prepended super-frames
static bool m_valid;
static int  m_sps = 2;   // samples per symbol in the supplied stream
// Diagnostic: per-position EVM against the oracle symbols (APPDRX_ERRSTAT).
static double g_evm_s[8];
static long   g_evm_c[8];
// Second-order statistics for an EVM with a best-fit complex gain removed: a constant scale
// or phase offset is not a demodulation impairment, but it dominates the plain EVM and makes
// it useless as a diagnosis.
static double g_evm_zt_re[8], g_evm_zt_im[8], g_evm_tt[8], g_evm_zz[8];

// Where the last decode started and where it ended, in samples of the supplied stream.
// appd_rx_process_ex() reports these so a streaming caller can advance its buffer.
static int g_span_start = 0;
static int g_span_end = 0;
// Where the last search locked, even if the decode then failed: a caller can keep the
// buffer from there and wait for the rest of the block instead of re-searching.
static int g_last_sync = 0;
// The mode the last call read from the preamble, in samples of the supplied stream: one
// interleaver block, and the preamble ahead of it.  A streaming service sizes its window
// from these rather than from its own configuration, so one receiver can take any mode
// the bandwidth carries.  Zero when no preamble was read.
static int g_last_block_samples = 0;
static int g_last_pre_samples = 0;

// Samples one interleaver block of the mode the last call read from the preamble; 0 when
// no preamble could be read.  A streaming caller sizes its window from this rather than from
// its own configuration.
int appd_rx_last_block_samples(void) { return g_last_block_samples; }

// Samples the preamble ahead of that block; 0 when no preamble could be read.
int appd_rx_last_pre_samples(void) { return g_last_pre_samples; }
// How many interleaver blocks one preamble may be followed by.  1 keeps the old
// single-block behaviour; a larger value decodes a continuous multi-block transmission.
static int m_max_blocks = 1;

// Cap how many interleaver blocks are decoded after one preamble.  1 restores the old
// single-block behaviour; the streaming service sets 64 and feeds the decoder what it has.
void appd_rx_set_max_blocks(int n)
{
	m_max_blocks = n;
}

// The demodulator's own timing and carrier state, carried from the block that just
// decoded to the one that follows it in the same burst.  A burst has one preamble, so a
// receiver that re-acquired for every block would have to search again and re-derive this
// state from a preamble that is no longer being received; carrying it continues the block
// chain from exactly where the previous block ended.
struct RxContState {
	bool    armed = false;
	int     bw = 0, wn = 0, ilen = 0, ck = 0;
	float   bestd = 0.0f;           // fractional symbol timing at the buffer's sample 0
	float   w_cfo = 0.0f;           // carrier offset, radians per symbol
	fcmplx  derot = {1.0f, 0.0f};   // carrier phase at the preamble's first symbol
	double  sym_base = 0.0;         // symbols from that preamble to the buffer's sample 0
	int     block_samples = 0;      // one interleaver block of this burst, in samples
};
static RxContState g_cont;

// True when the last successful decode left timing and carrier state for the next block of
// the same burst, so a caller can continue instead of searching for a preamble again.
bool appd_rx_cont_armed(void) { return g_cont.armed; }

// Samples the continuation's next interleaver block occupies; 0 when nothing is armed.
int appd_rx_cont_block_samples(void) { return g_cont.armed ? g_cont.block_samples : 0; }


// Forget the continuation.  The caller must call this whenever it moves its buffer origin,
// because the stored sample positions describe the old one.
void appd_rx_cont_clear(void) { g_cont.armed = false; }

// The receive chain's RRC output is at the rate plan's sps (2 or 5), not a fixed 2.
void appd_rx_set_sps(int sps)
{
	if (sps >= 1 && sps <= 32) m_sps = sps;
}

// Samples per symbol in the stream the demodulator is given.
int appd_rx_get_sps(void) { return m_sps; }

// Complex multiply.
static fcmplx cmul(const fcmplx &a, const fcmplx &b)
{
	fcmplx r;
	r.re = a.re * b.re - a.im * b.im;
	r.im = a.re * b.im + a.im * b.re;
	return r;
}

// Complex conjugate.
static fcmplx cconj(const fcmplx &a)
{
	fcmplx r;
	r.re = a.re;
	r.im = -a.im;
	return r;
}

// Load a profile's constants (preamble length, frame symbols, interleaver block size and
// depth) and mark the demodulator usable.  Call before appd_rx_process().
void appd_rx_init(MConfig cfg)
{
	// A different configuration starts a new stream; the old state's sample positions
	// and profile no longer describe it.
	g_cont.armed = false;
	m_bw = cfg.bw;
	m_P  = cfg.m;
	m_wn = cfg.wn;
	m_ilen = cfg.ilen;
	m_ck = cfg.ck;
	m_L = winpre[m_bw];
	m_K = ksym[m_bw][m_wn];
	m_U = usym[m_bw][m_wn];
	m_frames = iinfo[m_bw][m_wn][m_ilen].n_frames;
	m_n = iinfo[m_bw][m_wn][m_ilen].n_in_bits;
	m_depth = iinfo[m_bw][m_wn][m_ilen].n_bits;
	m_valid = (m_L > 0 && m_n > 0 && m_depth > 0 &&
	           (m_wn == WN_0 || (m_K > 0 && m_U > 0 && m_frames > 0)));
}

// Correlate L received chips with the four Walsh patterns and the PN sequence.
static int channel_dibit(const fcmplx *r, int L, const uint8_t *pn, int pn_start)
{
	int best = 0;
	float bm = -1.0f;
	for (int d = 0; d < 4; d++) {
		float ar = 0, ai = 0;
		for (int i = 0; i < L; i++) {
			int idx = (dibit_walsh[d][i % 4] + pn[(pn_start + i) % 256]) % 8;
			const fcmplx &e = symbol_map_8psk[idx];
			ar += r[i].re * e.re + r[i].im * e.im;
			ai += r[i].im * e.re - r[i].re * e.im;
		}
		float m = ar * ar + ai * ai;
		if (m > bm) { bm = m; best = d; }
	}
	return best;
}

// Cubic Lagrange interpolation at a fractional sample index.  The symbol rate is
// two samples per symbol, so the wanted instant generally falls between samples.
static fcmplx interp(const fcmplx *s, int len, float idx)
{
	// The cubic needs a sample on each side.  Clamp the instant rather than the base
	// index, so a symbol at the very start of the buffer still reads the first sample
	// instead of a position one sample late.
	if (idx < 1.0f) idx = 1.0f;
	int k = (int)floorf(idx);
	float t = idx - (float)k;
	if (k < 1) k = 1;
	if (k + 2 >= len) k = len - 3;
	if (k < 1) return s[0];
	const fcmplx &a = s[k - 1], &b = s[k], &c = s[k + 1], &d = s[k + 2];
	float w0 = -t * (t - 1) * (t - 2) / 6.0f;
	float w1 = (t + 1) * (t - 1) * (t - 2) / 2.0f;
	float w2 = -(t + 1) * t * (t - 2) / 2.0f;
	float w3 = (t + 1) * t * (t - 1) / 6.0f;
	fcmplx r;
	r.re = w0 * a.re + w1 * b.re + w2 * c.re + w3 * d.re;
	r.im = w0 * a.im + w1 * b.im + w2 * c.im + w3 * d.im;
	return r;
}

// Is the burst the continuation describes still at the start of this buffer?  The first
// frame's mini-probe is known, so its correlation answers that with a few hundred samples
// -- long before a whole block has arrived.  True also means "cannot tell yet".
bool appd_rx_cont_present(const fcmplx *s, int len)
{
	if (!g_cont.armed || !s || len <= 0) return true;
	if (g_cont.wn <= WN_0 || g_cont.wn >= 14 || g_cont.ilen < 0 || g_cont.ilen >= 4)
		return false;
	const int K = ksym[m_bw][g_cont.wn];
	if (K <= 0 || len < (K + 4) * m_sps) return true;   // not enough of the block yet
	MConfig cfg{};
	cfg.bw = (Bw)m_bw;
	cfg.wn = (Wn)g_cont.wn;
	cfg.ilen = (Ilen)g_cont.ilen;
	cfg.ck = (Ck)g_cont.ck;
	fcmplx probe[576], aprobe[576];
	if (create_mini_probe(cfg, probe, aprobe) != K) return true;
	const int long_frames = iinfo[m_bw][g_cont.wn][I_L].n_frames;
	const fcmplx *pr = (g_cont.ilen == I_L && long_frames == 1) ? aprobe : probe;
	float best = 0.0f;
	for (float d = g_cont.bestd - 1.5f; d <= g_cont.bestd + 1.5f; d += 0.1f) {
		fcmplx acc = {0, 0};
		float en = 0;
		for (int i = 0; i < K; i++) {
			const double a = -(double)g_cont.w_cfo * (double)i;
			fcmplx r = cmul(interp(s, len, (float)(m_sps * i) + d), g_cont.derot);
			const float c = cosf((float)a), sn = sinf((float)a);
			fcmplx q;
			q.re = r.re * c - r.im * sn;
			q.im = r.re * sn + r.im * c;
			r = q;
			acc.re += r.re * pr[i].re + r.im * pr[i].im;
			acc.im += r.im * pr[i].re - r.re * pr[i].im;
			en += r.re * r.re + r.im * r.im;
		}
		if (en <= 0) continue;
		const float norm = sqrtf(acc.re * acc.re + acc.im * acc.im) / sqrtf(en * (float)K);
		if (norm > best) best = norm;
	}
	if (getenv("APPDRX_DEBUG"))
		fprintf(stderr, "appd_rx: continuation probe norm %.3f (len=%d)\n", best, len);
	return best >= 0.35f;
}

// Index of the nearest point of a constellation map.
static int nearest(const fcmplx &s, const fcmplx *map, int n)
{
	int best = 0;
	float bd = 1e30f;
	for (int i = 0; i < n; i++) {
		float dr = s.re - map[i].re, di = s.im - map[i].im;
		float d = dr * dr + di * di;
		if (d < bd) { bd = d; best = i; }
	}
	return best;
}

// ---- channel estimation and decision-feedback equalisation -----------------

#define EQ_MAX_TAPS 32

// Complex difference.
static fcmplx c_sub(const fcmplx &a, const fcmplx &b)
{
	fcmplx r;
	r.re = a.re - b.re;
	r.im = a.im - b.im;
	return r;
}

// Complex quotient; returns 0 for a zero divisor.
static fcmplx c_div(const fcmplx &a, const fcmplx &b)
{
	float d = b.re * b.re + b.im * b.im;
	fcmplx r;
	if (d <= 0) { r.re = r.im = 0; return r; }
	r.re = (a.re * b.re + a.im * b.im) / d;
	r.im = (a.im * b.re - a.re * b.im) / d;
	return r;
}

// Solve A x = b (n x n, complex) by Gaussian elimination with partial pivoting.
// A and b are destroyed; the solution is returned in b.
static bool c_solve(fcmplx *A, fcmplx *b, int n)
{
	for (int c = 0; c < n; c++) {
		int piv = c;
		float best = -1.0f;
		for (int r = c; r < n; r++) {
			float m = A[r * n + c].re * A[r * n + c].re + A[r * n + c].im * A[r * n + c].im;
			if (m > best) { best = m; piv = r; }
		}
		if (best <= 1e-24f) return false;
		if (piv != c) {
			for (int k = 0; k < n; k++) {
				fcmplx t = A[c * n + k]; A[c * n + k] = A[piv * n + k]; A[piv * n + k] = t;
			}
			fcmplx t = b[c]; b[c] = b[piv]; b[piv] = t;
		}
		const fcmplx d = A[c * n + c];
		for (int r = c + 1; r < n; r++) {
			fcmplx f = c_div(A[r * n + c], d);
			if (f.re == 0 && f.im == 0) continue;
			for (int k = c; k < n; k++)
				A[r * n + k] = c_sub(A[r * n + k], cmul(f, A[c * n + k]));
			b[r] = c_sub(b[r], cmul(f, b[c]));
		}
	}
	for (int r = n - 1; r >= 0; r--) {
		fcmplx s = b[r];
		for (int k = r + 1; k < n; k++) s = c_sub(s, cmul(A[r * n + k], b[k]));
		b[r] = c_div(s, A[r * n + r]);
	}
	return true;
}

// CIR length in symbols for a bandwidth: the 2 ms F.1487 mid-latitude disturbed delay
// spread plus about two symbols for the pulse tail and the channel simulator's
// fractional-delay interpolator.  Longer windows fit noise without capturing more
// channel (measurably worse: 3 kHz L=12 costs about twice the errors of L=8).  The
// Table D-LXV static profiles reach 4.5 ms and need a longer window via APPDRX_EQL.
static int eq_cir_len(int bw)
{
	int L = (int)ceil(0.0020 * sr_off[bw][0] - 1e-9) + 2;
	if (L < 8) L = 8;
	if (L > 20) L = 20;
	return L;
}

// Least-squares CIR estimate from the known mini-probe.  Rows 0..L-2 of the probe
// carry the tail of the previous data block, so only n >= L-1 is used.  sig2 is the
// residual noise variance at the probe samples (same units as the data samples).
static bool eq_est_cir(const fcmplx *y, const fcmplx *p, int K, int L, fcmplx *h, float *sig2)
{
	if (L < 1 || L > EQ_MAX_TAPS || L > K / 2) return false;
	fcmplx G[EQ_MAX_TAPS * EQ_MAX_TAPS], b[EQ_MAX_TAPS];
	for (int i = 0; i < L; i++) {
		b[i].re = b[i].im = 0;
		for (int j = 0; j < L; j++) G[i * L + j].re = G[i * L + j].im = 0;
	}
	int rows = 0;
	for (int n = L - 1; n < K; n++) {
		rows++;
		for (int i = 0; i < L; i++) {
			const fcmplx pi = p[n - i];
			for (int j = 0; j < L; j++) {
				const fcmplx pj = p[n - j];
				G[i * L + j].re += pi.re * pj.re + pi.im * pj.im;
				G[i * L + j].im += pi.re * pj.im - pi.im * pj.re;
			}
			b[i].re += pi.re * y[n].re + pi.im * y[n].im;
			b[i].im += pi.re * y[n].im - pi.im * y[n].re;
		}
	}
	if (rows < L + 2) return false;
	float tr = 0;
	for (int i = 0; i < L; i++) tr += G[i * L + i].re;
	if (tr <= 0) return false;
	for (int i = 0; i < L; i++) G[i * L + i].re += 1e-5f * tr / (float)L;
	if (!c_solve(G, b, L)) return false;
	for (int i = 0; i < L; i++) h[i] = b[i];

	double e = 0;
	int cnt = 0;
	for (int n = L - 1; n < K; n++) {
		fcmplx acc = {0, 0};
		for (int l = 0; l < L; l++) {
			acc.re += h[l].re * p[n - l].re - h[l].im * p[n - l].im;
			acc.im += h[l].re * p[n - l].im + h[l].im * p[n - l].re;
		}
		float dr = y[n].re - acc.re, di = y[n].im - acc.im;
		e += (double)dr * dr + (double)di * di;
		cnt++;
	}
	*sig2 = cnt > L ? (float)(e / (cnt - L)) : 0.0f;
	return true;
}

// Zero the CIR taps that sit below the estimation noise floor: they are noise, and
// inverting them only amplifies noise.  rows is the number of probe samples the
// estimate used.
static void eq_threshold_cir(fcmplx *h, int L, float sig2, int rows, float thr)
{
	if (thr <= 0 || rows <= 0) return;
	float nh = sqrtf(sig2 / (float)rows);
	for (int l = 0; l < L; l++) {
		float m = sqrtf(h[l].re * h[l].re + h[l].im * h[l].im);
		if (m < thr * nh) { h[l].re = 0; h[l].im = 0; }
	}
}

// DFE coefficients from the estimated CIR: a finite-length MMSE feedforward filter
// followed by an exact post-cursor canceller.
//   z[u] = sum_j conj(w[j]) r[u-j] - sum_k conj(bb[k]) d[u-1-k]
// The feedforward is the MMSE linear equaliser for the current symbol; the feedback
// taps are the post-cursor taps of the w*h cascade, so the cancellation is exact for
// the estimated channel.  This is numerically well conditioned (R_rr + sig2 I), unlike
// the joint MMSE-DFE normal equations, which are ill conditioned when the CIR has
// near-zero taps.
static void eq_dfe_design(const fcmplx *h, int L, float sig2, int Nf, int Nb,
                          fcmplx *w, fcmplx *bb)
{
	fcmplx A[EQ_MAX_TAPS * EQ_MAX_TAPS], rhs[EQ_MAX_TAPS];
	for (int j = 0; j < Nf; j++) {
		for (int j2 = 0; j2 < Nf; j2++) {
			fcmplx a = {0, 0};
			int m = j - j2;
			for (int l = 0; l < L; l++) {
				int k = l - m;
				if (k < 0 || k >= L) continue;
				a.re += h[l].re * h[k].re + h[l].im * h[k].im;
				a.im += h[l].im * h[k].re - h[l].re * h[k].im;
			}
			A[j * Nf + j2] = a;
		}
		A[j * Nf + j].re += sig2;
	}
	float tr = 0;
	for (int j = 0; j < Nf; j++) tr += A[j * Nf + j].re;
	if (tr <= 0) {
		for (int j = 0; j < Nf; j++) { w[j].re = w[j].im = 0; }
		w[0].re = 1.0f;
		for (int k = 0; k < Nb; k++) bb[k].re = bb[k].im = 0;
		return;
	}
	for (int j = 0; j < Nf; j++) A[j * Nf + j].re += 1e-6f * tr / (float)Nf;
	for (int j = 0; j < Nf; j++) rhs[j].re = rhs[j].im = 0;
	rhs[0] = h[0];
	if (!c_solve(A, rhs, Nf)) {
		for (int j = 0; j < Nf; j++) { w[j].re = w[j].im = 0; }
		w[0].re = 1.0f;
		for (int k = 0; k < Nb; k++) bb[k].re = bb[k].im = 0;
		return;
	}
	for (int j = 0; j < Nf; j++) w[j] = rhs[j];

	// Normalise the cascade so the wanted symbol arrives with unit gain and zero
	// phase; the slicer needs the unbiased scale, not the MSE-optimal one.
	{
		fcmplx c0 = {0, 0};
		c0.re = w[0].re * h[0].re + w[0].im * h[0].im;
		c0.im = w[0].re * h[0].im - w[0].im * h[0].re;
		float m2 = c0.re * c0.re + c0.im * c0.im;
		if (m2 > 1e-20f) {
			fcmplx inv;
			inv.re = c0.re / m2;
			inv.im = -c0.im / m2;
			for (int j = 0; j < Nf; j++)
				w[j] = cmul(w[j], inv);
		}
	}

	// Post-cursor taps of the w*h cascade: c[m] = sum_j conj(w[j]) h[m-j].
	for (int k = 0; k < Nb; k++) {
		int m = 1 + k;
		fcmplx c = {0, 0};
		for (int j = 0; j < Nf; j++) {
			int idx = m - j;
			if (idx < 0 || idx >= L) continue;
			c.re += w[j].re * h[idx].re + w[j].im * h[idx].im;
			c.im += w[j].re * h[idx].im - w[j].im * h[idx].re;
		}
		bb[k] = c;
	}
}

// Banded Hermitian LDL^H solve of a normal-equation system assembled by the block
// solvers: G[i*L + d] is the lower-band entry G[i][i-d] (d = 0..L-1) and b the
// right-hand side.  The solution is returned in b.
static bool eq_banded_solve(std::vector<fcmplx> &G, std::vector<fcmplx> &Lm,
                            std::vector<double> &D, std::vector<fcmplx> &b,
                            int N, int L)
{
	for (int j = 0; j < N; j++) {
		double d = G[(size_t)j * L].re;
		for (int k = (j - L + 1 > 0 ? j - L + 1 : 0); k < j; k++) {
			fcmplx ljk = Lm[(size_t)j * L + (j - k)];
			d -= D[(size_t)k] * ((double)ljk.re * ljk.re + (double)ljk.im * ljk.im);
		}
		if (d <= 1e-12) return false;
		D[(size_t)j] = d;
		for (int i = j + 1; i < N && i - j < L; i++) {
			fcmplx a = G[(size_t)i * L + (i - j)];
			for (int k = (i - L + 1 > 0 ? i - L + 1 : 0); k < j; k++) {
				fcmplx lik = Lm[(size_t)i * L + (i - k)];
				fcmplx ljk = Lm[(size_t)j * L + (j - k)];
				fcmplx t;
				t.re = lik.re * ljk.re + lik.im * ljk.im;
				t.im = lik.im * ljk.re - lik.re * ljk.im;
				a.re -= (float)(D[(size_t)k] * t.re);
				a.im -= (float)(D[(size_t)k] * t.im);
			}
			a.re /= (float)d;
			a.im /= (float)d;
			Lm[(size_t)i * L + (i - j)] = a;
		}
	}
	// L u = b, then v = D^-1 u (the division must not feed the forward pass)
	for (int i = 0; i < N; i++) {
		fcmplx a = b[(size_t)i];
		for (int k = (i - L + 1 > 0 ? i - L + 1 : 0); k < i; k++) {
			fcmplx lik = Lm[(size_t)i * L + (i - k)];
			a.re -= lik.re * b[(size_t)k].re - lik.im * b[(size_t)k].im;
			a.im -= lik.re * b[(size_t)k].im + lik.im * b[(size_t)k].re;
		}
		b[(size_t)i] = a;
	}
	for (int i = 0; i < N; i++) {
		b[(size_t)i].re /= (float)D[(size_t)i];
		b[(size_t)i].im /= (float)D[(size_t)i];
	}
	// L^H s = u
	for (int i = N - 1; i >= 0; i--) {
		fcmplx a = b[(size_t)i];
		for (int k = i + 1; k < N && k - i < L; k++) {
			fcmplx lki = Lm[(size_t)k * L + (k - i)];
			a.re -= lki.re * b[(size_t)k].re + lki.im * b[(size_t)k].im;
			a.im -= lki.re * b[(size_t)k].im - lki.im * b[(size_t)k].re;
		}
		b[(size_t)i] = a;
	}
	return true;
}

// Diagonal of A^{-1} for the banded Hermitian matrix whose LDL^H factor
// eq_banded_solve produced.  Lm holds the unit-lower band (L[k][j] at k*L + k-j) and D
// the diagonal.  Takahashi's recurrence walks the columns from the right and needs only
// the band of the inverse, so this is O(N L^2).
static void eq_banded_inv_diag(const std::vector<fcmplx> &Lm, const std::vector<double> &D,
                               int N, int L, std::vector<double> &diag)
{
	// scol[i*L + d] = S[i][i-d], the lower band of column i.
	std::vector<double> sr((size_t)N * L, 0.0), si((size_t)N * L, 0.0);
	diag.assign((size_t)N, 0.0);
	for (int i = N - 1; i >= 0; i--) {
		double v = 1.0 / D[(size_t)i];
		for (int k = i + 1; k < N && k - i < L; k++) {
			const fcmplx &l = Lm[(size_t)k * L + (k - i)];
			const double qr = sr[(size_t)k * L + (k - i)];
			const double qi = si[(size_t)k * L + (k - i)];
			// Re(conj(L[k][i]) * conj(S[k][i])); S[k][i] = scol[k][k-i].
			v -= (double)l.re * qr - (double)l.im * qi;
		}
		sr[(size_t)i * L] = v;
		si[(size_t)i * L] = 0.0;
		diag[(size_t)i] = v;
		for (int j = i - 1; j >= 0 && i - j < L; j--) {
			double tr = 0.0, ti = 0.0;
			for (int k = j + 1; k < N && k - j < L; k++) {
				const fcmplx &l = Lm[(size_t)k * L + (k - j)];
				double qr, qi;
				if (k == i) { qr = sr[(size_t)i * L]; qi = si[(size_t)i * L]; }
				else if (k < i) { qr = sr[(size_t)i * L + (i - k)]; qi = si[(size_t)i * L + (i - k)]; }
				else { qr = sr[(size_t)k * L + (k - i)]; qi = -si[(size_t)k * L + (k - i)]; }
				tr += (double)l.re * qr + (double)l.im * qi;
				ti += (double)l.re * qi - (double)l.im * qr;
			}
			sr[(size_t)i * L + (i - j)] = -tr;
			si[(size_t)i * L + (i - j)] = -ti;
		}
	}
}

// Block least-squares solve of the data symbols from the estimated CIR.
//
//   min_s || H s - y ||^2 + sigma2 || s ||^2 ,  H[m][j] = h[m-j]
//
// y holds the received samples of the block (plus up to L-1 samples of the next
// known probe, if the caller supplies them); the contributions of the preceding and
// following known probes must already be subtracted.  The normal matrix is Hermitian
// banded (bandwidth L-1), so this is the QR-equivalent Cholesky solve of the augmented
// system in O(N L^2), without decision feedback and without error propagation.
bool appd_eq_block_solve(const fcmplx *y, int M, const fcmplx *h, int L, float sigma2,
                           fcmplx *s, int N, const fcmplx *prior = 0, float lambda = 0.0f,
                           const float *lam_i = 0, double *var = 0)
{
	if (N <= 0 || L <= 0 || L > EQ_MAX_TAPS || M < N) return false;
	double hn = 0;
	for (int l = 0; l < L; l++) hn += (double)h[l].re * h[l].re + (double)h[l].im * h[l].im;
	if (hn <= 0) return false;
	hn = sqrt(hn);

	// G[i][d] = sum_a conj(h[a]) h[a+d], a = 0..min(L-1-d, M-1-i): the count shrinks
	// for the last rows when the observation is shorter than N+L-1.
	std::vector<fcmplx> G((size_t)N * L, fcmplx{0, 0});
	std::vector<fcmplx> Lm((size_t)N * L, fcmplx{0, 0});
	std::vector<double> D((size_t)N, 0.0);
	std::vector<fcmplx> b((size_t)N);

	for (int i = 0; i < N; i++) {
		int amax = M - 1 - i;
		if (amax > L - 1) amax = L - 1;
		for (int d = 0; d <= (i < L - 1 ? i : L - 1); d++) {
			fcmplx a = {0, 0};
			for (int k = 0; k <= amax - d && k + d < L; k++) {
				a.re += ((double)h[k].re * h[k + d].re + (double)h[k].im * h[k + d].im);
				a.im += ((double)h[k].re * h[k + d].im - (double)h[k].im * h[k + d].re);
			}
			G[(size_t)i * L + d] = a;
		}
		for (int l = 0; l < L && i + l < M; l++) {
			b[(size_t)i].re += h[l].re * y[i + l].re + h[l].im * y[i + l].im;
			b[(size_t)i].im += h[l].re * y[i + l].im - h[l].im * y[i + l].re;
		}
		if (prior) {
			const float l = lam_i ? lam_i[i] : lambda;
			if (l > 0) {
				b[(size_t)i].re += l * prior[i].re;
				b[(size_t)i].im += l * prior[i].im;
			}
		}
	}
	// Normalise so the matrix entries are O(1); the solution is unchanged.
	{
		const float inv = (float)(1.0 / (hn * hn));
		for (int i = 0; i < N; i++) {
			for (int d = 0; d < L; d++) {
				G[(size_t)i * L + d].re *= inv;
				G[(size_t)i * L + d].im *= inv;
			}
			G[(size_t)i * L].re += (sigma2 + (prior ? (lam_i ? lam_i[i] : lambda) : 0.0f)) * inv;
			b[(size_t)i].re *= inv;
			b[(size_t)i].im *= inv;
		}
	}

	if (!eq_banded_solve(G, Lm, D, b, N, L)) return false;
	for (int i = 0; i < N; i++) s[i] = b[(size_t)i];
	if (var) {
		std::vector<double> dg;
		eq_banded_inv_diag(Lm, D, N, L, dg);
		for (int i = 0; i < N; i++) var[i] = dg[(size_t)i] * sigma2 / (hn * hn);
	}
	return true;
}

// Block least-squares solve for a channel that changes across the block.
//
// hm is row-major M x L: row m is the CIR seen by received sample m, so the model is
//   y[m] = sum_l hm[m][l] s[m-l].
// The normal matrix is still Hermitian and banded (bandwidth L-1) but no longer
// Toeplitz: the entry at row i, offset d is the sum of conj(hm[m][m-i]) hm[m][m-i-d]
// over the samples m that see both symbols.
bool appd_eq_block_solve_tv(const fcmplx *y, int M, const fcmplx *hm, int L, float sigma2,
                            fcmplx *s, int N, const fcmplx *prior = 0, float lambda = 0.0f,
                            const float *lam_i = 0, double *var = 0)
{
	if (N <= 0 || L <= 0 || L > EQ_MAX_TAPS || M < N) return false;
	double en = 0;
	for (int m = 0; m < M; m++)
		for (int l = 0; l < L; l++) {
			const fcmplx &c = hm[(size_t)m * L + l];
			en += (double)c.re * c.re + (double)c.im * c.im;
		}
	en /= (double)M;
	if (en <= 0) return false;

	std::vector<fcmplx> G((size_t)N * L, fcmplx{0, 0});
	std::vector<fcmplx> Lm((size_t)N * L, fcmplx{0, 0});
	std::vector<double> D((size_t)N, 0.0);
	std::vector<fcmplx> b((size_t)N);

	for (int i = 0; i < N; i++) {
		int amax = M - 1 - i;
		if (amax > L - 1) amax = L - 1;
		for (int d = 0; d <= (i < L - 1 ? i : L - 1); d++) {
			fcmplx a = {0, 0};
			for (int k = 0; k <= amax - d; k++) {
				const fcmplx &p = hm[(size_t)(i + k) * L + k];
				const fcmplx &q = hm[(size_t)(i + k) * L + k + d];
				a.re += p.re * q.re + p.im * q.im;
				a.im += p.re * q.im - p.im * q.re;
			}
			G[(size_t)i * L + d] = a;
		}
		for (int a = 0; a < L && i + a < M; a++) {
			const fcmplx &p = hm[(size_t)(i + a) * L + a];
			b[(size_t)i].re += p.re * y[i + a].re + p.im * y[i + a].im;
			b[(size_t)i].im += p.re * y[i + a].im - p.im * y[i + a].re;
		}
		if (prior) {
			const float l = lam_i ? lam_i[i] : lambda;
			if (l > 0) {
				b[(size_t)i].re += l * prior[i].re;
				b[(size_t)i].im += l * prior[i].im;
			}
		}
	}
	const float inv = (float)(1.0 / en);
	for (int i = 0; i < N; i++) {
		for (int d = 0; d < L; d++) {
			G[(size_t)i * L + d].re *= inv;
			G[(size_t)i * L + d].im *= inv;
		}
		G[(size_t)i * L].re += (sigma2 + (prior ? (lam_i ? lam_i[i] : lambda) : 0.0f)) * inv;
		b[(size_t)i].re *= inv;
		b[(size_t)i].im *= inv;
	}
	if (!eq_banded_solve(G, Lm, D, b, N, L)) return false;
	for (int i = 0; i < N; i++) s[i] = b[(size_t)i];
	if (var) {
		std::vector<double> dg;
		eq_banded_inv_diag(Lm, D, N, L, dg);
		for (int i = 0; i < N; i++) var[i] = dg[(size_t)i] * sigma2 / en;
	}
	return true;
}

// Diagnostic: fit the known mini-probe with a channel model at `per_symbol` samples per
// symbol (1 = the receiver's current T-spaced model, 2 = T/2) and return the residual as a
// fraction of the local signal amplitude.  This is the model error that sets the EVM floor;
// comparing the two shows whether fractional spacing removes it.
static double probe_model_residual(const fcmplx *s, int len, int bestp, int bestph,
                                   float bestd, int sym, int K, const fcmplx *pr,
                                   int per_symbol, int taps)
{
	const int step = m_sps / per_symbol;
	const int rows = per_symbol * K;
	if (step <= 0 || taps <= 0 || taps > EQ_MAX_TAPS * 2 || rows < taps + 4) return -1.0;
	// The first `taps` observations carry the tail of the previous data block, which is
	// unknown; the receiver's own estimator starts at the same place.
	const int j0 = taps - 1;
	std::vector<fcmplx> y((size_t)rows);
	std::vector<fcmplx> G((size_t)taps * taps, fcmplx{0, 0});
	std::vector<fcmplx> b((size_t)taps, fcmplx{0, 0});
	double sig = 0;
	for (int j = 0; j < rows; j++) {
		const int half = (j % per_symbol) * step;
		y[(size_t)j] = interp(s, len,
			(float)(bestp + m_sps * (sym + j / per_symbol) + bestph + half) + bestd);
		if (j >= j0)
			sig += (double)y[(size_t)j].re * y[(size_t)j].re +
			       (double)y[(size_t)j].im * y[(size_t)j].im;
	}
	int used = 0;
	for (int j = j0; j < rows; j++) {
		used++;
		for (int m = j % per_symbol; m < taps; m += per_symbol) {
			const int k = (j - m) / per_symbol;
			if (k < 0 || k >= K) continue;
			const fcmplx &u = pr[k];
			for (int n = j % per_symbol; n < taps; n += per_symbol) {
				const int k2 = (j - n) / per_symbol;
				if (k2 < 0 || k2 >= K) continue;
				const fcmplx &v = pr[k2];
				G[(size_t)m * taps + n].re += u.re * v.re + u.im * v.im;
				G[(size_t)m * taps + n].im += u.re * v.im - u.im * v.re;
			}
			b[(size_t)m].re += u.re * y[(size_t)j].re + u.im * y[(size_t)j].im;
			b[(size_t)m].im += u.re * y[(size_t)j].im - u.im * y[(size_t)j].re;
		}
	}
	float tr = 0;
	for (int m = 0; m < taps; m++) tr += G[(size_t)m * taps + m].re;
	if (tr <= 0) return -1.0;
	for (int m = 0; m < taps; m++) G[(size_t)m * taps + m].re += 1e-6f * tr / (float)taps;
	if (!c_solve(G.data(), b.data(), taps)) return -1.0;
	double e = 0;
	for (int j = j0; j < rows; j++) {
		fcmplx acc = {0, 0};
		for (int m = j % per_symbol; m < taps; m += per_symbol) {
			const int k = (j - m) / per_symbol;
			if (k < 0 || k >= K) continue;
			acc.re += b[(size_t)m].re * pr[k].re - b[(size_t)m].im * pr[k].im;
			acc.im += b[(size_t)m].re * pr[k].im + b[(size_t)m].im * pr[k].re;
		}
		const double dr = y[(size_t)j].re - acc.re, di = y[(size_t)j].im - acc.im;
		e += dr * dr + di * di;
	}
	const int dof = used - taps;
	if (dof <= 0 || sig <= 0) return -1.0;
	return sqrt((e / (double)dof) / sig);
}

// Pick the CIR length for this probe.  A window shorter than the channel's delay spread
// cannot fit it at all (a 4.5 ms path at 2400 Bd is 10.8 symbols); one much longer than the
// spread fits noise and costs decode margin.  The probe residual is the evidence, so take the
// smallest length whose residual is within `slack` of the best one.  APPDRX_EQL still forces
// a length when set.
static bool estimate_cir_adaptive(const fcmplx *yp, const fcmplx *pr, int K, int &Lout,
                                  fcmplx *eh, float *sig2)
{
	if (getenv("APPDRX_EQL")) return eq_est_cir(yp, pr, K, Lout, eh, sig2);
	static const int cand[] = { 6, 8, 10, 12, 13, 14, 15 };
	int bestL = 0;
	double best = 0;
	for (int c = 0; c < (int)(sizeof(cand) / sizeof(cand[0])); c++) {
		const int L = cand[c];
		if (L > K / 2 || L > EQ_MAX_TAPS) continue;
		fcmplx h[EQ_MAX_TAPS];
		float s2 = 0;
		if (!eq_est_cir(yp, pr, K, L, h, &s2)) continue;
		if (bestL == 0 || s2 < best) { best = s2; bestL = L; }
	}
	if (bestL == 0) return false;
	// Smallest window that is nearly as good as the best one.
	int choosed = bestL;
	double best_ok = best * 1.10;
	for (int c = 0; c < (int)(sizeof(cand) / sizeof(cand[0])); c++) {
		const int L = cand[c];
		if (L > K / 2 || L > EQ_MAX_TAPS) continue;
		fcmplx h[EQ_MAX_TAPS];
		float s2 = 0;
		if (!eq_est_cir(yp, pr, K, L, h, &s2)) continue;
		if (s2 <= best_ok) { choosed = L; break; }
	}
	Lout = choosed;
	return eq_est_cir(yp, pr, K, choosed, eh, sig2);
}

// Nearest transmitted constellation point for a mode, including the scrambler
// offset, so the decision can be fed back through the equaliser.
static fcmplx eq_decide(const fcmplx &z, int wn, int pn)
{
	const int nbits = symsz[wn];
	const int points = 1 << nbits;
	if (mode[wn] == M_16QAM || mode[wn] == M_32QAM ||
	    mode[wn] == M_64QAM || mode[wn] == M_256QAM) {
		const fcmplx *map = symbol_map_16qam;
		switch (mode[wn]) {
		case M_32QAM:  map = symbol_map_32qam;  break;
		case M_64QAM:  map = symbol_map_64qam;  break;
		case M_256QAM: map = symbol_map_256qam; break;
		default: break;
		}
		return map[nearest(z, map, points)];
	}
	const uint8_t *tab = trans_8psk;
	if (mode[wn] == M_BPSK) tab = trans_bpsk;
	else if (mode[wn] == M_QPSK) tab = trans_qpsk;
	fcmplx best = symbol_map_8psk[(tab[0] + pn) & 7];
	float bd = 1e30f;
	for (int v = 0; v < points; v++) {
		const fcmplx &e = symbol_map_8psk[(tab[v] + pn) & 7];
		float dr = z.re - e.re, di = z.im - e.im;
		float d = dr * dr + di * di;
		if (d < bd) { bd = d; best = e; }
	}
	return best;
}

// Soft demodulation of one received symbol.  For PSK the valid transmitted
// points are the transcoded symbol numbers plus the scrambling offset; for QAM
// they are the constellation points whose scrambled index XORs back to the data
// value.  The LLR for a bit is the difference of the minimum squared distances of
// the points carrying 0 and 1, which is the max-log soft value the Viterbi
// decoder wants.  Choosing among the *valid* points also handles the case where
// the nearest 8PSK point is not a point the mode can transmit.
static void demod_soft(const fcmplx &z, int wn, int pn, std::vector<FLT> &llr)
{
	const int nbits = symsz[wn];
	const int points = 1 << nbits;
	FLT d0[8], d1[8];
	for (int j = 0; j < nbits; j++) { d0[j] = 1e30f; d1[j] = 1e30f; }

	const bool qam = (mode[wn] == M_16QAM || mode[wn] == M_32QAM ||
	                  mode[wn] == M_64QAM || mode[wn] == M_256QAM);

	if (qam) {
		const fcmplx *map = symbol_map_16qam;
		switch (mode[wn]) {
		case M_32QAM:  map = symbol_map_32qam;  break;
		case M_64QAM:  map = symbol_map_64qam;  break;
		case M_256QAM: map = symbol_map_256qam; break;
		default: break;
		}
		for (int v = 0; v < points; v++) {
			FLT dr = z.re - map[v].re, di = z.im - map[v].im;
			FLT d = dr * dr + di * di;
			int data = v ^ pn;
			for (int j = 0; j < nbits; j++)
				if ((data >> (nbits - 1 - j)) & 1) { if (d < d1[j]) d1[j] = d; }
				else { if (d < d0[j]) d0[j] = d; }
		}
	} else {
		const uint8_t *tab = trans_8psk;
		if (mode[wn] == M_BPSK) tab = trans_bpsk;
		else if (mode[wn] == M_QPSK) tab = trans_qpsk;
		for (int v = 0; v < points; v++) {
			int idx = (tab[v] + pn) & 7;
			FLT dr = z.re - symbol_map_8psk[idx].re, di = z.im - symbol_map_8psk[idx].im;
			FLT d = dr * dr + di * di;
			for (int j = 0; j < nbits; j++)
				if ((v >> (nbits - 1 - j)) & 1) { if (d < d1[j]) d1[j] = d; }
				else { if (d < d0[j]) d0[j] = d; }
		}
	}

	for (int j = 0; j < nbits; j++)
		llr.push_back(d0[j] - d1[j]);
}
// Decode the whole single-super-frame preamble as one coherent matched filter.  The Fixed
// section is known, the Count is one of 32 codewords and the WID one of the format codewords
// the standard defines, each with its parity.  Correlating every section and summing before
// the decision uses all ten blocks at one carrier phase (25 dB of gain at 3 kHz) instead of
// deciding each 32-symbol block on its own (15 dB).  That is what recovers the low-rate
// waveforms at the in-band SNRs their requirements sit at.
static bool ml_read_preamble_joint(const fcmplx *sym, int nsym, MConfig &cfg, int &count)
{
	const int L = m_L;
	if (nsym < 10 * L) return false;
	// sym_at() has already removed the carrier offset it estimated, so the samples arrive
	// deramped; applying the estimate again here would double it and cancel the 320-symbol sum.

	// Per-block, per-di-bit coherent correlation over that section's L symbols.
	fcmplx corr[9][4];
	for (int k = 0; k < 9; k++) {
		const uint8_t *pn = (k < 4) ? cntPN : widPN;
		const int pn0 = (k < 4 ? k : k - 4) * L;
		for (int d = 0; d < 4; d++) {
			fcmplx a = {0, 0};
			for (int i = 0; i < L; i++) {
				const int e = (dibit_walsh[d][i % 4] + pn[(pn0 + i) % 256]) % 8;
				const fcmplx &s = symbol_map_8psk[e];
				const fcmplx &r = sym[L + k * L + i];
				a.re += r.re * s.re + r.im * s.im;
				a.im += r.im * s.re - r.re * s.im;
			}
			corr[k][d] = a;
		}
	}
	// The known Fixed section.
	fcmplx A = {0, 0};
	for (int i = 0; i < L; i++) {
		const int e = (dibit_walsh[3][i % 4] + fixedPN[i % 256]) % 8;
		const fcmplx &s = symbol_map_8psk[e];
		A.re += sym[i].re * s.re + sym[i].im * s.im;
		A.im += sym[i].im * s.re - sym[i].re * s.im;
	}

	// Count codewords: 32 counts, five information bits and three parity bits (Table D-XIX).
	fcmplx B[32];
	for (int c = 0; c < 32; c++) {
		uint8_t b[8], w[4];
		b[0] = c & 1; b[1] = (c >> 1) & 1; b[2] = (c >> 2) & 1;
		b[3] = (c >> 3) & 1; b[4] = (c >> 4) & 1;
		b[5] = b[0] ^ b[1] ^ b[2];
		b[6] = b[2] ^ b[3] ^ b[4];
		b[7] = b[1] ^ b[2] ^ b[3];
		w[3] = (uint8_t)((b[7] << 1) | b[6]);
		w[2] = (uint8_t)((b[5] << 1) | b[4]);
		w[1] = (uint8_t)((b[3] << 1) | b[2]);
		w[0] = (uint8_t)((b[1] << 1) | b[0]);
		fcmplx acc = {0, 0};
		for (int k = 0; k < 4; k++) { acc.re += corr[k][w[k]].re; acc.im += corr[k][w[k]].im; }
		B[c] = acc;
	}

	// Format codewords: every combination this bandwidth defines (Table D-XV..D-XVII).
	// Start from the caller's config so fields this section does not carry are preserved.
	float bestm = -1.0f;
	MConfig bc = cfg;
	int bcount = 0;
	for (int wn = 0; wn < 14; wn++) {
		for (int il = 0; il < 4; il++) {
			if (iinfo[m_bw][wn][il].n_bits <= 0) continue;
			if (wn == WN_0 && il == I_US) continue;
			for (int ck = 0; ck < 2; ck++) {
				uint8_t d[10], w[5];
				d[9] = wmap[wn][0] >> 1; d[8] = wmap[wn][0] & 1;
				d[7] = wmap[wn][1] >> 1; d[6] = wmap[wn][1] & 1;
				d[5] = imap[il] >> 1; d[4] = imap[il] & 1;
				d[3] = kmap[ck];
				d[2] = d[9] ^ d[8] ^ d[7];
				d[1] = d[7] ^ d[6] ^ d[5];
				d[0] = d[5] ^ d[4] ^ d[3];
				w[0] = (uint8_t)((d[9] << 1) | d[8]);
				w[1] = (uint8_t)((d[7] << 1) | d[6]);
				w[2] = (uint8_t)((d[5] << 1) | d[4]);
				w[3] = (uint8_t)((d[3] << 1) | d[2]);
				w[4] = (uint8_t)((d[1] << 1) | d[0]);
				fcmplx C = {0, 0};
				for (int k = 0; k < 5; k++) {
					C.re += corr[4 + k][w[k]].re;
					C.im += corr[4 + k][w[k]].im;
				}
				for (int c = 0; c < 32; c++) {
					const float tr = A.re + B[c].re + C.re;
					const float ti = A.im + B[c].im + C.im;
					const float m = tr * tr + ti * ti;
					if (m > bestm) {
						bestm = m;
						bc.wn = (Wn)wn; bc.ilen = (Ilen)il; bc.ck = (Ck)ck;
						bcount = c;
					}
				}
			}
		}
	}
	if (bestm < 0) return false;
	// Confidence: the preamble's own energy sets the scale, so this is the normalised
	// correlation over all ten blocks -- a cosine between the received preamble and the
	// predicted one.  Noise alone reaches about 0.25 with this many candidates (the
	// maximum of 3,584 random correlations over 320 symbols); a real burst at the
	// low-rate requirements is above 0.4.
	double etot = 0;
	for (int i = 0; i < 10 * L; i++)
		etot += (double)sym[i].re * sym[i].re + (double)sym[i].im * sym[i].im;
	const double norm = etot > 0 ? sqrt((double)bestm / (etot * (double)(10 * L))) : 0.0;
	if (norm < 0.30) {
		if (getenv("APPDRX_DEBUG"))
			fprintf(stderr, "appd_rx: joint preamble rejected (norm %.2f)\n", norm);
		return false;
	}
	cfg = bc;
	cfg.bw = (Bw)m_bw;
	count = bcount;
	if (getenv("APPDRX_DEBUG"))
		fprintf(stderr, "appd_rx: joint preamble count=%d wn=%d ilen=%d ck=%d norm=%.2f\n",
		        bcount, cfg.wn, cfg.ilen, cfg.ck, norm);
	return true;
}

// Decode the single-super-frame preamble by detecting its blocks *through* the channel
// instead of slicing each symbol.  The Fixed section is the same di-bit-3 PN sequence for
// every format, so it gives a channel estimate even before the mode is known; the Count and
// WID blocks are then chosen from their four possible PN-scrambled patterns by matching the
// received waveform against the pattern convolved with that CIR.  The channel memory spans
// less than one block, so the only interference into a block comes from the block before it:
// a four-state trellis over the nine blocks is exact.  This is what lets the preamble read
// survive a delay spread that breaks per-symbol slicing.
static bool ml_read_preamble(const fcmplx *sym, int nsym, const fcmplx *fixed_ref,
                             MConfig &cfg, int &count)
{
	const int L = m_L;
	if (nsym < L + 9 * L) return false;

	// The Fixed section bounds the CIR: a least-squares fit needs K >= 2L-1 rows, and the
	// spread to cover is about twice the nominal CIR length (the fractional-delay tails).
	int Lh = 2 * eq_cir_len(m_bw);
	if (Lh > (L - 1) / 2) Lh = (L - 1) / 2;
	if (Lh > 24) Lh = 24;
	if (Lh < 1) return false;
	fcmplx h[EQ_MAX_TAPS];
	float sig2 = 0;
	if (!eq_est_cir(sym, fixed_ref, L, Lh, h, &sig2)) return false;

	// The CIR must explain the Fixed section, or there is no burst here to read.
	double amp2 = 0;
	for (int i = 0; i < L; i++)
		amp2 += (double)sym[i].re * sym[i].re + (double)sym[i].im * sym[i].im;
	amp2 /= (double)L;
	if (amp2 <= 0 || sig2 >= (float)amp2) return false;

	// Blocks 0..3 are the Count section, 4..8 the WID section; each block's PN continues
	// across the section (the index advances by L symbols per block).
	const uint8_t *pns[9];
	int pn0[9];
	for (int k = 0; k < 4; k++) { pns[k] = cntPN; pn0[k] = k * L; }
	for (int k = 0; k < 5; k++) { pns[4 + k] = widPN; pn0[4 + k] = k * L; }

	float cost[4], ncost[4];
	int from[9][4];
	for (int st = 0; st < 4; st++) cost[st] = (st == 3) ? 0.0f : 1e30f;   // Fixed sent di-bit 3
	const fcmplx *r = sym + L;
	for (int k = 0; k < 9; k++) {
		for (int cur = 0; cur < 4; cur++) {
			from[k][cur] = -1;
			ncost[cur] = 1e30f;
		}
		const uint8_t *ppn = (k == 0) ? fixedPN : pns[k - 1];
		const int p0 = (k == 0) ? 0 : pn0[k - 1];
		for (int cur = 0; cur < 4; cur++) {
			for (int prev = 0; prev < 4; prev++) {
				if (cost[prev] >= 1e29f) continue;
				double e = 0;
				for (int n = 0; n < L; n++) {
					fcmplx acc = {0, 0};
					for (int l = 0; l <= n && l < Lh; l++) {
						const int bi = (dibit_walsh[cur][(n - l) % 4] +
						                pns[k][(pn0[k] + n - l) % 256]) % 8;
						const fcmplx &cs = symbol_map_8psk[bi];
						acc.re += h[l].re * cs.re - h[l].im * cs.im;
						acc.im += h[l].re * cs.im + h[l].im * cs.re;
					}
					for (int l = n + 1; l < Lh; l++) {
						const int pi = L + n - l;              // index inside the previous block
						const int pdb = (k == 0) ? 3 : prev;
						const int bi = (dibit_walsh[pdb][pi % 4] + ppn[(p0 + pi) % 256]) % 8;
						const fcmplx &cs = symbol_map_8psk[bi];
						acc.re += h[l].re * cs.re - h[l].im * cs.im;
						acc.im += h[l].re * cs.im + h[l].im * cs.re;
					}
					const double dr = r[n].re - acc.re, di = r[n].im - acc.im;
					e += dr * dr + di * di;
				}
				const float c = (float)(cost[prev] + e);
				if (c < ncost[cur]) { ncost[cur] = c; from[k][cur] = prev; }
			}
		}
		for (int st = 0; st < 4; st++) cost[st] = ncost[st];
		r += L;
	}

	int cur = 0;
	for (int st = 1; st < 4; st++) if (cost[st] < cost[cur]) cur = st;
	if (from[8][cur] < 0) return false;
	int path[9];
	for (int k = 8; k >= 0; k--) {
		path[k] = cur;
		cur = from[k][cur];
		if (k > 0 && cur < 0) return false;
	}

	uint8_t c[4], w[5];
	for (int k = 0; k < 4; k++) c[k] = (uint8_t)path[k];
	for (int k = 0; k < 5; k++) w[4 - k] = (uint8_t)path[4 + k];
	uint8_t cnt = 0;
	if (!parse_count(c, cnt)) return false;
	if (!parse_wid(w, cfg)) return false;
	count = cnt;
	if (getenv("APPDRX_DEBUG"))
		fprintf(stderr, "appd_rx: ml preamble count=%d wn=%d ilen=%d ck=%d (Lh=%d)\n",
		        cnt, cfg.wn, cfg.ilen, cfg.ck, Lh);
	return true;
}


// Read the preamble at a known symbol grid and return the decoded configuration.
// count is the last down-count seen (zero in the final super-frame).
static bool read_preamble(const fcmplx *sym, int nsym, MConfig &cfg, int &count)
{
	const int fixed = m_L;          // single-symbol Fixed form (M = 1)
	const int need = fixed + 9 * m_L;
	if (nsym < need) return false;

	int off = 0;
	int pn = 0;
	if (channel_dibit(&sym[off], m_L, fixedPN, pn) != 3) return false;
	off += m_L;

	uint8_t c[4];
	pn = 0;
	for (int k = 0; k < 4; k++) {
		c[k] = (uint8_t)channel_dibit(&sym[off], m_L, cntPN, pn);
		pn += m_L;
		off += m_L;
	}

	uint8_t w[5];
	pn = 0;
	for (int k = 0; k < 5; k++) {
		w[4 - k] = (uint8_t)channel_dibit(&sym[off], m_L, widPN, pn);
		pn += m_L;
		off += m_L;
	}

	if (getenv("APPDRX_DEBUG")) fprintf(stderr, "multi count c=%d %d %d %d\n", c[0], c[1], c[2], c[3]);
	uint8_t cnt = 0;
	if (!parse_count(c, cnt)) {
		if (getenv("APPDRX_DEBUG")) fprintf(stderr, "multi count parse fail\n");
		return false;
	}
	if (getenv("APPDRX_DEBUG")) fprintf(stderr, "multi count=%d wid w=%d %d %d %d %d\n", cnt, w[0], w[1], w[2], w[3], w[4]);
	if (!parse_wid(w, cfg)) {
		if (getenv("APPDRX_DEBUG")) fprintf(stderr, "multi wid parse fail\n");
		return false;
	}
	count = cnt;
	return true;
}

// Multi-super-frame preamble: the sync section is the nine-symbol fixed word,
// the Count carries the down-count (first super-frame = M-1), and the WID
// follows.  One super-frame is (9 + 4 + 5) * L symbols.
static bool read_preamble_multi(const fcmplx *sym, int nsym, MConfig &cfg, int &count)
{
	const int sync = 9 * m_L;
	const int need = sync + 9 * m_L;      // sync + Count(4L) + WID(5L)
	if (nsym < need) return false;

	int pn = 0;
	for (int j = 0; j < 9; j++) {
		int got = channel_dibit(&sym[j * m_L], m_L, fixedPN, pn);
		if (getenv("APPDRX_DEBUG")) fprintf(stderr, "multi sync j=%d got=%d want=%d\n", j, got, fixedw[j]);
		if (got != fixedw[j]) return false;
		pn += m_L;
	}

	int off = sync;
	uint8_t c[4];
	pn = 0;
	for (int k = 0; k < 4; k++) {
		c[k] = (uint8_t)channel_dibit(&sym[off], m_L, cntPN, pn);
		pn += m_L;
		off += m_L;
	}
	uint8_t w[5];
	pn = 0;
	for (int k = 0; k < 5; k++) {
		w[4 - k] = (uint8_t)channel_dibit(&sym[off], m_L, widPN, pn);
		pn += m_L;
		off += m_L;
	}
	if (getenv("APPDRX_DEBUG")) fprintf(stderr, "multi count c=%d %d %d %d\n", c[0], c[1], c[2], c[3]);
	uint8_t cnt = 0;
	if (!parse_count(c, cnt)) {
		if (getenv("APPDRX_DEBUG")) fprintf(stderr, "multi count parse fail\n");
		return false;
	}
	if (getenv("APPDRX_DEBUG")) fprintf(stderr, "multi count=%d wid w=%d %d %d %d %d\n", cnt, w[0], w[1], w[2], w[3], w[4]);
	if (!parse_wid(w, cfg)) {
		if (getenv("APPDRX_DEBUG")) fprintf(stderr, "multi wid parse fail\n");
		return false;
	}
	count = cnt;
	return true;
}


// ---- decoder-feedback (hard-information) iteration -------------------------

static std::vector<uint8_t> *g_capture = 0;

// Output hook that appends decoded bits to g_capture, used to recover the payload for the
// equaliser's second (decoder-feedback) pass.
static void capture_payload(const uint8_t *b, int n)
{
	if (g_capture) g_capture->assign(b, b + n);
}

// Apply the transmitter's data scrambler to one symbol number of a mode, so a decoded
// payload can be re-encoded into the symbols the equaliser expects.
static uint8_t eq_tx_scramble(int wn, uint8_t s)
{
	switch (mode[wn]) {
	case M_BPSK: case M_QPSK: case M_8PSK: return tx_scramble_psk(s);
	case M_16QAM: return tx_scramble_16qam(s);
	case M_32QAM: return tx_scramble_32qam(s);
	case M_64QAM: return tx_scramble_64qam(s);
	case M_256QAM: return tx_scramble_256qam(s);
	default: return s;
	}
}

// Re-encode a decoded payload into the symbols the transmitter would have sent, one
// frame at a time, using the transmitter's own chain: encoder, puncture, interleave,
// scrambler and mapping.  The result is the prior for the second equalisation pass.
static bool eq_reencode(const MConfig &cfg, const std::vector<uint8_t> &payload,
                        std::vector<fcmplx> &prior, int U, int frames)
{
	const Iinfo &ii = iinfo[cfg.bw][cfg.wn][cfg.ilen];
	const int nbits = ii.n_in_bits;
	if (nbits <= 0) return false;
	prior.assign((size_t)frames * (size_t)U, fcmplx{0, 0});

	tx_conv_conf(cfg);
	tx_conv_init();
	tx_interleave_config(cfg);
	tx_interleave_reset();

	// The decoder emits one byte per information bit (0/1), already in payload order.
	std::vector<uint8_t> bits((size_t)nbits, 0);
	for (int i = 0; i < nbits; i++)
		bits[(size_t)i] = (size_t)i < payload.size() ? (uint8_t)(payload[(size_t)i] & 1) : 0;
	tx_conv(bits.data(), nbits);

	const int wn = cfg.wn;
	const fcmplx *map = symbol_map_8psk;
	if (mode[wn] == M_16QAM) map = symbol_map_16qam;
	else if (mode[wn] == M_32QAM) map = symbol_map_32qam;
	else if (mode[wn] == M_64QAM) map = symbol_map_64qam;
	else if (mode[wn] == M_256QAM) map = symbol_map_256qam;
	for (int f = 0; f < frames; f++) {
		tx_scrambler_reset();
		for (int u = 0; u < U; u++) {
			uint8_t v = tx_interleave_fetch();
			uint8_t s;
			if (mode[wn] == M_BPSK) s = trans_bpsk[v];
			else if (mode[wn] == M_QPSK) s = trans_qpsk[v];
			else if (mode[wn] == M_8PSK) s = trans_8psk[v];
			else s = v;
			s = eq_tx_scramble(wn, s);
			prior[(size_t)f * U + u] = map[s];
		}
	}
	return true;
}

// cont = decode the next block of the burst the armed state describes, instead of
// searching for a preamble.  The buffer starts at the previous call's consumed_samples.
static bool appd_rx_process_impl(const fcmplx *s, int len, MConfig &cfg_out, int &bits_out,
                                 bool cont)
{
	g_last_sync = 0;
	g_span_start = 0;
	g_span_end = 0;
	g_last_block_samples = 0;
	g_last_pre_samples = 0;
	if (!m_valid || len < m_sps * m_L * 10)
		return false;

	// A search starts a new decision about the burst, so any continuation from before it
	// no longer describes the buffer.
	if (!cont) g_cont.armed = false;

	// Symbol grid and carrier state: a search fills them from the preamble, a
	// continuation takes them from the block that just decoded.  sym_base is the absolute
	// symbol index (counted from the preamble's first symbol) of this buffer's symbol 0,
	// so the carrier ramp keeps running across blocks instead of restarting.
	int bestp = 0, bestph = 0;
	float bestd = 0.0f;
	fcmplx derot = {1.0f, 0.0f};
	float w_cfo = 0.0f;
	double sym_base = 0.0;
	int pre_syms = 0;
	int count = 0;
	MConfig cfg{};
	cfg.bw = (Bw)m_bw;

	auto sym_at_d = [&](int idx, float d) -> fcmplx {
		fcmplx r = cmul(interp(s, len, (float)(bestp + m_sps * idx + bestph) + d), derot);
		if (w_cfo != 0.0f) {
			// Double precision: sym_base grows with the burst, and a float there would
			// quantise the phase ramp well before the end of a long transmission.
			const double a = -(double)w_cfo * ((double)idx + sym_base);
			const float c = cosf((float)a), sn = sinf((float)a);
			fcmplx q;
			q.re = r.re * c - r.im * sn;
			q.im = r.re * sn + r.im * c;
			r = q;
		}
		return r;
	};
	auto sym_at = [&](int idx) -> fcmplx { return sym_at_d(idx, bestd); };

	if (cont) {
		if (!g_cont.armed || g_cont.bw != m_bw)
			return false;
		// Waveform 0 carries no mini-probes and has its own block form, so a new burst
		// has to find it again rather than continue it.
		if (g_cont.wn == WN_0 || g_cont.wn >= 14 || g_cont.ilen < 0 || g_cont.ilen >= 4)
			return false;
		bestd = g_cont.bestd;
		derot = g_cont.derot;
		w_cfo = g_cont.w_cfo;
		sym_base = g_cont.sym_base;
		cfg.wn = (Wn)g_cont.wn;
		cfg.ilen = (Ilen)g_cont.ilen;
		cfg.ck = (Ck)g_cont.ck;
		// This buffer's first sample is the continuation point itself.
		g_span_start = 0;
		g_last_sync = 0;
	} else {
	// Expected Fixed section: di-bit 3 with the fixed PN sequence.
	std::vector<fcmplx> ref((size_t)m_L);
	for (int i = 0; i < m_L; i++) {
		int db = dibit_walsh[3][i % 4];
		ref[(size_t)i] = symbol_map_8psk[(db + fixedPN[i % 256]) % 8];
	}

	// Nine-symbol Fixed reference for M > 1 (the multi-sync form).
	std::vector<fcmplx> ref2((size_t)(9 * m_L));
	for (int j = 0; j < 9; j++)
		for (int i = 0; i < m_L; i++) {
			int db = dibit_walsh[fixedw[j]][i % 4];
			ref2[(size_t)(j * m_L + i)] =
				symbol_map_8psk[(db + fixedPN[(j * m_L + i) % 256]) % 8];
		}

	// Search the whole capture for the Fixed section; a recording starts before the
	// burst, so a fixed window would miss it.  Windows far below the mean power are
	// skipped, which keeps a long recording cheap.
	int limit = len - m_sps * m_L - 1;
	// Find where the burst starts: a recording may open in silence, and searching a
	// fixed prefix of it would then miss the burst.  The first window within 20 dB of
	// the strongest one is the burst start, and the search runs forward from there so
	// it locks onto the first copies rather than the strongest deep inside a repeated
	// preamble.
	float e_max = 0;
	int p_burst = 0;
	for (int p = 0; p + m_sps * m_L < len; p += m_sps) {
		float en = 0;
		for (int i = 0; i < m_L; i++) {
			const fcmplx &r = s[p + m_sps * i];
			en += r.re * r.re + r.im * r.im;
		}
		if (en > e_max) e_max = en;
	}
	const float e_floor = 0.01f * e_max;
	for (int p = 0; p + m_sps * m_L < len; p += m_sps) {
		float en = 0;
		for (int i = 0; i < m_L; i++) {
			const fcmplx &r = s[p + m_sps * i];
			en += r.re * r.re + r.im * r.im;
		}
		if (en >= e_floor) { p_burst = p; break; }
	}
	if (p_burst > 4 * m_L * m_sps) p_burst -= 4 * m_L * m_sps;   // filter/channel delay
	const int span = (m_P > 1 ? 4 * 18 : 12) * m_L * m_sps;       // four super-frames
	if (p_burst + span < limit) limit = p_burst + span;
	float best = 0;
	bestp = -1;
	bestph = 0;
	fcmplx bestcorr = {0, 0};
	for (int p = 0; p < limit; p++) {
		fcmplx acc0 = {0, 0};
		float en0 = 0;
		for (int i = 0; i < m_L; i++) {
			const fcmplx &r = s[p + m_sps * i];
			en0 += r.re * r.re + r.im * r.im;
		}
		if (en0 < e_floor) continue;
		(void)acc0;
		for (int ph = 0; ph < m_sps; ph++) {
			fcmplx acc = {0, 0};
			float en = 0;
			for (int i = 0; i < m_L; i++) {
				const fcmplx &r = s[p + m_sps * i + ph];
				const fcmplx &e = ref[(size_t)i];
				acc.re += r.re * e.re + r.im * e.im;
				acc.im += r.im * e.re - r.re * e.im;
				en += r.re * r.re + r.im * r.im;
			}
			if (en <= 0) continue;
			float norm = sqrtf(acc.re * acc.re + acc.im * acc.im) / sqrtf(en * (float)m_L);
			if (norm > best) {
				best = norm;
				bestp = p;
				bestph = ph;
				bestcorr = acc;
			}
		}
	}
	float best2 = 0;
	int bestp2 = -1, bestph2 = 0;
	fcmplx bestcorr2 = {0, 0};
	{
		int limit2 = len - m_sps * (9 * m_L) - 1;
		int start2 = p_burst > 4 * m_L * m_sps ? p_burst - 4 * m_L * m_sps : 0;
		const int span2 = (m_P > 1 ? 4 * 18 : 12) * m_L * m_sps;
		if (start2 + span2 < limit2) limit2 = start2 + span2;
		const int need2 = 9 * m_L;
		for (int p = start2; p < limit2; p++) {
			for (int ph = 0; ph < m_sps; ph++) {
				fcmplx acc = {0, 0};
				float en = 0;
				for (int i = 0; i < need2; i++) {
					const fcmplx &r = s[p + m_sps * i + ph];
					const fcmplx &e = ref2[(size_t)i];
					acc.re += r.re * e.re + r.im * e.im;
					acc.im += r.im * e.re - r.re * e.im;
					en += r.re * r.re + r.im * r.im;
				}
				if (en <= 0) continue;
				float norm = sqrtf(acc.re * acc.re + acc.im * acc.im) / sqrtf(en * (float)need2);
				if (norm > best2) { best2 = norm; bestp2 = p; bestph2 = ph; bestcorr2 = acc; }
			}
		}
	}
	const bool use_multi = (m_P > 1);
	if (use_multi) {
		if (bestp2 < 0) return false;
		best = best2; bestp = bestp2; bestph = bestph2; bestcorr = bestcorr2;
		// The search covers only the first few super-frames of a long preamble, so it
		// can lock onto any repeated Fixed section.  Walk back in super-frame steps
		// while the Fixed section still correlates, to the first copy: the Count there
		// is M-1, and the data start is M super-frames after it.
		std::vector<fcmplx> refm((size_t)(9 * m_L));
		refm = ref2;
		auto fixed_corr = [&](int p, int ph, fcmplx *out) -> float {
			if (p < 0 || (long)p + (long)m_sps * (9 * m_L) > len) return 0.0f;
			fcmplx acc = {0, 0};
			float en = 0;
			for (int i = 0; i < 9 * m_L; i++) {
				const fcmplx &r = s[p + m_sps * i + ph];
				const fcmplx &e = refm[(size_t)i];
				acc.re += r.re * e.re + r.im * e.im;
				acc.im += r.im * e.re - r.re * e.im;
				en += r.re * r.re + r.im * r.im;
			}
			*out = acc;
			return en > 0 ? sqrtf(acc.re * acc.re + acc.im * acc.im) /
			                sqrtf(en * (float)(9 * m_L)) : 0.0f;
		};
		const float own = fixed_corr(bestp, bestph, &bestcorr);
		const int step = 18 * m_L * m_sps;
		int back = 0;
		fcmplx backcorr = bestcorr;
		for (int jj = 1; jj <= 32; jj++) {
			int p = bestp - jj * step;
			if (p < 0) break;
			fcmplx c;
			if (fixed_corr(p, bestph, &c) < 0.35f * own) break;
			back = jj;
			backcorr = c;
		}
		if (back > 0) {
			bestp -= back * step;
			bestcorr = backcorr;
			if (getenv("APPDRX_DEBUG"))
				fprintf(stderr, "appd_rx: sync walked back %d super-frames\n", back);
		}
	}
	// Re-centre on the leading edge of the channel response.  The Fixed correlation
	// peaks wherever the *strongest* path sits, but the CIR estimator is causal: if the
	// grid follows a later path, the leading path lands at negative lags and cannot be
	// estimated at all (the fit residual explodes and the block decodes as noise).  Take
	// the earliest local maximum within 3 dB of the best correlation over the channel's
	// delay spread instead.
	{
		const int nref = use_multi ? 9 * m_L : m_L;
		const std::vector<fcmplx> &refsel = use_multi ? ref2 : ref;
		auto corr_at = [&](int p) -> float {
			if (p < 0 || (long)p + (long)m_sps * nref > len) return 0.0f;
			fcmplx acc = {0, 0};
			float en = 0;
			for (int i = 0; i < nref; i++) {
				const fcmplx &r = s[p + m_sps * i + bestph];
				const fcmplx &e = refsel[(size_t)i];
				acc.re += r.re * e.re + r.im * e.im;
				acc.im += r.im * e.re - r.re * e.im;
				en += r.re * r.re + r.im * r.im;
			}
			return en > 0 ? sqrtf(acc.re * acc.re + acc.im * acc.im) /
			                sqrtf(en * (float)nref) : 0.0f;
		};
		const int span = 8 * m_sps;          // 8 symbols covers the 2-4.5 ms spread
		const int lo = bestp - span < 0 ? 0 : bestp - span;
		const int hi = bestp + span;
		float cmax = 0;
		std::vector<float> cv((size_t)(hi - lo + 1), 0.0f);
		for (int p = lo; p <= hi; p++) {
			cv[(size_t)(p - lo)] = corr_at(p);
			if (cv[(size_t)(p - lo)] > cmax) cmax = cv[(size_t)(p - lo)];
		}
		if (cmax > 0) {
			for (int p = lo + 1; p < hi; p++) {
				const float c = cv[(size_t)(p - lo)];
				if (c >= 0.7f * cmax && c >= cv[(size_t)(p - lo - 1)] &&
				    c >= cv[(size_t)(p - lo + 1)]) {
					if (getenv("APPDRX_DEBUG2")) {
				fprintf(stderr, "  profile around %d:", bestp);
				for (int off = -160; off <= 160; off += 16) {
					int q = bestp + off;
					fprintf(stderr, " %.2f", (q >= lo && q <= hi) ? cv[(size_t)(q - lo)] / cmax : 0.0f);
				}
				fprintf(stderr, "\n");
			}
			if (p != bestp && getenv("APPDRX_DEBUG"))
						fprintf(stderr, "appd_rx: sync re-centred %d -> %d (%.2f of peak)\n",
						        bestp, p, c / cmax);
					bestp = p;
					break;
				}
			}
			fcmplx bc = {0, 0};
			if (bestp >= 0 && (long)bestp + (long)m_sps * nref <= len) {
				for (int i = 0; i < nref; i++) {
					const fcmplx &r = s[bestp + m_sps * i + bestph];
					const fcmplx &e = refsel[(size_t)i];
					bc.re += r.re * e.re + r.im * e.im;
					bc.im += r.im * e.re - r.re * e.im;
				}
				bestcorr = bc;
			}
			best = corr_at(bestp);
		}
	}
	if (getenv("APPDRX_DEBUG"))
		fprintf(stderr, "appd_rx: len=%d best=%.4f p=%d ph=%d multi=%d\n",
		        len, best, bestp, bestph, (int)use_multi);
	if (bestp < 0 || best < 0.35f)
		return false;

	// Refine the sampling instant to a fraction of a sample using the known Fixed
	// section.  Without this the data symbols are sliced at a half-sample offset:
	// the correlation still peaks, but the constellation points are attenuated and
	// rotated by ISI.
	bestd = 0.0f;
	{
		float bestn = 0.0f;
		const std::vector<fcmplx> &refu = use_multi ? ref2 : ref;
		const int nref = use_multi ? 9 * m_L : m_L;
		for (float d = -0.5f; d <= 0.5001f; d += 0.05f) {
			fcmplx acc = {0, 0};
			float en = 0;
			for (int i = 0; i < nref; i++) {
				fcmplx r = interp(s, len, (float)(bestp + m_sps * i + bestph) + d);
				const fcmplx &e = refu[(size_t)i];
				acc.re += r.re * e.re + r.im * e.im;
				acc.im += r.im * e.re - r.re * e.im;
				en += r.re * r.re + r.im * r.im;
			}
			float norm = en > 0 ? sqrtf(acc.re * acc.re + acc.im * acc.im) / sqrtf(en * (float)nref) : 0;
			if (norm > bestn) {
				bestn = norm;
				bestd = d;
				bestcorr = acc;
			}
		}
	}

	// Remove the carrier phase measured on the Fixed section at the refined timing.
	if (getenv("APPDRX_DEBUG")) fprintf(stderr, "appd_rx: bestd=%.3f\n", bestd);
	float th = atan2f(bestcorr.im, bestcorr.re);
	derot.re = cosf(th);
	derot.im = -sinf(th);
	// Carrier frequency offset, radians per symbol; estimated below from the known
	// preamble blocks and applied as a ramp on top of the constant derotation.
	w_cfo = 0.0f;
	float w_est = 0.0f;   // candidate offset, applied only if the plain read fails

	// The first preamble symbol sits at this sample; the end is filled in once the
	// frames (or Walsh symbols) have been decoded.
	g_span_start = bestp + bestph + (int)lroundf(bestd);
	g_span_end = g_span_start;
	g_last_sync = g_span_start;

	// Estimate the carrier offset from the blocks of the preamble whose symbols are
	// known: the nine-symbol Fixed word for the repeated form, or Fixed plus the Count
	// section (zero for a single super-frame).  Each block gives one phase, and the
	// slope across blocks is the offset.  Two free-running radios are tens of Hz apart
	// at 14 MHz, which a fixed derotation cannot absorb.
	if (m_L > 0 && !(getenv("APPDRX_CFO") && atoi(getenv("APPDRX_CFO")) == 0)) {
		std::vector<fcmplx> kref;
		if (use_multi) {
			kref = ref2;                              // 9 blocks of m_L symbols
		} else {
			kref = ref;                               // 1 Fixed block
			for (int j = 0; j < 4; j++)
				for (int i = 0; i < m_L; i++) {
					const int db = dibit_walsh[0][i % 4];
					kref.push_back(symbol_map_8psk[(db + cntPN[(j * m_L + i) % 256]) % 8]);
				}
		}
		const int nb = (int)kref.size() / m_L;
		if (nb >= 2 && (long)bestp + (long)m_sps * nb * m_L < len) {
			std::vector<double> ph((size_t)nb, 0.0);
			for (int b = 0; b < nb; b++) {
				fcmplx acc = {0, 0};
				for (int i = 0; i < m_L; i++) {
					const fcmplx r = sym_at(b * m_L + i);
					const fcmplx &e = kref[(size_t)(b * m_L + i)];
					acc.re += r.re * e.re + r.im * e.im;
					acc.im += r.im * e.re - r.re * e.im;
				}
				ph[(size_t)b] = atan2((double)acc.im, (double)acc.re);
			}
			for (int b = 1; b < nb; b++) {
				while (ph[(size_t)b] - ph[(size_t)b - 1] > M_PI) ph[(size_t)b] -= 2.0 * M_PI;
				while (ph[(size_t)b] - ph[(size_t)b - 1] < -M_PI) ph[(size_t)b] += 2.0 * M_PI;
			}
			// Least squares over the block centres, x in symbols.
			double sx = 0, sy = 0, sxx = 0, sxy = 0;
			for (int b = 0; b < nb; b++) {
				const double x = (double)(b * m_L) + 0.5 * (double)(m_L - 1);
				sx += x; sy += ph[(size_t)b];
				sxx += x * x; sxy += x * ph[(size_t)b];
			}
			const double den = (double)nb * sxx - sx * sx;
			if (den > 1e-9) {
				const double slope = ((double)nb * sxy - sx * sy) / den;
				w_est = (float)slope;
				if (getenv("APPDRX_DEBUG"))
					fprintf(stderr, "appd_rx: carrier offset %.2f Hz (%d blocks)\n",
					        slope * sr_off[m_bw][0] / (2.0 * M_PI), nb);
			}
		}
	}

	count = 0;
	pre_syms = 0;
	// A real oscillator offset spoils the preamble read; a fading channel's Doppler
	// looks like a small offset but is not one, and "correcting" it costs more than it
	// saves.  Try the read plain first and only apply the estimate if that fails.
	// The single-super-frame form is what the radio's control interface uses, and it is
	// where the offset has to be corrected: the preamble there is only ten blocks long,
	// so a few hertz already spoils it.  The repeated form is left alone -- its Doppler
	// signature on a fading channel looks like an offset and correcting for it costs
	// more than it saves.
	if (!use_multi) w_cfo = w_est;
	auto read_preamble_section = [&]() -> bool {
	if (!use_multi) {
		// Single super-frame (M = 1): Fixed + Count + WID.
		pre_syms = 10 * m_L;
		if (bestp + m_sps * pre_syms + 1 > len) return false;
		std::vector<fcmplx> pre((size_t)pre_syms);
		// Rake the preamble before reading it.  The Fixed section is known, and for a single
		// super-frame the Count is zero by definition, so five blocks (160 chips) are known
		// before the read: enough to estimate the channel, combine the delayed path
		// coherently, and hand the joint correlation a signal with the echo added rather than
		// fighting it.  The mode words are then read against all valid sequences from that
		// aligned point, which is the same detector, just with several dB more margin.
		int pL = eq_cir_len(m_bw);
		if (pL > (m_L - 1) / 2) pL = (m_L - 1) / 2;
		fcmplx pch[EQ_MAX_TAPS];
		bool prake = false;
		if (!(getenv("APPDRX_PRE_RAKE") && atoi(getenv("APPDRX_PRE_RAKE")) == 0) && pL >= 1) {
			const int ntr = 5 * m_L;
			if (bestp + m_sps * (ntr + pL) + 1 <= len) {
				std::vector<fcmplx> fref((size_t)ntr);
				for (int i = 0; i < m_L; i++)
					fref[(size_t)i] = symbol_map_8psk[(dibit_walsh[3][i % 4] + fixedPN[i % 256]) % 8];
				for (int b = 0; b < 4; b++)
					for (int i = 0; i < m_L; i++) {
						const int db = dibit_walsh[0][i % 4];
						fref[(size_t)((b + 1) * m_L + i)] =
						    symbol_map_8psk[(db + cntPN[(b * m_L + i) % 256]) % 8];
					}
				std::vector<fcmplx> fy((size_t)ntr);
				for (int i = 0; i < ntr; i++) fy[(size_t)i] = sym_at(i);
				float ps2 = 0;
				if (eq_est_cir(fy.data(), fref.data(), ntr, pL, pch, &ps2))
					prake = true;
			}
		}
		if (getenv("APPDRX_DEBUG"))
			fprintf(stderr, "appd_rx: preamble rake %d (%d taps)\n", (int)prake, pL);
		for (int i = 0; i < pre_syms; i++) {
			if (!prake) { pre[(size_t)i] = sym_at(i); continue; }
			fcmplx acc = {0, 0};
			for (int l = 0; l < pL; l++) {
				const fcmplx u = sym_at(i + l);
				acc.re += pch[l].re * u.re + pch[l].im * u.im;
				acc.im += pch[l].re * u.im - pch[l].im * u.re;
			}
			pre[(size_t)i] = acc;
		}
		// Detect the sections through a channel estimate from the known Fixed section; the
		// plain per-symbol reader is the fallback, and APPDRX_PRE_ML=0 forces it for
		// comparison.
		const bool pre_joint = !(getenv("APPDRX_PRE_JOINT") && atoi(getenv("APPDRX_PRE_JOINT")) == 0);
		const bool pre_ml = !(getenv("APPDRX_PRE_ML") && atoi(getenv("APPDRX_PRE_ML")) == 0);
		bool pre_ok = pre_joint && ml_read_preamble_joint(pre.data(), pre_syms, cfg, count);
		if (!pre_ok && pre_ml)
			pre_ok = ml_read_preamble(pre.data(), pre_syms, ref.data(), cfg, count);
		if (!pre_ok) pre_ok = read_preamble(pre.data(), pre_syms, cfg, count);
		if (!pre_ok) {
			if (getenv("APPDRX_DEBUG")) fprintf(stderr, "appd_rx: preamble unreadable\n");
			return false;
		}
	} else {
		// Multi super-frame.  The sync search can lock onto any of the repeated Fixed
		// sections, and the Count at that copy is a down-counter: it says how many
		// super-frames remain, so the data starts (count+1) super-frames after the
		// lock.  That removes the need to walk back to the first copy, which faded
		// copies in the way made unreliable.
		const int sf = 18 * m_L;          // one super-frame, in symbols
		pre_syms = sf;
		if (bestp + m_sps * pre_syms + 1 > len) return false;
		std::vector<fcmplx> p0((size_t)pre_syms);
		for (int i = 0; i < pre_syms; i++) p0[(size_t)i] = sym_at(i);
		MConfig tmp{};
		int c0 = 0;
		if (!read_preamble_multi(p0.data(), pre_syms, tmp, c0)) {
			if (getenv("APPDRX_DEBUG")) fprintf(stderr, "appd_rx: multi preamble unreadable\n");
			return false;
		}
		int M = c0 + 1;                   // copies from the lock to the end of the preamble
		if (M < 1) M = 1;
		if (M > 32) M = 32;
		// Read the remaining copies: the WID is identical in every one (voted as a
		// fallback if the coherent average fails) and the Counts must step down by one,
		// which validates the first copy's Count.
		int votes[14][4][2];
		memset(votes, 0, sizeof(votes));
		int bw_wn = -1, bw_il = -1, bw_ck = -1, bw_n = 0;
		int agree = 1;
		for (int k = 1; k < M; k++) {
			std::vector<fcmplx> pk((size_t)pre_syms);
			for (int i = 0; i < pre_syms; i++) pk[(size_t)i] = sym_at(i + k * pre_syms);
			MConfig ck{};
			int cc = 0;
			if (!read_preamble_multi(pk.data(), pre_syms, ck, cc)) continue;
			if (cc != c0 - k) continue;   // inconsistent copy: ignore it
			agree++;
			if (ck.wn < 0 || ck.wn >= 14 || ck.ilen < 0 || ck.ilen >= 4 || ck.ck < 0 || ck.ck > 1)
				continue;
			if (++votes[ck.wn][ck.ilen][ck.ck] > bw_n) {
				bw_n = votes[ck.wn][ck.ilen][ck.ck];
				bw_wn = ck.wn; bw_il = ck.ilen; bw_ck = ck.ck;
			}
		}
		// Combine the copies for the WID/sync decision; the Count section differs in
		// every copy so it is taken from the first.
		std::vector<fcmplx> pc((size_t)pre_syms, fcmplx{0, 0});
		for (int k = 0; k < M; k++)
			for (int i = 0; i < pre_syms; i++) {
				fcmplx r = sym_at(i + k * pre_syms);
				pc[(size_t)i].re += r.re;
				pc[(size_t)i].im += r.im;
			}
		for (int i = 0; i < pre_syms; i++) {
			pc[(size_t)i].re /= (FLT)M;
			pc[(size_t)i].im /= (FLT)M;
		}
		for (int i = 9 * m_L; i < 13 * m_L && i < pre_syms; i++) pc[(size_t)i] = sym_at(i);
		int cw = 0;
		if (!read_preamble_multi(pc.data(), pre_syms, cfg, cw)) {
			// The coherent average is the best estimate on a slow channel, but a 1 Hz
			// Doppler rotates the phase through the preamble and one bad copy spoils
			// the sum.  Use the per-copy majority instead.
			if (bw_n <= 0) {
				if (getenv("APPDRX_DEBUG"))
					fprintf(stderr, "appd_rx: combined preamble unreadable (M=%d, %d consistent)\n",
					        M, agree);
				return false;
			}
			cfg.wn = (Wn)bw_wn;
			cfg.ilen = (Ilen)bw_il;
			cfg.ck = (Ck)bw_ck;
			cfg.bw = (Bw)m_bw;
			if (getenv("APPDRX_DEBUG"))
				fprintf(stderr, "appd_rx: preamble vote wn=%d ilen=%d ck=%d (%d copies)\n",
				        bw_wn, bw_il, bw_ck, bw_n);
		}
		if (getenv("APPDRX_DEBUG"))
			fprintf(stderr, "appd_rx: super-frames remaining M=%d (%d consistent)\n", M, agree);
		count = 0;                        // the final super-frame's down-count
		pre_syms = M * sf;               // the data starts after the remaining copies
	}
	return true;
	};
	if (!read_preamble_section()) return false;
	if (getenv("APPDRX_DEBUG")) fprintf(stderr, "appd_rx: wid wn=%d ilen=%d ck=%d count=%d\n", cfg.wn, cfg.ilen, cfg.ck, count);
	}   // !cont

	// The format must name a mode this receiver can demodulate.
	const int wn = cfg.wn, ilen = cfg.ilen;
	if (wn < WN_0 || wn >= 14) return false;
	if (ilen < 0 || ilen >= 4) return false;
	const int K = ksym[m_bw][wn];
	const int U = usym[m_bw][wn];
	const int frames = iinfo[m_bw][wn][ilen].n_frames;
	const int n = iinfo[m_bw][wn][ilen].n_in_bits;
	const int depth = iinfo[m_bw][wn][ilen].n_bits;
	const int bits_per_sym = symsz[wn];
	if (n <= 0 || depth <= 0)
		return false;
	if (wn != WN_0 && (K <= 0 || U <= 0 || frames <= 0))
		return false;

	// What this burst needs, for a caller that has to decide whether more samples are
	// still on the way.  Reported before the block is checked against the buffer.
	g_last_pre_samples = pre_syms * m_sps;
	g_last_block_samples = frames * (K + U) * m_sps;

	// Waveform 0: no mini-probes; 32-chip (low bandwidth) or 64-chip (high
	// bandwidth) Walsh symbols follow the preamble directly.
	if (wn == WN_0) {
		const int nbits = (m_bw >= BW_30) ? 4 : 2;
		const int nchips = (m_bw >= BW_30) ? 64 : 32;
		const int nsym = depth / nbits;
		if (depth % nbits) return false;
		g_last_block_samples = nsym * nchips * m_sps;

		// Rake (matched filter) over the channel.  The Fixed section gives the CIR, so the
		// delayed copy of the preamble is not interference to be cancelled but a second
		// version of the same codeword to be added: y = sum_l conj(h_l) r[n+l] maximises the
		// signal-to-noise ratio and raises the codeword-to-echo ratio by about 6 dB for two
		// equal paths, without needing the inverse filter (which is what made the equaliser
		// fragile under fading).  A stale matched filter degrades gracefully; a stale inverse
		// does not.
		const int wL = eq_cir_len(m_bw);
		fcmplx wh[EQ_MAX_TAPS];
		int wrake = 0;
		if (!(getenv("APPDRX_WALSH_RAKE") && atoi(getenv("APPDRX_WALSH_RAKE")) == 0) && m_L >= 2 * wL) {
			// Training: the Fixed section is known, and for a single super-frame the Count
			// is zero by definition, so its four blocks are known too.  That is 160 chips
			// instead of 32, which is what the estimate needs at low SNR to weight the
			// paths usefully.
			const bool wmulti = (m_P > 1);
			int ntr = m_L;
			if (!wmulti) ntr = 5 * m_L;
			if (bestp + m_sps * ntr + 1 <= len) {
				std::vector<fcmplx> fref((size_t)ntr), fy((size_t)ntr);
				for (int i = 0; i < m_L; i++)
					fref[(size_t)i] = symbol_map_8psk[(dibit_walsh[3][i % 4] + fixedPN[i % 256]) % 8];
				for (int b = 0; b < 4 && !wmulti; b++)
					for (int i = 0; i < m_L; i++) {
						const int db = dibit_walsh[0][i % 4];
						fref[(size_t)((b + 1) * m_L + i)] =
						    symbol_map_8psk[(db + cntPN[(b * m_L + i) % 256]) % 8];
					}
				for (int i = 0; i < ntr; i++) fy[(size_t)i] = sym_at(i);
				float wsig2 = 0;
				if (eq_est_cir(fy.data(), fref.data(), ntr, wL, wh, &wsig2))
					wrake = wL;
			}
			if (getenv("APPDRX_DEBUG") && wrake) {
				fprintf(stderr, "appd_rx: walsh rake");
				for (int l = 0; l < wL; l++)
					fprintf(stderr, " %.0f", sqrtf(wh[l].re * wh[l].re + wh[l].im * wh[l].im));
				fprintf(stderr, "\n");
			}
		}

		std::vector<FLT> wllr;
		wllr.reserve((size_t)depth);
		int wc = 0;                 // Walsh scrambler position, reset per block
		int sym = pre_syms;         // no probe in waveform 0
		// Decision-directed CIR tracking: the decoded codewords are known symbols, so a short
		// window of them re-estimates the channel every few symbols.  The preamble estimate is
		// stale by the middle of a block on a 1 Hz fading channel, and that is what limits the
		// rake's gain.
		std::vector<fcmplx> raw_hist, dec_hist;
		raw_hist.reserve(512); dec_hist.reserve(512);
		int upd_every = 8;          // symbols between CIR updates
		if (const char *ue = getenv("APPDRX_WALSH_UPD")) upd_every = atoi(ue);
		if (upd_every < 2) upd_every = 2;
		for (int s = 0; s < nsym; s++) {
			// Coherent, complex correlation of the 32/64 received chips against
			// each scrambled Walsh candidate.  Hard 8PSK slicing at the W0 chip
			// SNR destroys the processing gain the Walsh codes provide.
			fcmplx r[64];
			for (int i = 0; i < nchips; i++) {
				if (sym + i + wrake >= (len - bestp - 3) / m_sps + 1) return false;
				if (wrake > 0) {
					fcmplx acc = {0, 0};
					for (int l = 0; l < wrake; l++) {
						const fcmplx u = sym_at(sym + i + l);
						acc.re += wh[l].re * u.re + wh[l].im * u.im;
						acc.im += wh[l].re * u.im - wh[l].im * u.re;
					}
					r[i] = acc;
				} else {
					r[i] = sym_at(sym + i);
				}
			}
			const int ncand = 1 << nbits;
			float score[16];
			fcmplx accs[16];
			int best = 0;
			float bestscore = -1.0f;
			for (int cand = 0; cand < ncand; cand++) {
				const uint8_t *pat = (nbits == 4) ? quadbit_walsh[cand] : dibit_walsh[cand];
				const int per = (nbits == 4) ? 16 : 4;
				fcmplx acc = {0, 0};
				int w = wc;
				for (int i = 0; i < nchips; i++) {
					int e = (pat[i % per] + walsh_pn(w)) & 7;
					acc.re += r[i].re * symbol_map_8psk[e].re + r[i].im * symbol_map_8psk[e].im;
					acc.im += r[i].im * symbol_map_8psk[e].re - r[i].re * symbol_map_8psk[e].im;
					w = (w + 3) % SCRAM_SEQ_N;
				}
				float sc = acc.re * acc.re + acc.im * acc.im;
				const uint8_t *alt = (nbits == 4) ? alt_quadbit_walsh[cand] : alt_dibit_walsh[cand];
				const int aper = (nbits == 4) ? 32 : 8;
				fcmplx acc2 = {0, 0};
				w = wc;
				for (int i = 0; i < nchips; i++) {
					int e = (alt[i % aper] + walsh_pn(w)) & 7;
					acc2.re += r[i].re * symbol_map_8psk[e].re + r[i].im * symbol_map_8psk[e].im;
					acc2.im += r[i].im * symbol_map_8psk[e].re - r[i].re * symbol_map_8psk[e].im;
					w = (w + 3) % SCRAM_SEQ_N;
				}
				float sc2 = acc2.re * acc2.re + acc2.im * acc2.im;
				if (sc2 > sc) { sc = sc2; acc = acc2; }
				score[cand] = sc;
				accs[cand] = acc;
				if (sc > bestscore) { bestscore = sc; best = cand; }
			}
			// Max-log soft LLR per bit (positive means bit = 1).
			for (int j = 0; j < nbits; j++) {
				float m0 = -1.0f, m1 = -1.0f;
				for (int cand = 0; cand < ncand; cand++) {
					if ((cand >> (nbits - 1 - j)) & 1) { if (score[cand] > m1) m1 = score[cand]; }
					else { if (score[cand] > m0) m0 = score[cand]; }
				}
				wllr.push_back(m1 - m0);
			}
			// Remember the raw chips and the decided codeword's chips for the tracker.
			if (wrake > 0) {
				for (int i = 0; i < nchips; i++) raw_hist.push_back(sym_at(sym + i));
				const uint8_t *dpat = (nbits == 4) ? quadbit_walsh[best] : dibit_walsh[best];
				const int dper = (nbits == 4) ? 16 : 4;
				int dw = wc;
				for (int i = 0; i < nchips; i++) {
					const int e = (dpat[i % dper] + walsh_pn(dw)) & 7;
					dec_hist.push_back(symbol_map_8psk[e]);
					dw = (dw + 3) % SCRAM_SEQ_N;
				}
			}
			// Track the carrier phase from the winning Walsh correlation.
			{
				float ph = atan2f(accs[best].im, accs[best].re);
				const float beta = 0.02f;
				float c = cosf(-beta * ph), sn = sinf(-beta * ph);
				fcmplx nd;
				nd.re = derot.re * c - derot.im * sn;
				nd.im = derot.re * sn + derot.im * c;
				derot = nd;
			}
			if (wrake > 0 && (s + 1) % upd_every == 0 &&
			    raw_hist.size() >= (size_t)(2 * wL * nchips)) {
				fcmplx h2[EQ_MAX_TAPS];
				float s2 = 0;
				const bool ok = eq_est_cir(raw_hist.data(), dec_hist.data(),
				                           (int)raw_hist.size(), wrake, h2, &s2);
				if (getenv("APPDRX_DEBUG"))
					fprintf(stderr, "appd_rx: walsh upd s=%d ok=%d h0=%.0f h5=%.0f (was %.0f %.0f)\n",
					        s, (int)ok, sqrtf(h2[0].re*h2[0].re+h2[0].im*h2[0].im),
					        sqrtf(h2[5].re*h2[5].re+h2[5].im*h2[5].im),
					        sqrtf(wh[0].re*wh[0].re+wh[0].im*wh[0].im),
					        sqrtf(wh[5].re*wh[5].re+wh[5].im*wh[5].im));
				// No smoothing: the tracker has to follow a 1 Hz fade, and a lagging
				// estimate measurably costs more than the decision errors it avoids.
				if (ok)
					for (int l = 0; l < wrake; l++) wh[l] = h2[l];
				raw_hist.clear();
				dec_hist.clear();
			}
			wc = (wc + 3 * nchips) % SCRAM_SEQ_N;
			sym += nchips;
		}
		if ((int)wllr.size() != depth) return false;
		g_span_end = g_span_start + sym * m_sps;

		cfg_out = cfg;
		cfg_out.bw = (Bw)m_bw;
		if (appd_llr_hook) appd_llr_hook(wllr.data(), (int)wllr.size());
		deinterleave_config(cfg_out);
		deinterleave_reset();
		depuncture_config(cfg_out);
		viterbi_config(cfg_out);
		for (FLT v : wllr) deinterleave_load(v);
		return true;
	}

	MConfig probe_cfg{};
	probe_cfg.bw = (Bw)m_bw;
	probe_cfg.wn = (Wn)wn;
	probe_cfg.ilen = (Ilen)ilen;
	probe_cfg.ck = cfg.ck;
	fcmplx probe[576], aprobe[576];
	if (create_mini_probe(probe_cfg, probe, aprobe) != K)
		return false;

	// Align the data grid so that the whole channel response is causal.  The sync
	// locks onto the strongest path; on a two-path channel that is sometimes the
	// delayed one, and the leading path then lands at negative lags where the causal
	// CIR estimator cannot see it.  The CIR fit residual is flat while both paths are
	// causal and rises once the leading path is pushed negative, so the alignment is
	// the first offset that fits well -- used only when the sync position itself does
	// not fit, which leaves an already-aligned grid (and a noiseless one) untouched.
	if (!cont) {
		const int maxoff = 10 * m_sps;            // covers 4.5 ms of delay spread
		std::vector<float> s2v((size_t)(maxoff + 1), 1e30f);
		fcmplx hv[EQ_MAX_TAPS];
		float best_s2 = 1e30f, e0 = 0;
		const int Lg = eq_cir_len(m_bw);
		const fcmplx *pr0 = (ilen == I_L && iinfo[m_bw][wn][I_L].n_frames == 1) ? aprobe : probe;
		for (int k = 0; k <= maxoff; k++) {
			std::vector<fcmplx> yv((size_t)K);
			float e = 0;
			for (int i = 0; i < K; i++) {
				yv[(size_t)i] = sym_at_d(pre_syms + i, bestd - (float)k);
				e += yv[(size_t)i].re * yv[(size_t)i].re + yv[(size_t)i].im * yv[(size_t)i].im;
			}
			if (k == 0) e0 = e;
			float s2 = 0;
			if (!eq_est_cir(yv.data(), pr0, K, Lg, hv, &s2)) continue;
			s2v[(size_t)k] = s2;
			if (s2 < best_s2) best_s2 = s2;
		}
		// A shift only matters when the sync position cannot fit the response at all
		// (residual well above the noise) and some other offset fits well.  Two conditions
		// have to hold.  First the estimate must be trustworthy: if even the best fit leaves
		// more than a per-cent of the received energy unexplained, the fit is dominated by
		// noise and the residual differences between offsets mean nothing -- that is what
		// made the grid jump by up to six samples on a noisy flat channel.  Second the
		// residual at the sync position must exceed the best fit by a measurable fraction of
		// the signal, not by a hair: with 8 free taps over ~25 rows the fit improves slightly
		// at any offset, and a shift of a fraction of a symbol is harmless while a shift of
		// whole symbols is not.
		if (e0 > 0 && best_s2 < 0.25f * e0) {
			const float thr = best_s2 + 1e-4f * e0;
			// best_s2 is a per-row residual while e0 is the total probe energy, so compare
			// them per symbol: the estimate is trustworthy only when the fit leaves well
			// under a per-cent of the symbol energy, which fails once noise dominates.
			int k_align = 0;
			if (best_s2 * (float)K < 0.01f * e0 && s2v[0] > thr) {
				for (int k = 2; k <= maxoff; k++)
					if (s2v[(size_t)k] <= thr) { k_align = k; break; }
			}
			if (getenv("APPDRX_DEBUG2"))
				fprintf(stderr, "  align: s2(0)=%.4g best=%.4g k=%d e0=%.4g\n", s2v[0], best_s2, k_align, e0);
			if (k_align > 0) {
				bestd -= (float)k_align;
				if (getenv("APPDRX_DEBUG"))
					fprintf(stderr, "appd_rx: grid aligned by -%d samples (%.1f symbols)\n",
					        k_align, (double)k_align / (double)m_sps);
			}
		}
	}

	// The reported start is the symbol grid's, not the preamble's: the next call's buffer
	// begins exactly at the sample this call reports as consumed, and a continuation
	// demodulates from that grid without a second search.
	g_span_start = bestp + bestph + (int)lroundf(bestd);
	g_span_end = g_span_start;

	if (getenv("APPDRX_DEBUG")) fprintf(stderr, "appd_rx: K=%d U=%d frames=%d n=%d depth=%d symsz=%d\n", K, U, frames, n, depth, bits_per_sym);
	const int long_frames = iinfo[m_bw][wn][I_L].n_frames;
	fcmplx *map = 0;
	int mapn = 0;
	switch (mode[wn]) {
	case M_BPSK:   map = symbol_map_8psk;  mapn = 8;   break;
	case M_QPSK:   map = symbol_map_8psk;  mapn = 8;   break;
	case M_8PSK:   map = symbol_map_8psk;  mapn = 8;   break;
	case M_16QAM:  map = symbol_map_16qam; mapn = 16;  break;
	case M_32QAM:  map = symbol_map_32qam; mapn = 32;  break;
	case M_64QAM:  map = symbol_map_64qam; mapn = 64;  break;
	case M_256QAM: map = symbol_map_256qam; mapn = 256; break;
	default: return false;
	}

	std::vector<FLT> llr;
	llr.reserve((size_t)depth);

	// The equaliser is opt-in until it has been validated on the flat-channel
	// regression; APPDRX_EQ=0 restores the one-tap path.
	const char *eqenv = getenv("APPDRX_EQ");
	const int  eqmode = (eqenv && *eqenv) ? atoi(eqenv) : 0;   // 0 off, 1 DFE, 2 block
	const bool eq_requested = eqmode != 0;

	// Optional second pass driven by the decoded payload (hard-information iteration).
	const char *itenv = getenv("APPDRX_EQITER");
	const int npass = (eq_requested && itenv && atoi(itenv) > 0) ? 2 : 1;

	// One preamble can be followed by several interleaver blocks.  Each block is a
	// fresh interleaver/deinterleaver ensemble, but the symbol timing and carrier state
	// carry straight on from the previous block -- there is no second search.
	const int maxblocks = (m_max_blocks > 0) ? m_max_blocks : 1;
	const int sym_limit = (len - bestp - 3) / m_sps + 1;
	int blocks_out = 0;
	for (int blk = 0; blk < maxblocks; blk++) {
	const int span_end_before = g_span_end;   // the previous block's end
	const int base_sym = pre_syms + blk * frames * (K + U);
	if (base_sym + frames * (K + U) > sym_limit) break;
	bool truncated = false;
	bool burst_lost = false;     // the probe says the transmission ended inside this block
	std::vector<fcmplx> prior((size_t)frames * (size_t)U, fcmplx{0, 0});
	std::vector<uint8_t> payload;
	// CIR at the previous frame's probe, for a three-point (quadratic) fit across the
	// block.  The channel can curve inside a 256-symbol block (1 Hz Doppler), and a
	// straight line through the two bounding probes leaves a residual that does not
	// shrink with SNR.
	fcmplx hprev[EQ_MAX_TAPS];

	for (int pass = 0; pass < npass; pass++) {
	const fcmplx *fprior = pass ? prior.data() : 0;
	llr.clear();
	int sym = base_sym;
	bool have_prev = false;
	// The three-probe fit pays off on the high-order QAM modes, whose decision
	// regions are tight enough for the model error to matter; on PSK it only adds
	// estimate noise, so it is the default for QAM and opt-out via APPDRX_EQTQ=0.
	const bool qam_mode = (mode[m_wn] == M_16QAM || mode[m_wn] == M_32QAM ||
	                       mode[m_wn] == M_64QAM || mode[m_wn] == M_256QAM);
	const bool tq = getenv("APPDRX_EQTQ") ? atoi(getenv("APPDRX_EQTQ")) != 0 : qam_mode;
	for (int f = 0; f < frames; f++) {
		if (sym + K + U > sym_limit) {
			if (blk == 0) return false;
			truncated = true;
			break;
		}

		const fcmplx *pr = (ilen == I_L && f == long_frames - 1) ? aprobe : probe;

		// The symbol timing can walk slowly across a long block (resampler phase,
		// filter group delay).  The probe is known, so measure the best fractional
		// sampling instant for this frame before demodulating it.
		float fd = bestd;
		// Known probe against the received symbols: on a continuing burst it is the only
		// evidence that the transmission is still there, so the first frame of a
		// continuation rejects a burst that has ended instead of decoding noise.
		float bn = -1.0f;
		{
			for (float d = bestd - 1.5f; d <= bestd + 1.5f; d += 0.05f) {
				fcmplx acc = {0, 0};
				float en = 0;
				for (int i = 0; i < K; i++) {
					fcmplx r = sym_at_d(sym + i, d);
					const fcmplx &e = pr[i];
					acc.re += r.re * e.re + r.im * e.im;
					acc.im += r.im * e.re - r.re * e.im;
					en += r.re * r.re + r.im * r.im;
				}
				float norm = en > 0 ? sqrtf(acc.re * acc.re + acc.im * acc.im) / sqrtf(en * (float)K) : 0;
				if (norm > bn) { bn = norm; fd = d; }
			}
			if (getenv("APPDRX_DEBUG")) fprintf(stderr, "appd_rx: frame %d timing %.3f (norm %.3f)\n", f, fd, bn);
			if (f == 0 && blk == 0 && getenv("APPDRX_T2")) {
				const int Lc = eq_cir_len(m_bw);
				fprintf(stderr, "appd_rx: probe fit");
				for (int sp = 1; sp <= 2; sp++) {
					for (int mult = 1; mult <= 2; mult++) {
						const int taps = Lc * mult;
						const double r = probe_model_residual(s, len, bestp, bestph, fd, sym,
						                                      K, pr, sp, taps);
						fprintf(stderr, "  %s(%d)=%.1f%%", sp == 1 ? "T" : "T/2",
						        taps, 100.0 * r);
					}
				}
				fprintf(stderr, "\n");
			}
			// The first block of a search is validated by the sync itself; every later
			// block -- and every continuation -- rests on the probe, so a burst that
			// ended here is recognised before any bits are emitted.
			if ((cont || blk > 0) && f == 0 && bn < 0.35f) {
				if (getenv("APPDRX_DEBUG"))
					fprintf(stderr, "appd_rx: burst lost before block %d (probe norm %.3f)\n",
					        blk + 1, bn);
				burst_lost = true;
				truncated = true;
				break;
			}
		}

		// Known probe samples at this frame's timing, and the one-tap estimate the
		// flat-channel path uses (also the fallback when the equaliser is off).
		fcmplx yp[576];
		fcmplx num = {0, 0};
		float den = 0;
		for (int i = 0; i < K; i++) {
			fcmplx r = sym_at_d(sym + i, fd);
			yp[i] = r;
			fcmplx c = cmul(r, cconj(pr[i]));
			num.re += c.re;
			num.im += c.im;
			den += pr[i].re * pr[i].re + pr[i].im * pr[i].im;
		}
		if (den <= 0) return false;
		if (getenv("APPDRX_DEBUG")) fprintf(stderr, "appd_rx: frame %d probe sym=%d den=%.3f\n", f, sym, den);
		fcmplx gain = { num.re / den, num.im / den };
		float g2 = gain.re * gain.re + gain.im * gain.im;
		if (g2 < 1e-12f) return false;

		// Channel estimate and MMSE-DFE design for this frame.
		bool eqon = eq_requested;
		int eqL = 0, eqNf = 0, eqNb = 0;
		fcmplx eh[EQ_MAX_TAPS], ew[EQ_MAX_TAPS], eb[EQ_MAX_TAPS];
		float esig2 = 0;
		if (eqon) {
			eqL = eq_cir_len(m_bw);
			if (getenv("APPDRX_EQL")) eqL = atoi(getenv("APPDRX_EQL"));
			float hthr = 2.5f;
			if (getenv("APPDRX_EQTH")) hthr = (float)atof(getenv("APPDRX_EQTH"));
			if (!estimate_cir_adaptive(yp, pr, K, eqL, eh, &esig2)) {
				eqon = false;
			} else {
				eq_threshold_cir(eh, eqL, esig2, K - eqL + 1, hthr);
				eqNf = eqL + 8;
				if (eqNf > EQ_MAX_TAPS) eqNf = EQ_MAX_TAPS;
				eqNb = eqL - 1;
				if (getenv("APPDRX_EQNF")) eqNf = atoi(getenv("APPDRX_EQNF"));
				if (getenv("APPDRX_EQNB")) eqNb = atoi(getenv("APPDRX_EQNB"));
				eq_dfe_design(eh, eqL, esig2, eqNf, eqNb, ew, eb);
			}
		}
		if (getenv("APPDRX_DEBUG") && f < 3) {
			fprintf(stderr, "appd_rx: frame %d eq=%d L=%d Nf=%d Nb=%d sig2=%.4f h0=%.3f\n",
			        f, (int)eqon, eqL, eqNf, eqNb, esig2, eqon ? eh[0].re : 0.0f);
			if (eqon) {
				fprintf(stderr, "  h:");
				for (int i = 0; i < eqL; i++) fprintf(stderr, " %.0f", eh[i].re);
				fprintf(stderr, "\n  w:");
				for (int i = 0; i < eqNf && i < 6; i++) fprintf(stderr, " %.3f,%.3f", ew[i].re, ew[i].im);
				fprintf(stderr, "\n  b:");
				for (int i = 0; i < eqNb && i < 6; i++) fprintf(stderr, " %.3f,%.3f", eb[i].re, eb[i].im);
				fprintf(stderr, "\n");
			}
		}

		sym += K;
		const size_t llr_frame_start = llr.size();
		std::vector<fcmplx> ds((size_t)U);
		for (int u = 0; u < U; u++) ds[(size_t)u] = sym_at_d(sym + u, fd);

		// Block mode: solve the whole data block at once from the estimated CIR,
		// using the next probe's first L-1 symbols to observe the block tail.
		std::vector<fcmplx> sblk;
		std::vector<double> svar;        // per-symbol posterior error variance
		bool blockon = eqon && eqmode == 2;
		// Per-symbol LLR weighting from the block solver's posterior variance: a
		// symbol the channel nulled is unreliable even when its slice looks close,
		// and the decoder has to see that.  Mode 1 keeps the frame's RMS
		// normalisation (shape only), mode 2 uses the absolute calibration.
		const int llrw = blockon && getenv("APPDRX_EQLW") ? atoi(getenv("APPDRX_EQLW")) : 0;
		// Time-varying channel: the probes at both ends of the block give the CIR at
		// its start and end, and the block is equalised with the interpolated CIR of
		// every sample.  This is the default; APPDRX_EQTV=0 keeps the constant-CIR
		// solver for comparison.
		const bool tv = blockon && (!getenv("APPDRX_EQTV") || atoi(getenv("APPDRX_EQTV")) != 0);
		fcmplx eh1[EQ_MAX_TAPS];
		bool have_h1 = false;
		std::vector<fcmplx> hm;
		if (blockon) {
			sblk.assign((size_t)U, fcmplx{0, 0});
			int M = U + eqL - 1;
			// Only the next data frame's probe follows this block; after the last
			// frame of the burst the samples are the block's own convolution tail.
			bool ext = (f + 1 < frames);
			if (sym + M > (len - bestp - 3) / m_sps + 1) { M = U; ext = false; }
			if (M < U) blockon = false;
			else {
				std::vector<fcmplx> yext((size_t)M);
				for (int m = 0; m < M; m++)
					yext[(size_t)m] = (m < U) ? ds[(size_t)m] : sym_at_d(sym + m, fd);
				// contribution of the preceding known probe
				for (int m = 0; m < eqL - 1 && m < M; m++)
					for (int l = m + 1; l < eqL; l++) {
						const fcmplx &t = pr[K + m - l];
						yext[(size_t)m].re -= eh[l].re * t.re - eh[l].im * t.im;
						yext[(size_t)m].im -= eh[l].re * t.im + eh[l].im * t.re;
					}
				// Second CIR estimate at the next frame's probe: the channel the data
				// sees moves between the two probes that bound the block.
				if (tv && ext) {
					const fcmplx *prn = (ilen == I_L && f + 1 == long_frames - 1) ? aprobe : probe;
					std::vector<fcmplx> yn((size_t)K);
					for (int i = 0; i < K; i++) yn[(size_t)i] = sym_at_d(sym + U + i, fd);
					float s2n = 0;
					if (eq_est_cir(yn.data(), prn, K, eqL, eh1, &s2n)) {
						float hthr = 2.5f;
						if (getenv("APPDRX_EQTH")) hthr = (float)atof(getenv("APPDRX_EQTH"));
						eq_threshold_cir(eh1, eqL, s2n, K - eqL + 1, hthr);
						have_h1 = true;
					}
				}
				// Phase/magnitude normalisation from the mini-probes: interpolate the
				// complex gain between this frame's probe and the next one, and remove it
				// from the block samples before the solve.  The equaliser then sees a
				// (near) unit-gain, zero-phase channel and only has to handle the ISI.
				fcmplx g0 = {0, 0}, g1 = {0, 0};
				bool pm = false;
				float pm0 = 1.0f;
				if (ext && !have_h1 && getenv("APPDRX_EQPM") && atoi(getenv("APPDRX_EQPM")) != 0) {
					std::vector<fcmplx> yn((size_t)K);
					for (int i = 0; i < K; i++) yn[(size_t)i] = sym_at_d(sym + U + i, fd);
					fcmplx hn[EQ_MAX_TAPS];
					float s2n = 0;
					const fcmplx *prn2 = (ilen == I_L && f + 1 == long_frames - 1) ? aprobe : probe;
					if (eq_est_cir(yn.data(), prn2, K, eqL, hn, &s2n)) {
						g0 = eh[0];
						g1 = hn[0];
						pm = true;
					}
				}
				// contribution of the following known probe
				if (ext) {
					const fcmplx *prn = (ilen == I_L && f + 1 == long_frames - 1) ? aprobe : probe;
					for (int m = U; m < M; m++) {
						int k = m - U;
						for (int l = 0; l <= k && l < eqL; l++) {
							const fcmplx &t = prn[k - l];
							// This probe sits at the end of the block, so subtract it with
							// the CIR estimated there, not the block-start one.
							const fcmplx &c = have_h1 ? eh1[l] : eh[l];
							yext[(size_t)m].re -= c.re * t.re - c.im * t.im;
							yext[(size_t)m].im -= c.re * t.im + c.im * t.re;
						}
					}
				}
				if (pm) {
					float a0 = g0.re * g0.re + g0.im * g0.im;
					if (a0 > 1e-20f) {
						for (int m = 0; m < M; m++) {
							float lam = (float)(m + 1) / (float)(U + 1);
							if (lam > 1.0f) lam = 1.0f;
							fcmplx g;
							g.re = g0.re + lam * (g1.re - g0.re);
							g.im = g0.im + lam * (g1.im - g0.im);
							float a = g.re * g.re + g.im * g.im;
							if (a < 1e-20f) continue;
							float cr = g.re / a, ci = -g.im / a;
							float re = yext[(size_t)m].re, im = yext[(size_t)m].im;
							yext[(size_t)m].re = re * cr - im * ci;
							yext[(size_t)m].im = re * ci + im * cr;
						}
						// Normalise the CIR by the same reference so the solver sees the
						// constellation in its nominal scale.
						pm0 = sqrtf(a0);
						fcmplx inv;
						inv.re = g0.re / a0;
						inv.im = -g0.im / a0;
						for (int l = 0; l < eqL; l++) eh[l] = cmul(eh[l], inv);
						if (getenv("APPDRX_DEBUG") && f < 2)
							fprintf(stderr, "appd_rx: pm norm |g0|=%.3f g1=%.3f,%.3f\n",
							        pm0, g1.re, g1.im);
					} else pm = false;
				}
				float s2 = esig2;
				if (getenv("APPDRX_EQSIG")) s2 *= (float)atof(getenv("APPDRX_EQSIG"));
				// Linear interpolation of the CIR between the probes: the probe
				// centres sit (K-1)/2 symbols outside the block at each end.
				if (have_h1) {
					hm.resize((size_t)M * eqL);
					const float span = (float)(U + K - 1);
					// Three-point Lagrange fit through the probes at t = -1, 0, +1,
					// where t is measured in probe spacings from this frame's probe.
					const float P = (float)(U + K);
					const float t0 = -0.5f * (float)(K - 1);
					for (int m = 0; m < M; m++) {
						if (tq && have_prev) {
							const float t = ((float)m - t0) / P;
							const float wm = 0.5f * t * (t - 1.0f);
							const float w0 = 1.0f - t * t;
							const float wp = 0.5f * t * (t + 1.0f);
							for (int l = 0; l < eqL; l++) {
								hm[(size_t)m * eqL + l].re = wm * hprev[l].re +
									w0 * eh[l].re + wp * eh1[l].re;
								hm[(size_t)m * eqL + l].im = wm * hprev[l].im +
									w0 * eh[l].im + wp * eh1[l].im;
							}
						} else {
							float lam = ((float)m + 0.5f * (float)(K - 1)) / span;
							if (lam < 0.0f) lam = 0.0f;
							if (lam > 1.0f) lam = 1.0f;
							for (int l = 0; l < eqL; l++) {
								hm[(size_t)m * eqL + l].re = eh[l].re + lam * (eh1[l].re - eh[l].re);
								hm[(size_t)m * eqL + l].im = eh[l].im + lam * (eh1[l].im - eh[l].im);
							}
						}
					}
				}
				auto solve_block = [&](const fcmplx *pri, float lam, fcmplx *out, double *var) {
					if (have_h1)
						return appd_eq_block_solve_tv(yext.data(), M, hm.data(), eqL, s2, out, U,
						                              pri, lam, 0, var);
					return appd_eq_block_solve(yext.data(), M, eh, eqL, s2, out, U, pri, lam, 0, var);
				};
				if (llrw) svar.assign((size_t)U, 0.0);
				blockon = solve_block(0, 0.0f, sblk.data(), llrw ? svar.data() : 0);
				// Decision-directed refinement: re-solve with the sliced symbols as a
				// prior mean.  This is the block SIC/DFE pass.
				// One decision-directed refinement pass by default: re-solve the block
				// with the sliced symbols as a prior mean.  With the time-varying CIR
				// the first pass is accurate enough for the decisions to help (it was
				// harmful with the earlier constant-CIR first pass).
				int nit = 1;
				if (getenv("APPDRX_EQIT")) nit = atoi(getenv("APPDRX_EQIT"));
				if (blockon && nit > 0 && !fprior) {
					std::vector<int> pnv((size_t)U);
					{
						int sc2 = 0;
						const int msk = (1 << bits_per_sym) - 1;
						for (int u = 0; u < U; u++) {
							const bool psk = (mode[wn] == M_BPSK || mode[wn] == M_QPSK || mode[wn] == M_8PSK);
							pnv[(size_t)u] = psk ? (scram_tab[sc2] & 7) : (scram_tab[sc2] & msk);
							sc2 = (sc2 + (psk ? 3 : bits_per_sym)) % SCRAM_SEQ_N;
						}
					}
					// Gate the refinement on the first pass's decision quality: a block
					// that sits in a deep fade slices mostly wrong, and a prior built from
					// those decisions reinforces the errors.  EVM^2 above 0.25 (EVM 50 %)
					// means the block is already an outage; leave it to the decoder.
					double ee = 0, es = 0;
					for (int u = 0; u < U; u++) {
						fcmplx dd = eq_decide(sblk[(size_t)u], wn, pnv[(size_t)u]);
						double dr = sblk[(size_t)u].re - dd.re, di = sblk[(size_t)u].im - dd.im;
						ee += dr * dr + di * di;
						es += (double)dd.re * dd.re + (double)dd.im * dd.im;
					}
					if (es > 0 && ee > 0.25 * es) nit = 0;
					std::vector<fcmplx> prior((size_t)U), sn((size_t)U);
					float lam = esig2 * 8.0f;
					if (getenv("APPDRX_EQLAM")) lam = esig2 * (float)atof(getenv("APPDRX_EQLAM"));
					for (int it = 0; it < nit; it++) {
						for (int u = 0; u < U; u++) prior[(size_t)u] = eq_decide(sblk[(size_t)u], wn, pnv[(size_t)u]);
						if (!solve_block(prior.data(), lam, sn.data(), 0))
							break;
						sblk.swap(sn);
					}
				}
				// Second pass: re-solve with the symbols re-encoded from the decoded
				// payload as a strong prior.
				if (blockon && fprior) {
					std::vector<fcmplx> op((size_t)U), sn2((size_t)U);
					for (int u = 0; u < U; u++) op[(size_t)u] = fprior[(size_t)f * U + u];
					float ilam = 1.0f;
					if (getenv("APPDRX_EQILAM")) ilam = (float)atof(getenv("APPDRX_EQILAM"));
					if (solve_block(op.data(), s2 * ilam, sn2.data(), 0))
						sblk.swap(sn2);
				} else
				// Oracle test: re-solve with the true transmitted symbols as a strong
				// prior.  This bounds the gain that decoder feedback could provide.
				if (blockon && getenv("APPDRX_EQORACLE") && appd_oracle_hook) {
					std::vector<fcmplx> op((size_t)U), sn2((size_t)U);
					for (int u = 0; u < U; u++) op[(size_t)u] = appd_oracle_hook(f, u);
					if (solve_block(op.data(), s2 * 100.0f, sn2.data(), 0)) {
						sblk.swap(sn2);
					}
				}
				// MMSE shrinkage compensation: the linear MMSE estimate is biased
				// towards zero by alpha = 1 - C_ii, where C is the posterior error
				// covariance.  Estimate alpha from the block residual and un-bias the
				// symbols so the slicer sees the true constellation scale.
				if (blockon && getenv("APPDRX_EQB") && atoi(getenv("APPDRX_EQB")) != 0) {
					double e = 0;
					int cnt = 0;
					for (int m = 0; m < M; m++) {
						fcmplx acc = {0, 0};
						for (int l = 0; l < eqL; l++) {
							int j = m - l;
							if (j < 0 || j >= U) continue;
							const fcmplx &c = have_h1 ? hm[(size_t)m * eqL + l] : eh[l];
							acc.re += c.re * sblk[(size_t)j].re - c.im * sblk[(size_t)j].im;
							acc.im += c.re * sblk[(size_t)j].im + c.im * sblk[(size_t)j].re;
						}
						float dr = yext[(size_t)m].re - acc.re;
						float di = yext[(size_t)m].im - acc.im;
						e += (double)dr * dr + (double)di * di;
						cnt++;
					}
					float res = cnt > 0 ? (float)(e / cnt) : 0.0f;
					float alpha = 1.0f - res;
					if (alpha < 0.2f) alpha = 0.2f;
					if (alpha > 1.0f) alpha = 1.0f;
					for (int u = 0; u < U; u++) {
						sblk[(size_t)u].re /= alpha;
						sblk[(size_t)u].im /= alpha;
					}
					if (getenv("APPDRX_DEBUG") && f < 2)
						fprintf(stderr, "appd_rx: bias comp res=%.3f alpha=%.3f\n", res, alpha);
				}
			}
			if (getenv("APPDRX_DEBUG") && f < 3)
				fprintf(stderr, "appd_rx: block f=%d ok=%d L=%d sig2=%.3g\n", f, (int)blockon, eqL, esig2);
		}
		// Remember this probe's CIR as the previous point for the next block.
		if (eqon && eqL > 0) {
			for (int l = 0; l < eqL; l++) hprev[l] = eh[l];
			have_prev = true;
		}

		std::vector<fcmplx> dec;
		dec.reserve((size_t)U);
		float th = 0.0f;      // residual carrier phase tracked on the equalised symbols
		int sc = 0;
		const int mask = (1 << bits_per_sym) - 1;
		for (int u = 0; u < U; u++) {
			const bool pskmode = (mode[wn] == M_BPSK || mode[wn] == M_QPSK || mode[wn] == M_8PSK);
			const int pn = pskmode ? (scram_tab[sc] & 7) : (scram_tab[sc] & mask);
			fcmplx z;
			if (eqon) {
				fcmplx acc;
				if (blockon) {
					acc = sblk[(size_t)u];
				} else {
					acc.re = 0;
					acc.im = 0;
					for (int j = 0; j < eqNf; j++) {
						int t = u - j;
						const fcmplx &r = (t >= 0) ? ds[(size_t)t] : yp[K + t];
						acc.re += ew[j].re * r.re + ew[j].im * r.im;
						acc.im += ew[j].re * r.im - ew[j].im * r.re;
					}
					for (int k = 0; k < eqNb; k++) {
						int t = u - 1 - k;
						const fcmplx &dprev = (t >= 0) ? dec[(size_t)t] : pr[K + t];
						acc.re -= eb[k].re * dprev.re + eb[k].im * dprev.im;
						acc.im -= eb[k].re * dprev.im - eb[k].im * dprev.re;
					}
				}
				float cph = cosf(-th), sph = sinf(-th);
				z.re = acc.re * cph - acc.im * sph;
				z.im = acc.re * sph + acc.im * cph;
				fcmplx dp = eq_decide(z, wn, pn);
				float dp2 = dp.re * dp.re + dp.im * dp.im;
				// Residual phase tracking, decision directed.  The block already carries
				// the phase measured at the probe at each end of it, interpolated across
				// the data, so the loop only has to absorb what changes inside the frame.
				// A large gain random-walks on decision errors -- 0.1 turned a flat 256QAM
				// channel's 1.8e-3 into 2.4e-2, because a few per cent of decision error on
				// a 256QAM symbol is a large phase step -- while 0.02 halves the block error
				// rate on the 2 ms/1 Hz fading channel and leaves 256QAM where it was.
				// APPDRX_EQPH overrides it for experiments.
				const float beta = (getenv("APPDRX_EQPH") && atof(getenv("APPDRX_EQPH")) >= 0) ? (float)atof(getenv("APPDRX_EQPH")) : 0.02f;
				float perr = dp2 > 0 ? (z.im * dp.re - z.re * dp.im) / dp2 : 0.0f;
				if (dp2 > 0) th += beta * perr;
				if (th > 1.2f) th = 1.2f;
				if (th < -1.2f) th = -1.2f;
				dec.push_back(dp);
			} else {
				fcmplx r = ds[(size_t)u];
				z = cmul(r, cconj(gain));
				z.re /= g2;
				z.im /= g2;
			}
			if (appd_z_hook) appd_z_hook(z);
			if (getenv("APPDRX_ERRSTAT") && appd_oracle_hook && eqon) {
				fcmplx truth = appd_oracle_hook(f, u);
				double dr = z.re - truth.re, di = z.im - truth.im;
				double a = (double)truth.re * truth.re + (double)truth.im * truth.im;
				if (a > 1e-12) {
					int b = u * 8 / U;
					g_evm_s[b] += (dr * dr + di * di) / a;
					g_evm_c[b]++;
					g_evm_zt_re[b] += (double)z.re * truth.re + (double)z.im * truth.im;
					g_evm_zt_im[b] += (double)z.im * truth.re - (double)z.re * truth.im;
					g_evm_tt[b] += a;
					g_evm_zz[b] += (double)z.re * z.re + (double)z.im * z.im;
				}
			}
			int idx = nearest(z, map, mapn);
			if (getenv("APPDRX_DEBUG") && ((f == 0 && u < 6) || (f == 3 && u >= 30 && u < 37))) {
				float gi = (float)(bestp + m_sps * (sym + u) + bestph) + bestd;
				fcmplx rr = interp(s, len, gi);
				fprintf(stderr, "appd_rx: u=%d idxraw=%.2f raw %.3f %.3f z %.3f %.3f idx=%d pn=%d\n",
				        u, gi, rr.re, rr.im, z.re, z.im, idx, pn);
			}
			const size_t l0 = llr.size();
			demod_soft(z, wn, pn, llr);
			if (llrw && u < (int)svar.size()) {
				const double vv = svar[(size_t)u];
				if (vv > 1e-9) {
					double g = 1.0 / vv;
					if (g > 1e4) g = 1e4;    // a very clean symbol must not swamp the block
					for (size_t i = l0; i < llr.size(); i++) llr[i] *= (FLT)g;
				}
			}
			sc = (sc + (pskmode ? 3 : bits_per_sym)) % SCRAM_SEQ_N;
		}
		// Normalise the frame's soft values: the equalised noise level changes with
		// the fading gain, and an unnormalised LLR scale lets strong frames dominate
		// the decoder's path metrics.  The per-symbol weighting above already carries
		// the absolute calibration, so it is skipped there.
		if (eqon && llrw != 2) {
			double p = 0;
			size_t cnt = llr.size() - llr_frame_start;
			for (size_t i = llr_frame_start; i < llr.size(); i++)
				p += (double)llr[i] * llr[i];
			if (cnt > 0 && p > 0) {
				double rms = sqrt(p / (double)cnt);
				if (rms > 1e-6) {
					float g = (float)(3.0 / rms);
					for (size_t i = llr_frame_start; i < llr.size(); i++) llr[i] *= g;
				}
			}
		}
		sym += U;
		// The end of the last decoded frame, in samples of the supplied stream.
		g_span_end = g_span_start + sym * m_sps;
	}
	// The probe said the transmission ended inside this block: stop the block loop and
	// keep the blocks that did decode.
	if (burst_lost) break;

	if ((int)llr.size() != depth) {
		if (getenv("APPDRX_DEBUG")) fprintf(stderr, "appd_rx: llr=%zu depth=%d\n", llr.size(), depth);
		return false;
	}

	cfg_out = cfg;
	cfg_out.bw = (Bw)m_bw;
	bits_out = 0;
	{
		const char *ls = getenv("APPDRX_LLRSCALE");
		if (ls && *ls) {
			float g = (float)atof(ls);
			for (FLT &v : llr) v *= g;
		}
	}
	if (appd_llr_hook && pass + 1 == npass) appd_llr_hook(llr.data(), (int)llr.size());

	deinterleave_config(cfg_out);
	deinterleave_reset();
	depuncture_config(cfg_out);
	viterbi_config(cfg_out);
	if (pass + 1 < npass) {
		void (*prev)(const uint8_t *, int) = modem_get_output_hook();
		payload.clear();
		g_capture = &payload;
		modem_set_output_hook(capture_payload);
		for (FLT v : llr)
			deinterleave_load(v);
		modem_set_output_hook(prev);
		g_capture = 0;
		if (!eq_reencode(cfg, payload, prior, U, frames))
			return false;
		if (getenv("APPDRX_DEBUG")) {
			fprintf(stderr, "  reenc payload %zu bytes, prior:", payload.size());
			for (int i = 0; i < 4; i++) fprintf(stderr, " %.2f,%.2f", prior[(size_t)i].re, prior[(size_t)i].im);
			fprintf(stderr, "\n");
		}
	} else {
		for (FLT v : llr)
			deinterleave_load(v);
	}
	} // pass
	if (getenv("APPDRX_ERRSTAT")) {
		fprintf(stderr, "appd_rx: EVM rms per block eighth:");
		for (int b = 0; b < 8; b++)
			fprintf(stderr, " %s%.1f%%", b ? " " : "",
			        g_evm_c[b] ? 100.0 * sqrt(g_evm_s[b] / (double)g_evm_c[b]) : 0.0);
		fprintf(stderr, "  (n=%ld)\n", g_evm_c[0]);
		fprintf(stderr, "appd_rx: EVM after a best-fit gain/phase:");
		for (int b = 0; b < 8; b++) {
			double e = 0;
			if (g_evm_zz[b] > 0) {
				const double zt2 = g_evm_zt_re[b] * g_evm_zt_re[b] + g_evm_zt_im[b] * g_evm_zt_im[b];
				const double rem = g_evm_zz[b] - (g_evm_tt[b] > 0 ? zt2 / g_evm_tt[b] : 0);
				e = rem > 0 ? 100.0 * sqrt(rem / g_evm_zz[b]) : 0;
			}
			fprintf(stderr, " %s%.1f%%", b ? " " : "", e);
		}
		fprintf(stderr, "\n");
		for (int b = 0; b < 8; b++) {
			g_evm_s[b] = 0; g_evm_c[b] = 0;
			g_evm_zt_re[b] = g_evm_zt_im[b] = g_evm_tt[b] = g_evm_zz[b] = 0;
		}
	}
	if (truncated) {
		if (blocks_out == 0) return false;
		// The buffer ended inside a block: hand the caller the end of the last whole one
		// so its next buffer starts on a block boundary.
		g_span_end = span_end_before;
		break;
	}
	blocks_out++;
	} // blk
	bits_out = n * blocks_out;
	if (blocks_out > 0) {
		g_cont.armed = true;
		g_cont.bw = m_bw;
		g_cont.wn = wn;
		g_cont.ilen = ilen;
		g_cont.ck = cfg.ck;
		// A continuation buffer starts at the reported consumed sample, so its fractional
		// timing is measured from there.  A search reports the rounded symbol time as its
		// start, so only the remainder of its fraction carries into the next buffer.
		g_cont.bestd = cont ? bestd : bestd - (float)lroundf(bestd);
		g_cont.w_cfo = w_cfo;
		g_cont.derot = derot;
		g_cont.sym_base = sym_base + (double)(g_span_end - g_span_start) / (double)m_sps;
		g_cont.block_samples = g_last_block_samples;
	}
	if (getenv("APPDRX_DEBUG")) fprintf(stderr, "appd_rx: decoded %d block(s)\n", blocks_out);
	return blocks_out > 0;
}

// Where the last call's search locked, in samples of the supplied stream, even when the
// decode then failed (0 when no preamble was found).  A caller keeps its buffer from there
// and waits for the rest of the block instead of searching again.
int appd_rx_last_sync(void)
{
	return g_last_sync;
}

// As appd_rx_process(), also reporting where the decode started and how many samples it
// consumed.  A streaming caller advances its buffer to consumed_samples.
bool appd_rx_process_ex(const fcmplx *s, int len, MConfig &cfg_out, int &bits_out,
                        int &start_sample, int &consumed_samples)
{
	g_last_sync = 0;
	g_span_start = 0;
	g_span_end = 0;
	const bool ok = appd_rx_process_impl(s, len, cfg_out, bits_out, false);
	start_sample = g_span_start;
	consumed_samples = g_span_end;
	return ok;
}

// Decode one burst from the supplied symbol-rate stream: find the preamble, read the mode,
// equalise and decode up to appd_rx_set_max_blocks() interleaver blocks, leaving continuation
// state for the next block.  Returns false when nothing decoded; see appd_rx_last_sync() for
// where a search locked and appd_rx_last_block_samples() for the block size it expected.
bool appd_rx_process(const fcmplx *s, int len, MConfig &cfg_out, int &bits_out)
{
	return appd_rx_process_impl(s, len, cfg_out, bits_out, false);
}

// Decode the block that continues the armed burst; the buffer starts at the previous
// successful call's consumed_samples.
bool appd_rx_process_cont_ex(const fcmplx *s, int len, MConfig &cfg_out, int &bits_out,
                             int &start_sample, int &consumed_samples)
{
	g_last_sync = 0;
	g_span_start = 0;
	g_span_end = 0;
	const bool ok = appd_rx_process_impl(s, len, cfg_out, bits_out, true);
	start_sample = g_span_start;
	consumed_samples = g_span_end;
	return ok;
}
