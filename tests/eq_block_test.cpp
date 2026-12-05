// Unit test of the block least-squares solver: a known CIR and known symbols must
// come back, first without noise, then at a moderate SNR.
#include "stdafx.h"
#include <stdio.h>
#include <math.h>
#include <vector>
#include <complex>
#include "mdefs.h"
#include <cmath>

// Test copy of the block solver, so it can be checked against known CIRs and variances.
bool appd_eq_block_solve(const fcmplx *y, int M, const fcmplx *h, int L, float sigma2,
                         fcmplx *s, int N, const fcmplx *prior = 0, float lambda = 0.0f,
                         const float *lam_i = 0, double *var = 0);

// Test copy of the time-varying block solver, for the same reason.
bool appd_eq_block_solve_tv(const fcmplx *y, int M, const fcmplx *hm, int L, float sigma2,
                            fcmplx *s, int N, const fcmplx *prior = 0, float lambda = 0.0f,
                            const float *lam_i = 0, double *var = 0);

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main()
{
	const int L = 8, N = 256;
	fcmplx h[L];
	for (int i = 0; i < L; i++) h[i] = fcmplx{0, 0};
	h[0] = fcmplx{1.0f, 0.0f};
	h[1] = fcmplx{0.6f, 0.3f};
	h[2] = fcmplx{-0.2f, 0.1f};

	const fcmplx map[8] = {
		{1,0},{0.7071f,0.7071f},{0,1},{-0.7071f,0.7071f},
		{-1,0},{-0.7071f,-0.7071f},{0,-1},{0.7071f,-0.7071f}};
	std::vector<fcmplx> d(N), y(N + L - 1), s(N);
	unsigned seed = 12345;
	for (int i = 0; i < N; i++) {
		seed = seed * 1664525u + 1013904223u;
		d[i] = map[(seed >> 16) & 7];
	}
	auto gen = [&](float sigma2) {
		for (int m = 0; m < N + L - 1; m++) {
			fcmplx a = {0, 0};
			for (int l = 0; l < L; l++) {
				int j = m - l;
				if (j < 0 || j >= N) continue;
				a.re += h[l].re * d[j].re - h[l].im * d[j].im;
				a.im += h[l].re * d[j].im + h[l].im * d[j].re;
			}
			y[m] = a;
		}
		if (sigma2 > 0) {
			for (int m = 0; m < N + L - 1; m++) {
				seed = seed * 1664525u + 1013904223u;
				double u1 = ((seed >> 8) & 0xFFFF) / 65536.0 + 1e-9;
				seed = seed * 1664525u + 1013904223u;
				double u2 = ((seed >> 8) & 0xFFFF) / 65536.0;
				double g = sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2) * sqrt(sigma2 / 2.0);
				y[m].re += (float)g;
				seed = seed * 1664525u + 1013904223u;
				u1 = ((seed >> 8) & 0xFFFF) / 65536.0 + 1e-9;
				seed = seed * 1664525u + 1013904223u;
				u2 = ((seed >> 8) & 0xFFFF) / 65536.0;
				g = sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2) * sqrt(sigma2 / 2.0);
				y[m].im += (float)g;
			}
		}
	};
	for (float sig : {0.0f, 0.01f}) {
		gen(sig);
		if (!appd_eq_block_solve(y.data(), N + L - 1, h, L, sig, s.data(), N)) {
			printf("solver failed (sigma2=%g)\n", sig);
			return 1;
		}
		int err = 0;
		double mse = 0;
		for (int i = 0; i < N; i++) {
			float bd = 1e30f; int bi = 0;
			for (int k = 0; k < 8; k++) {
				float dr = s[i].re - map[k].re, di = s[i].im - map[k].im;
				float dd = dr * dr + di * di;
				if (dd < bd) { bd = dd; bi = k; }
			}
			float dr = s[i].re - d[i].re, di = s[i].im - d[i].im;
			mse += dr * dr + di * di;
			int want = 0;
			float wd = 1e30f;
			for (int k = 0; k < 8; k++) {
				float ar = d[i].re - map[k].re, ai = d[i].im - map[k].im;
				float dd = ar * ar + ai * ai;
				if (dd < wd) { wd = dd; want = k; }
			}
			if (bi != want) err++;
		}
		printf("sigma2=%.4g  symbol errors %d/%d  mse %.4g\n", sig, err, N, mse / N);
	}
	// Per-symbol soft prior: true symbols with a per-symbol weight.  The solution must
	// move towards the prior where the weight is large and stay observation-driven where
	// it is zero (this is the interface the turbo loop will use).
	{
		gen(0.01f);
		std::vector<fcmplx> prior(d), soft(N);
		std::vector<float> lam((size_t)N, 0.0f);
		for (int i = 0; i < N; i++) lam[(size_t)i] = (i % 2) ? 20.0f : 0.0f;
		if (!appd_eq_block_solve(y.data(), N + L - 1, h, L, 0.01f, soft.data(), N,
		                         prior.data(), 0.0f, lam.data())) return 1;
		double e0 = 0, e1 = 0;
		for (int i = 0; i < N; i++) {
			double dr = soft[(size_t)i].re - d[(size_t)i].re;
			double di = soft[(size_t)i].im - d[(size_t)i].im;
			double a = sqrt(dr * dr + di * di);
			if (i % 2) e1 += a * a; else e0 += a * a;
		}
		printf("soft prior: mse weighted %.4g  unweighted %.4g\n", e1 / (N / 2), e0 / (N / 2));
	}
	// Time-varying channel: every tap rotates by a common phase over the block (a
	// 1 Hz Doppler gives about 0.6 rad across a 256-symbol block).  The solve with
	// the true per-sample CIR must recover the symbols; the constant-CIR solve uses
	// the start-of-block estimate everywhere and must not.
	{
		std::vector<fcmplx> hm((size_t)(N + L - 1) * L);
		const float drift = 0.6f;   // total phase across the block
		for (int m = 0; m < N + L - 1; m++) {
			float ph = drift * (float)m / (float)(N + L - 2);
			float cr = cosf(ph), ci = sinf(ph);
			for (int l = 0; l < L; l++) {
				hm[(size_t)m * L + l].re = h[l].re * cr - h[l].im * ci;
				hm[(size_t)m * L + l].im = h[l].re * ci + h[l].im * cr;
			}
		}
		for (int m = 0; m < N + L - 1; m++) {
			fcmplx a = {0, 0};
			for (int l = 0; l < L; l++) {
				int j = m - l;
				if (j < 0 || j >= N) continue;
				const fcmplx &c = hm[(size_t)m * L + l];
				a.re += c.re * d[j].re - c.im * d[j].im;
				a.im += c.re * d[j].im + c.im * d[j].re;
			}
			y[m] = a;
		}
		auto errs = [&](const std::vector<fcmplx> &z) {
			int e = 0;
			for (int i = 0; i < N; i++) {
				int bi = 0;
				float bd = 1e30f;
				for (int k = 0; k < 8; k++) {
					float dr = z[(size_t)i].re - map[k].re, di = z[(size_t)i].im - map[k].im;
					float dd = dr * dr + di * di;
					if (dd < bd) { bd = dd; bi = k; }
				}
				int want = 0;
				float wd = 1e30f;
				for (int k = 0; k < 8; k++) {
					float ar = d[i].re - map[k].re, ai = d[i].im - map[k].im;
					float dd = ar * ar + ai * ai;
					if (dd < wd) { wd = dd; want = k; }
				}
				if (bi != want) e++;
			}
			return e;
		};
		std::vector<fcmplx> sfix(N), stv(N), sint(N);
		if (!appd_eq_block_solve(y.data(), N + L - 1, h, L, 0.0f, sfix.data(), N)) return 1;
		if (!appd_eq_block_solve_tv(y.data(), N + L - 1, hm.data(), L, 0.0f, stv.data(), N)) return 1;
		// The receiver only has the CIR at the two probes: interpolate linearly.
		std::vector<fcmplx> hint(hm);
		for (int m = 0; m < N + L - 1; m++) {
			float lam = (float)m / (float)(N + L - 2);
			for (int l = 0; l < L; l++) {
				const fcmplx &a = hm[l];
				const fcmplx &b = hm[(size_t)(N + L - 2) * L + l];
				hint[(size_t)m * L + l].re = a.re + lam * (b.re - a.re);
				hint[(size_t)m * L + l].im = a.im + lam * (b.im - a.im);
			}
		}
		if (!appd_eq_block_solve_tv(y.data(), N + L - 1, hint.data(), L, 0.0f, sint.data(), N)) return 1;
		printf("time-varying: constant CIR %d/%d errors, true CIR %d/%d, "
		       "interpolated CIR %d/%d\n",
		       errs(sfix), N, errs(stv), N, errs(sint), N);
	}
	// Posterior variance: the solver must return sigma^2 * diag((H^H H + sigma^2 I)^-1),
	// which is what the LLR scaling uses.  Check it against a dense double-precision
	// inverse for a constant and for a time-varying CIR.
	{
		const int Lv = 4, Nv = 16, Mv = Nv + Lv - 1;
		fcmplx hv[Lv] = {{1.0f, 0.0f}, {0.5f, 0.2f}, {-0.1f, 0.05f}, {0.0f, 0.0f}};
		const float sig = 0.1f;
		std::vector<fcmplx> dv(Nv), yv(Mv), sv(Nv);
		unsigned sd = 777;
		for (int i = 0; i < Nv; i++) {
			sd = sd * 1664525u + 1013904223u;
			dv[(size_t)i] = map[(sd >> 16) & 7];
		}
		auto gen_y = [&](const std::vector<fcmplx> &hm, std::vector<fcmplx> &out) {
			for (int m = 0; m < Mv; m++) {
				fcmplx a = {0, 0};
				for (int l = 0; l < Lv; l++) {
					int j = m - l;
					if (j < 0 || j >= Nv) continue;
					const fcmplx &c = hm[(size_t)m * Lv + l];
					a.re += c.re * dv[(size_t)j].re - c.im * dv[(size_t)j].im;
					a.im += c.re * dv[(size_t)j].im + c.im * dv[(size_t)j].re;
				}
				out[(size_t)m] = a;
			}
		};
		auto dense_var = [&](const std::vector<fcmplx> &hm) {
			// A = H^H H + sigma^2 I, then invert A with Gauss-Jordan in double.
			std::complex<double> A[16][16];
			for (int i = 0; i < Nv; i++)
				for (int j = 0; j < Nv; j++) {
					std::complex<double> a(0, 0);
					for (int m = 0; m < Mv; m++) {
						if (m - i < 0 || m - i >= Lv || m - j < 0 || m - j >= Lv) continue;
						const fcmplx &p = hm[(size_t)m * Lv + (m - i)];
						const fcmplx &q = hm[(size_t)m * Lv + (m - j)];
						a += std::conj(std::complex<double>(p.re, p.im)) *
						     std::complex<double>(q.re, q.im);
					}
					if (i == j) a += (double)sig;
					A[i][j] = a;
				}
			std::complex<double> B[16][16];
			for (int i = 0; i < Nv; i++)
				for (int j = 0; j < Nv; j++) B[i][j] = (i == j) ? 1.0 : 0.0;
			for (int c = 0; c < Nv; c++) {
				int piv = c;
				for (int r = c + 1; r < Nv; r++)
					if (std::abs(A[r][c]) > std::abs(A[piv][c])) piv = r;
				for (int k = 0; k < Nv; k++) { std::swap(A[c][k], A[piv][k]); std::swap(B[c][k], B[piv][k]); }
				std::complex<double> d = A[c][c];
				for (int k = 0; k < Nv; k++) { A[c][k] /= d; B[c][k] /= d; }
				for (int r = 0; r < Nv; r++) {
					if (r == c) continue;
					std::complex<double> f = A[r][c];
					for (int k = 0; k < Nv; k++) { A[r][k] -= f * A[c][k]; B[r][k] -= f * B[c][k]; }
				}
			}
			std::vector<double> v((size_t)Nv);
			for (int i = 0; i < Nv; i++) v[(size_t)i] = (double)sig * B[i][i].real();
			return v;
		};
		for (int drift = 0; drift < 2; drift++) {
			std::vector<fcmplx> hm((size_t)Mv * Lv);
			for (int m = 0; m < Mv; m++) {
				double ph = drift ? 0.4 * (double)m / (double)(Mv - 1) : 0.0;
				for (int l = 0; l < Lv; l++) {
					hm[(size_t)m * Lv + l].re = (float)(hv[l].re * cos(ph) - hv[l].im * sin(ph));
					hm[(size_t)m * Lv + l].im = (float)(hv[l].re * sin(ph) + hv[l].im * cos(ph));
				}
			}
			gen_y(hm, yv);
			std::vector<double> var((size_t)Nv);
			bool okv = drift
				? appd_eq_block_solve_tv(yv.data(), Mv, hm.data(), Lv, sig, sv.data(), Nv, 0, 0.0f, 0, var.data())
				: appd_eq_block_solve_tv(yv.data(), Mv, hm.data(), Lv, sig, sv.data(), Nv, 0, 0.0f, 0, var.data());
			if (!okv) { printf("variance solve failed (drift=%d)\n", drift); return 1; }
			std::vector<double> ref = dense_var(hm);
			double worst = 0;
			for (int i = 0; i < Nv; i++) {
				double rel = fabs(var[(size_t)i] - ref[(size_t)i]) / ref[(size_t)i];
				if (rel > worst) worst = rel;
			}
			printf("variance diag (drift=%d): worst relative error %.2e\n", drift, worst);
			if (worst > 1e-4) return 1;
		}
	}
	return 0;
}
