#include "stdafx.h"
#include "mdefs.h"
#include "tables.h"
#include "fft.h"

Fft m_fft;
int m_frame_count;
int m_probe_length;
int m_body_length;
int m_fft_size;

typedef struct {
	double re;
	double im;
}dcmplx;
//
// Complex manipulation functions
//
inline dcmplx cneg(dcmplx a) {
	a.im = -a.im;
	a.re = -a.re;
	return a;
}

inline dcmplx cconj(dcmplx a) {
	a.im = -a.im;
	return a;
}

inline dcmplx cadd(dcmplx a, dcmplx b) {
	dcmplx t;
	t.re = a.re + b.re;
	t.im = a.im + b.im;
	return t;
}
inline dcmplx cmul(dcmplx a, dcmplx b) {
	dcmplx t;
	t.re = a.re*b.re - a.im*b.im;
	t.im = a.re*b.im + b.re*a.im;
	return t;
}
inline double csqd(dcmplx a) {
	double b;
	b = a.re*a.re + a.im*a.im;
	return b;
}
inline dcmplx cmul(dcmplx a, double b) {
	a.re = a.re*b;
	a.im = a.im*b;
	return a;
}
inline dcmplx cdiv(dcmplx a, dcmplx b) {
	dcmplx t = cmul(a, cconj(b));
	b.re = b.re*b.re + b.im*b.im;
	t.re = t.re / b.re;
	t.im = t.im / b.re;
	return t;
}
inline dcmplx cdiv(dcmplx a, double b) {
	a.re = a.re / b;
	a.im = a.im / b;
	return a;
}

void complex_durbin(dcmplx *r, dcmplx *a, dcmplx *k, int n)
{
	int    i, j;
	dcmplx alpha, error;
	double v;

	a[0]  = { 1.0,0 };

	k[0]  = cneg(cdiv(r[1], r[0]));
	v     = 1.0 - csqd(k[0]);
	alpha = cmul(r[0], v);
	a[1]  = k[0];

	for (i = 2; i <= n; i++)
	{
		error = { 0.0,0.0 };// Zero it

		for (j = 1; j <= i; j++) error = cadd(error, cmul(a[j - 1], r[i - j + 1]));

		k[i - 1] = cneg(cdiv(error, alpha));
		v        = 1.0 - csqd(k[i - 1]);
		alpha    = cmul(alpha, v);
		a[i]     = k[i - 1];

		for (j = 2; j <= i; j++) a[j - 1] = cadd(a[j - 1], cmul(k[i - 1], cconj(a[i - j + 1])));
	}
}

void rx_equal_new_frame(fcmplx *probe, fcmplx *symbols) {

}

//
// Externally visible
//
void rx_equal_config(MConfig cfg) {
	m_frame_count  = 0;
	m_probe_length = ksym[cfg.bw][cfg.wn];
	m_fft_size     = m_fft.fit(m_probe_length * 2);
	m_fft.size(m_fft_size);
	m_body_length  = usym[cfg.bw][cfg.wn];
}
void rx_equal_frame(fcmplx *frame) {

}
