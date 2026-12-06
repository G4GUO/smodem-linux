// SIMULATION SUPPORT -- not used by the receiver or the transmitter.
//
// A radix-2 complex FFT used only by the channel simulator (hfchan.cpp) in the tests.
// See LEGACY.md.
#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include "fft.h"

#define FFT_SIZE 18

static const int ptab[18] = { 1,2,4,8,16,32,64,128,256,512,1024,2048,4096,8192,16384,32768,65536,131072 };


//
// Hamming Window creation
//

void Fft::make_ham(float *in, int length)
{
	for (int i = 0; i<length; i++) in[i] = (float)(0.54 + 0.46*cos((i - length / 2.0)*M_PI / length));
}

//
// Bit reverse function
//

int Fft::ibitr(int j, int nu)
{
	int j1, j2, i, k;

	j1 = j;
	k = 0;

	for (i = 0; i<nu; i++)
	{
		j2 = j1 / 2;
		k = (k * 2) + (j1 - (2 * j2));
		j1 = j2;
	}
	return k;
}
/////////////////////////////////////////////////////////////////////////////////////////////
//
// General purpose FFT functions
//
/////////////////////////////////////////////////////////////////////////////////////////////

//
// Create the variables and twiddle tables needed
//

int Fft::size(int size)
{
	int i;

	m_np = 0;

	for (i = 0; i < 100; i++)
	{
		if (pow(2.0, i) == size)
		{
			m_np = i;
			break;
		}
	}

	if (m_np != 0)
	{
		if (m_c_twiddle != NULL) delete m_c_twiddle;
		if (m_s_twiddle != NULL) delete m_s_twiddle;
		if (m_br_lookup != NULL) delete m_br_lookup;
		//
		// Use FFT
		//
		m_n2 = size / 2;
		m_c_twiddle = new float[size];
		m_s_twiddle = new float[size];
		m_br_lookup = new int[size];

		for (i = 0; i < size; i++)
		{
			m_br_lookup[i] = ibitr(i, m_np);
			m_c_twiddle[i] = (float)cos(2.0*M_PI*i / size);
			m_s_twiddle[i] = (float)sin(2.0*M_PI*i / size);
		}
		m_n = size;
	}
	else
	{
		// Use DFT
		m_n = 0;
		return -1;
	}
	return 0;
}

// The transform size currently configured.
int Fft::size(void)
{
	return m_n;
}

// Smallest supported power-of-two transform size not below n (0 if none).
int Fft::fit(int n) {
	for (int i = 0; i < FFT_SIZE; i++) if (ptab[i] > n) return ptab[i];
	return 0;
}

//
// Do a Complex FFT
//

void Fft::fft(fcmplx *a)
{
	int n2, nu1, i, l, k;
	float treal, timag, c, s;

	nu1 = m_np - 1;
	n2 = m_n2;
	k = 0;
	l = 0;

	while (l < m_np)
	{
		for (i = 0; i < n2; i++)
		{
			c          = m_c_twiddle[m_br_lookup[k / ptab[nu1]]];
			s          = m_s_twiddle[m_br_lookup[k / ptab[nu1]]];
			treal      = a[k + n2].re*c + a[k + n2].im*s;
			timag      = a[k + n2].im*c - a[k + n2].re*s;
			a[k+n2].re = a[k].re - treal;
			a[k+n2].im = a[k].im - timag;
			a[k].re    = a[k].re + treal;
			a[k].im    = a[k].im + timag;
			k++;
		}
		k = k + n2;
		if (k >= m_n)
		{
			k = 0;
			nu1 = nu1 - 1;
			n2 = n2 / 2;
			l++;
		}

	}
	// Bit reverse
	for (k = 1; k < m_n; k++)
	{
		i = m_br_lookup[k];

		if (i > k)
		{
			treal   = a[k].re;
			timag   = a[k].im;
			a[k].re = a[i].re;
			a[k].im = a[i].im;
			a[i].re = treal;
			a[i].im = timag;
		}
	}
}

// Convenience: copy a into b and transform b, leaving the input untouched.
void Fft::fft(fcmplx *a, fcmplx *b) {
	memcpy(b, a, sizeof(fcmplx)*m_n);
    fft(b);
}

//
// Inverse FFT 
//
//
void Fft::ifft(fcmplx *a)
{
	int i;
	float factor;

	// Create the Conjugate of the input vector
	for (i = 0; i < m_n; i++) a[i].im = -a[i].im;

	// Do an FFT
	fft(a);

	// Scale and create the conjugate of the result
	factor = (float)(1.0f / m_n);
	for (i = 0; i < m_n; i++)
	{
		a[i].re =   a[i].re*factor;
		a[i].im =  -a[i].im*factor;
	}
}

// Convenience: copy a into b and inverse-transform b.
void Fft::ifft(fcmplx *a, fcmplx *b) {
	memcpy(b, a, sizeof(fcmplx)*m_n);
	ifft(b);
}

//
// Calculate the magnitudes of a complex array.
//
void Fft::magnitudes(fcmplx *in, float *out, int length)
{
	for (int i = 0; i < length; i++) out[i] = (float)((in[i].re*in[i].re) + (in[i].im*in[i].im));
}

// c = a * conj(b), element by element: frequency-domain correlation.
void Fft::conjmul(fcmplx *a, fcmplx *b, fcmplx *c) {

	for (int i = 0; i < m_n; i++) {
		c[i].re = a[i].re * b[i].re + a[i].im * b[i].im;
		c[i].im = a[i].im * b[i].re - a[i].re * b[i].im;
	}
}

// Release the twiddle tables and bit-reversal lookup.
Fft::~Fft()
{
	if (m_c_twiddle != NULL) delete m_c_twiddle;
	if (m_s_twiddle != NULL) delete m_s_twiddle;
	if (m_br_lookup != NULL) delete m_br_lookup;
}

// Construct an unconfigured transform; call size() before use.
Fft::Fft()
{
	m_c_twiddle = NULL;
	m_s_twiddle = NULL;
	m_br_lookup = NULL;
	m_n = 0;
}