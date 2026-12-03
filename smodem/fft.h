#pragma once


class Fft {

private:
	float    *m_c_twiddle;
	float    *m_s_twiddle;
	float    *m_window;
	int      *m_br_lookup;
	int       m_n;
	int       m_n2;
	int       m_np;
	int ibitr(int j, int nu);
public:
	void make_ham(float *in, int length);
	int  size(int size);
	int  size(void);
	int fit(int n);   // was "int Fft::fit(int n);"; MSVC allows the qualification, g++ does not.
	void fft(fcmplx *a);
	void fft(fcmplx *a, fcmplx *b);
	void ifft(fcmplx *a);
	void ifft(fcmplx *a, fcmplx *b);
	void magnitudes(fcmplx *in, float *out, int length);
	void conjmul(fcmplx *a, fcmplx *b, fcmplx *c);
	Fft();
	~Fft();
};
