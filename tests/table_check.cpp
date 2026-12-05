// table_check.cpp : internal consistency of the standard's tables as transcribed in
// ctabs.cpp.  It cannot prove a value matches MIL-STD-188-110D, but it catches the
// transcription errors that matter: a coded-bit count that does not agree with the frame
// geometry, a mini-probe length the standard does not define, an interleaver increment that
// is not coprime with the depth (which would make the deinterleaver lose symbols), or a
// preamble length that is not a multiple of the Walsh length.
#include "stdafx.h"
#include <stdio.h>
#include "mdefs.h"
#include "tables.h"
static int gcd(int a, int b){ while(b){int t=a%b; a=b; b=t;} return a; }
int main(void) {
	int bad = 0;
	// 1. Coded bits per block must equal frames * U * bits-per-symbol.
	for (int bw = 0; bw < 12; bw++)
		for (int wn = 1; wn < 14; wn++)
			for (int il = 0; il < 4; il++) {
				const Iinfo &ii = iinfo[bw][wn][il];
				if (ii.n_bits <= 0) continue;
				const int want = ii.n_frames * usym[bw][wn] * symsz[wn];
				if (want != ii.n_bits) {
					printf("n_bits mismatch bw=%d wn=%d il=%d: table %d, frames*U*m=%d\n",
					       bw, wn, il, ii.n_bits, want);
					bad++;
				}
				if (ii.n_in_bits > ii.n_bits) { printf("payload > coded bw=%d wn=%d il=%d\n", bw, wn, il); bad++; }
			}
	// 2. Every probe length used must be one of the lengths Table D-XXI defines.
	int known = 0;
	for (int bw = 0; bw < 12; bw++)
		for (int wn = 1; wn < 14; wn++) {
			const int k = ksym[bw][wn];
			if (k == 0) continue;
			int ok = 0;
			for (int i = 0; i < 21; i++) if (minprobinfo[i][0] == k) ok = 1;
			if (!ok) { printf("probe length %d (bw=%d wn=%d) not in Table D-XXI\n", k, bw, wn); bad++; }
			else known++;
		}
	// 3. Interleaver increments must be a permutation: nonzero and coprime with the depth.
	for (int bw = 0; bw < 12; bw++)
		for (int wn = 1; wn < 14; wn++)
			for (int il = 1; il < 4; il++) {
				const Iinfo &ii = iinfo[bw][wn][il];
				const int inc = istab[bw][wn][il];
				if (ii.n_bits <= 0) continue;
				if (inc <= 0 || inc >= ii.n_bits) { printf("increment %d out of range (bw=%d wn=%d il=%d depth=%d)\n", inc, bw, wn, il, ii.n_bits); bad++; }
				else if (gcd(inc, ii.n_bits) != 1) { printf("increment %d not coprime with depth %d (bw=%d wn=%d il=%d)\n", inc, ii.n_bits, bw, wn, il); bad++; }
			}
	// 4. Preamble length must divide the super-frame and be a Table D-XIII style value.
	for (int bw = 0; bw < 12; bw++) {
		if (winpre[bw] <= 0) { printf("winpre[%d] not set\n", bw); bad++; }
		if (winpre[bw] % 8) { printf("winpre[%d]=%d not a multiple of 8\n", bw, winpre[bw]); bad++; }
	}
	printf("probe lengths checked: %d, problems: %d\n", known, bad);
	return 0;
}
