// rate_plan_test.cpp : validate the modem<->radio rate plan for every bandwidth.
#include "stdafx.h"
#include <stdio.h>
#include "mdefs.h"
#include "rate_plan.h"

// Greatest common divisor.
static int gcd_i(int a, int b) { while (b) { int t = a % b; a = b; b = t; } return a > 0 ? a : 1; }

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(void)
{
	int failures = 0;
	static const int kBW[12] = { 3, 6, 9, 12, 15, 18, 21, 24, 30, 36, 42, 48 };
	printf("bw  sym    radio    Q      sps hb  res(tx)  txmod  txhb  res(rx)\n");
	for (int bw = 0; bw < 12; bw++) {
		RatePlan p;
		if (!rate_plan_for((Bw)bw, p)) { printf("bw%d: NO PLAN\n", bw); failures++; continue; }

		const int gq = gcd_i(p.radio_rate, p.symbol_rate);
		const int Lq = p.radio_rate / gq, Mq = p.symbol_rate / gq;
		// Exact checks, using 64-bit arithmetic.
		long long lhs = (long long)p.symbol_rate * p.tx_rrc_sps * (1LL << p.tx_hb) * p.tx_res_l;
		long long rhs = (long long)p.radio_rate * p.tx_res_m;
		bool tx_ok = lhs == rhs;

		long long rlhs = (long long)p.radio_rate * p.rx_res_l;      // to the hb rate
		long long rrhs = (long long)p.rx_hb_rate * p.rx_res_m;
		bool rx_res_ok = rlhs == rrhs;
		bool rx_rate_ok = (long long)p.rx_hb_rate ==
		                  (long long)p.symbol_rate * p.rx_front_sps;

		if (!tx_ok || !rx_res_ok || !rx_rate_ok) {
			printf("bw%d: ARITHMETIC FAILURE tx=%d rxres=%d rxrate=%d\n",
			       bw, (int)tx_ok, (int)rx_res_ok, (int)rx_rate_ok);
			failures++;
		}
		printf("%2d %5d %7d %4d/%-3d %d  %d   %d/%-3d  %5d  %5d  %d/%d\n",
		       kBW[bw], p.symbol_rate, p.radio_rate, Lq, Mq,
		       p.tx_rrc_sps, p.tx_hb, p.tx_res_l, p.tx_res_m,
		       p.tx_modem_rate, p.tx_hb_rate, p.rx_res_l, p.rx_res_m);
	}
	printf("rate plan: %s\n", failures ? "FAIL" : "PASS");
	return failures ? 1 : 0;
}
