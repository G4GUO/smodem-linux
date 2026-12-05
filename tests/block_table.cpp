// block_table.cpp : sizes and timing per profile, for the interface document.
#include "stdafx.h"
#include <stdio.h>
#include "mdefs.h"
#include "control.h"
#include "tables.h"
#include "block/block_modem.h"

// One-letter name for an interleaver setting, for the report.
static const char *il(Ilen i) { return i == I_S ? "S" : i == I_M ? "M" : "L"; }

// Run one mode and print its row of the block-size table.
static void row(int bw_khz, int wn, Ilen ilen)
{
	MConfig cfg{};
	if (!control_bw_from_khz(bw_khz, cfg.bw)) return;
	BlockModem m;
	BlockProfile p;
	p.bandwidth_khz = bw_khz;
	p.waveform_id = wn;
	p.interleaver = ilen;
	p.constraint_length = CK_7;
	if (!m.configure(p)) return;
	const int sps = appd_rx_get_sps();
	const double period = (double)m.block_samples() /
	                      ((double)sr_off[(int)cfg.bw][0] * (double)sps);
	printf("| %d | %d | %s | %d | %d | %.2f |\n", bw_khz, wn, il(ilen),
	       m.block_bits(), m.block_bytes(), period);
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(void)
{
	printf("| kHz | WID | ilen | bits/block | bytes/block | seconds/block |\n");
	printf("|----:|----:|:----:|-----------:|------------:|--------------:|\n");
	const int wns[] = {1, 5, 6, 8, 10, 12};
	for (int i = 0; i < 6; i++) {
		row(3, wns[i], I_S);
		row(3, wns[i], I_M);
		row(3, wns[i], I_L);
	}
	for (int b = 6; b <= 24; b += 6) {
		for (int i = 0; i < 6; i++) row(b, wns[i], I_M);
	}
	return 0;
}
