#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include "mdefs.h"
#include "tables.h"

static std::vector<fcmplx> g_syms;

// Transmitter symbol hook: collect one transmitted chip for the comparison.
static void capture(fcmplx s){g_syms.push_back(s);}
static uint32_t rng=0x2468ace0u;

// Deterministic pseudo-random number: the seed is fixed so a failure reproduces.
static uint32_t rnd(){rng=rng*1664525u+1013904223u;return rng;}

// Nearest 8PSK point to a received symbol.
static int nearest8(const fcmplx &s){int b=0;float bd=1e30f;for(int i=0;i<8;i++){float dr=s.re-symbol_map_8psk[i].re,di=s.im-symbol_map_8psk[i].im;float d=dr*dr+di*di;if(d<bd){bd=d;b=i;}}return b;}

// Whether the standard defines this waveform-0 (bandwidth, interleaver, coding) combination.
static bool valid(int bw,int ilen,int ck){
  if(bw<0||bw>=12||ilen<0||ilen>=4)return false;
  const Iinfo &ii=iinfo[bw][WN_0][ilen];
  if(ii.n_bits<=0||ii.n_in_bits<=0||istab[bw][WN_0][ilen]<=0)return false;
  if(ilen==I_US)return false;
  return true;
}

// Run one waveform-0 profile through the Walsh loopback and report its errors.
static bool run(int bw,int ilen,int ck,bool verbose){
  MConfig cfg{}; cfg.bw=(Bw)bw; cfg.wn=WN_0; cfg.ilen=(Ilen)ilen; cfg.ck=(Ck)ck; cfg.n=0; cfg.m=1;
  tx_conv_init(); tx_scrambler_init(); tx_init();
  modem_set_tx_params(cfg);
  tx_dsp_bypass=1;
  const int n=iinfo[bw][WN_0][ilen].n_in_bits, depth=iinfo[bw][WN_0][ilen].n_bits;
  if(n%8){ if(verbose)printf("  n not whole bytes\n"); return false; }
  std::vector<uint8_t> payload((size_t)n/8);
  for(size_t i=0;i<payload.size();i++)payload[i]=(uint8_t)(rnd()>>24);
  g_syms.clear(); tx_symbol_hook=capture; tx_data_reset(); tx_data(payload.data(),(int)payload.size()); tx_symbol_hook=0;

  const int hi = (bw>=BW_30);
  const int nbits = hi?4:2, nchips = hi?64:32, period = hi?16:4;
  const int nsym = depth/nbits;
  if((int)g_syms.size() < nsym*nchips){ if(verbose)printf("  %zu symbols, need %d\n",g_syms.size(),nsym*nchips); return false; }

  std::vector<FLT> llr; llr.reserve((size_t)depth);
  int wc=0;
  for(int s=0;s<nsym;s++){
    int chips[64];
    for(int i=0;i<nchips;i++){
      int idx=nearest8(g_syms[(size_t)s*nchips+i]);
      chips[i]=(idx - walsh_pn(wc) + 8)&7;
      wc=(wc+3)%SCRAM_SEQ_N;
    }
    int best=-1; long bestscore=-1;
    for(int cand=0;cand<(1<<nbits);cand++){
      const uint8_t *pat = hi? quadbit_walsh[cand] : dibit_walsh[cand];
      long score=0; for(int i=0;i<nchips;i++) if(chips[i]==pat[i%period]) score++;
      if(score>bestscore){bestscore=score;best=cand;}
      const uint8_t *alt = hi? alt_quadbit_walsh[cand] : alt_dibit_walsh[cand];
      int aper = hi?32:8;
      score=0; for(int i=0;i<nchips;i++) if(chips[i]==alt[i%aper]) score++;
      if(score>bestscore){bestscore=score;best=cand;}
    }
    for(int j=nbits-1;j>=0;j--) llr.push_back((best>>j)&1?4.0f:-4.0f);
  }
  if((int)llr.size()!=depth){ if(verbose)printf("  llr %zu depth %d\n",llr.size(),depth); return false; }

  static std::vector<uint8_t> decoded;
  decoded.clear();
  modem_set_output_hook([](const uint8_t*b,int l){decoded.assign(b,b+l);});
  deinterleave_config(cfg); deinterleave_reset(); depuncture_config(cfg); viterbi_config(cfg);
  for(FLT v:llr) deinterleave_load(v);
  modem_set_output_hook(0);
  if((int)decoded.size()!=n){ if(verbose)printf("  decoded %zu n %d\n",decoded.size(),n); return false; }
  for(int i=0;i<n;i++){
    uint8_t want=(payload[(size_t)i/8]>>(7-(i%8)))&1;
    if(decoded[(size_t)i]!=want){ if(verbose){int e=0;for(int j=0;j<n;j++){uint8_t w=(payload[(size_t)j/8]>>(7-(j%8)))&1;if(decoded[(size_t)j]!=w)e++;}printf("  %d/%d errors\n",e,n);} return false; }
  }
  return true;
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(int argc,char**argv){
  setbuf(stdout,NULL);
  int pass=0,fail=0,skip=0;
  for(int bw=0;bw<12;bw++)for(int ilen=0;ilen<4;ilen++)for(int ck=0;ck<2;ck++){
    if(!valid(bw,ilen,ck)){skip++;continue;}
    if(run(bw,ilen,ck,true))pass++;else{fail++;printf("FAIL bw=%d ilen=%d ck=%d\n",bw,ilen,ck);}
  }
  printf("walsh loopback: %d pass, %d fail, %d skipped\n",pass,fail,skip);
  return fail?1:0;
}
