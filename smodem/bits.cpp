// LEGACY -- not on the shipped receive path.
//
// Octet/bit packers from the original interface.  The shipped paths pack bits inline.
// Nothing calls these.  See LEGACY.md.
#include "stdafx.h"
#include <stdint.h>

// Unpack bytes into a one-bit-per-element array, most significant bit first.
int octet_to_bit( uint8_t *in, uint8_t *out, int len){
  int p = 0;
  for( int i = 0; i < len; i++){
    out[p++] = in[i]&0x80 ? 1 : 0;
    out[p++] = in[i]&0x40 ? 1 : 0;
    out[p++] = in[i]&0x20 ? 1 : 0;
    out[p++] = in[i]&0x10 ? 1 : 0;
    out[p++] = in[i]&0x08 ? 1 : 0;
    out[p++] = in[i]&0x04 ? 1 : 0;
    out[p++] = in[i]&0x02 ? 1 : 0;
    out[p++] = in[i]&0x01 ? 1 : 0;
  }
  return len*8;
}

// Pack a one-bit-per-element array into bytes, most significant bit first.
int bit_to_octet( uint8_t *in, uint8_t *out, int len){
  int p = 0;
  for( int i = 0; i < len; i+=8){
    out[p] =  in[i]<<7;
    out[p] |= in[i+1]<<6;
    out[p] |= in[i+2]<<5;
    out[p] |= in[i+3]<<4;
    out[p] |= in[i+4]<<3;
    out[p] |= in[i+5]<<2;
    out[p] |= in[i+6]<<1;
    out[p] |= in[i+7];
    p++;
  }
  return p;
}

