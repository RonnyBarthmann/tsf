#include <stdio.h>
#include <stdlib.h>
#include "core/util.h"

void ts_rng_seed(ts_rng *r, uint32_t seed) { r->s = seed ? seed : 0x9E3779B9u; }
uint32_t ts_rng_u32(ts_rng *r) {
  uint32_t x = r->s;
  x ^= x << 13; x ^= x >> 17; x ^= x << 5;
  return r->s = x;
}
float ts_rng_float(ts_rng *r) { return (ts_rng_u32(r) >> 8) * (1.0f / 16777216.0f); }
float ts_rng_range(ts_rng *r, float lo, float hi) { return lo + (hi - lo) * ts_rng_float(r); }

void *ts_xmalloc(size_t n) {
  void *p = malloc(n ? n : 1);
  if (!p) { fprintf(stderr, "out of memory (%zu bytes)\n", n); exit(1); }
  return p;
}
void *ts_xcalloc(size_t n, size_t sz) {
  void *p = calloc(n ? n : 1, sz ? sz : 1);
  if (!p) { fprintf(stderr, "out of memory\n"); exit(1); }
  return p;
}
void *ts_xrealloc(void *p, size_t n) {
  void *q = realloc(p, n ? n : 1);
  if (!q) { fprintf(stderr, "out of memory (%zu bytes)\n", n); exit(1); }
  return q;
}
