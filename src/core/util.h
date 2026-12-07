#ifndef TS_UTIL_H
#define TS_UTIL_H
#include <stdint.h>
#include <stddef.h>

/* Kleine, schnelle PRNG (xorshift32) */
typedef struct { uint32_t s; } ts_rng;
void ts_rng_seed(ts_rng *r, uint32_t seed);
uint32_t ts_rng_u32(ts_rng *r);
float ts_rng_float(ts_rng *r);                 /* [0,1) */
float ts_rng_range(ts_rng *r, float lo, float hi);

/* malloc mit Abbruch bei Fehler */
void *ts_xmalloc(size_t n);
void *ts_xcalloc(size_t n, size_t sz);
void *ts_xrealloc(void *p, size_t n);

/* Dynamisches Array (typunabhaengig, ueber Makros) */
#define TS_ARR_PUSH(arr, count, cap, item)                                   \
  do {                                                                       \
    if ((count) >= (cap)) {                                                  \
      (cap) = (cap) ? (cap) * 2 : 16;                                        \
      (arr) = ts_xrealloc((arr), (size_t)(cap) * sizeof(*(arr)));            \
    }                                                                        \
    (arr)[(count)++] = (item);                                               \
  } while (0)

#endif
