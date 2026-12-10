/* ih_util.h: small helpers of the harness tests: a deterministic generator, check counters, departure reports. */
#ifndef IH_UTIL_H
#define IH_UTIL_H
#include <stdio.h>
#include <stdint.h>
#include <string.h>

static uint64_t ih_rng_s = 0x1234567887654321ull;
static inline uint32_t ih_rnd(void) { ih_rng_s ^= ih_rng_s << 13; ih_rng_s ^= ih_rng_s >> 7; ih_rng_s ^= ih_rng_s << 17; return (uint32_t)(ih_rng_s >> 16); }
static inline uint32_t ih_rr(uint32_t lo, uint32_t hi) { return lo + ih_rnd() % (hi - lo + 1u); }

/* One counter set per (group, pair): checks made and departures found; the first departures print with their context. */
#include <stdlib.h>
static inline unsigned long ih_show_limit(void) { const char *v = getenv("IH_SHOW"); return v ? strtoul(v, NULL, 10) : 6; }   /* departures printed per counter (IH_SHOW to see more) */
typedef struct IhCount { unsigned long checks, departures; } IhCount;
static IhCount ih_total;
static int ih_quiet;   /* nonzero: departures are counted but not printed (known departures) */
static inline void ih_check_ok(IhCount *c) { c->checks++; ih_total.checks++; }
#define IH_DEPART(cnt, ...) do { (cnt)->checks++; (cnt)->departures++; ih_total.checks++; ih_total.departures++; \
    if (!ih_quiet && (cnt)->departures <= ih_show_limit()) { fprintf(stderr, "  DEPARTURE %s:%d: ", __FILE__, __LINE__); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } while (0)
#define IH_EXPECT(cnt, cond, ...) do { if (cond) ih_check_ok(cnt); else IH_DEPART(cnt, __VA_ARGS__); } while (0)
static inline void ih_report(const char *group, const char *beh, const char *tim, const IhCount *c) {
  printf("interp harness %s [behavior=%s timing=%s]: %lu checks, %lu departures\n", group, beh, tim, c->checks, c->departures);
}
#endif
