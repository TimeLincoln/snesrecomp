/* Capture recorder for code that runs from RAM (designs/ram-code-aot.md section 2). Recorded while the interpreter runs with
 * SNESRECOMP_TIER2_CAPTURE=1: every executed instruction whose pc is in a RAM space is kept as a record (space, offset, length,
 * the bytes at the first execution, the bytes at the latest one, how many times the bytes changed between executions, executions,
 * cycles, entries). At a checkpoint the records are merged into ranges (gap <= 8 bytes) and written to CAPTURE.json as the
 * "ram_code" array. ROM provenance is not decided here: tools/ram_seed.py matches the bytes against the ROM offline (content is the
 * authority). Nothing here changes what runs. */
#include "ram_code_capture.h"
#include <stdlib.h>
#include <string.h>

#define RCC_CAP 16384u            /* instruction records (power of two) */
#define RCC_GAP 8u                /* instructions closer than this are one range */
#define RCC_MAX_RANGE 0x10000u
#define RCC_NEAR 32u              /* an execution within this many bytes of the previous one (either way) is not an entry */

typedef struct {
    uint8_t used, space, len, mx, e, first_entry_mx, first_entry_e;
    uint8_t first[4], cur[4];
    uint32_t off, pc24, first_entry_pc24;
    uint32_t nchg, entered;
    uint64_t execs, cycles;
} Rec;

static Rec *s_rec;
static uint64_t s_overflow;
static int s_prev_valid, s_prev_space;
static uint32_t s_prev_off;
static Rec *s_pending;            /* the record of the step in flight, to take its cycles */

static const char *const k_space[RCC_NSPACE] = {"wram", "iram", "bwram"};
static const uint32_t k_space_size[RCC_NSPACE] = {0x20000u, 0x800u, 0x200000u};

void ram_code_capture_reset(void) {
    free(s_rec);
    s_rec = NULL;
    s_overflow = 0;
    s_prev_valid = 0;
    s_pending = NULL;
}

void ram_code_capture_exec(int space, uint32_t pc24, uint32_t off, unsigned len, const uint8_t *bytes, uint8_t mx, uint8_t e) {
    s_pending = NULL;
    if (space < 0 || space >= RCC_NSPACE || len == 0 || len > 4) return;
    if (!s_rec) {
        s_rec = (Rec *)calloc(RCC_CAP, sizeof(Rec));
        if (!s_rec) { s_overflow++; return; }
    }
    const int entered = !(s_prev_valid && s_prev_space == space && off - s_prev_off + RCC_NEAR < 2u * RCC_NEAR);   /* within RCC_NEAR bytes of the previous pc, either way */
    s_prev_valid = 1; s_prev_space = space; s_prev_off = off;
    uint32_t h = ((off * 2654435761u) ^ ((uint32_t)space << 28) ^ (len << 24)) & (RCC_CAP - 1u);
    for (unsigned probe = 0; probe < 64; probe++, h = (h + 1u) & (RCC_CAP - 1u)) {
        Rec *r = &s_rec[h];
        if (!r->used) {
            r->used = 1; r->space = (uint8_t)space; r->off = off; r->len = (uint8_t)len; r->pc24 = pc24; r->mx = mx; r->e = e;
            memcpy(r->first, bytes, len); memcpy(r->cur, bytes, len);
        } else if (r->space != space || r->off != off || r->len != len) {
            continue;
        }
        if (memcmp(r->cur, bytes, len)) { r->nchg++; memcpy(r->cur, bytes, len); }
        r->execs++;
        if (entered) {
            if (!r->entered) { r->first_entry_pc24 = pc24; r->first_entry_mx = mx; r->first_entry_e = e; }
            r->entered++;
        }
        s_pending = r;
        return;
    }
    s_overflow++;
}

void ram_code_capture_cycles(unsigned cycles) {
    if (s_pending) { s_pending->cycles += cycles; s_pending = NULL; }
}

static int rec_cmp(const void *a, const void *b) {
    const Rec *x = *(const Rec *const *)a, *y = *(const Rec *const *)b;
    if (x->space != y->space) return x->space < y->space ? -1 : 1;
    if (x->off != y->off) return x->off < y->off ? -1 : 1;
    return x->len < y->len ? -1 : x->len > y->len;
}

static uint64_t fnv64(const uint8_t *b, size_t n) {
    uint64_t h = 1469598103934665603ull;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 1099511628211ull; }
    return h;
}

void ram_code_capture_emit(FILE *f, const uint8_t *const mem[RCC_NSPACE]) {
    fprintf(f, "\"ram_code_overflow\":%llu,\"ram_code\":[", (unsigned long long)s_overflow);
    if (!s_rec) { fputs("],", f); return; }
    unsigned n = 0;
    for (unsigned i = 0; i < RCC_CAP; i++) n += s_rec[i].used;
    Rec **v = (Rec **)malloc((n ? n : 1) * sizeof *v);
    uint8_t *img = (uint8_t *)malloc(RCC_MAX_RANGE);
    if (!v || !img) { free(v); free(img); fputs("],", f); return; }
    unsigned k = 0;
    for (unsigned i = 0; i < RCC_CAP; i++) if (s_rec[i].used) v[k++] = &s_rec[i];
    qsort(v, n, sizeof *v, rec_cmp);
    int comma = 0;
    for (unsigned i = 0; i < n; ) {
        const int sp = v[i]->space;
        const uint32_t lo = v[i]->off;
        uint32_t hi = lo + v[i]->len;
        unsigned j = i + 1;
        while (j < n && v[j]->space == sp && v[j]->off <= hi + RCC_GAP && v[j]->off + v[j]->len - lo <= RCC_MAX_RANGE) {
            if (v[j]->off + v[j]->len > hi) hi = v[j]->off + v[j]->len;
            j++;
        }
        const uint32_t len = hi - lo;
        /* the image: first-seen instruction bytes, the gaps from the live memory at this checkpoint */
        for (uint32_t b = 0; b < len; b++) img[b] = (lo + b < k_space_size[sp] && mem && mem[sp]) ? mem[sp][lo + b] : 0;
        uint64_t execs = 0, cycles = 0;
        uint32_t maxchg = 0;
        for (unsigned q = i; q < j; q++) {
            memcpy(img + (v[q]->off - lo), v[q]->first, v[q]->len);
            execs += v[q]->execs; cycles += v[q]->cycles;
            if (v[q]->nchg > maxchg) maxchg = v[q]->nchg;
        }
        fprintf(f, "%s{\"space\":\"%s\",\"off\":%u,\"len\":%u,\"hash\":\"%016llx\",\"versions\":%u,\"modified\":%s,"
                   "\"execs\":%llu,\"cycles\":%llu,\"entries\":[",
                comma++ ? "," : "", k_space[sp], lo, len, (unsigned long long)fnv64(img, len), maxchg + 1 > 4 ? 4 : maxchg + 1,
                maxchg ? "true" : "false", (unsigned long long)execs, (unsigned long long)cycles);
        int ec = 0;
        for (unsigned q = i; q < j; q++) {
            if (!v[q]->entered) continue;
            fprintf(f, "%s{\"pc\":\"0x%06X\",\"m\":%u,\"x\":%u,\"e\":%u,\"count\":%u}", ec++ ? "," : "", v[q]->first_entry_pc24,
                    (v[q]->first_entry_mx >> 1) & 1, v[q]->first_entry_mx & 1, v[q]->first_entry_e & 1, v[q]->entered);
        }
        fputs("],\"bytes\":\"", f);
        for (uint32_t b = 0; b < len; b++) fprintf(f, "%02X", img[b]);
        fputs("\"}", f);
        i = j;
    }
    fputs("],", f);
    free(v);
    free(img);
}
