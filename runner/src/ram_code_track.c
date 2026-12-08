/* RAM-code write tracking: regions, generation counters and the bounded write log. See ram_code_track.h and
 * designs/ram-code-aot.md (sections 5, "Write logging"). */
#include "ram_code_track.h"
#include <stdio.h>
#include <stdlib.h>

#ifndef SNESRECOMP_LOG_CHECK
#define SNESRECOMP_LOG_CHECK 0
#endif
#ifndef SNESRECOMP_TRACE
#define SNESRECOMP_TRACE 0
#endif
/* The write log exists in check and debug builds only; a release build has the counters and nothing else. */
#define RCT_LOG ((SNESRECOMP_LOG_CHECK) || (SNESRECOMP_TRACE))

#define RCT_MAX_REGIONS 4096

typedef struct { uint8_t space; uint32_t off, len, gen; } RctRegion;
static RctRegion s_reg[RCT_MAX_REGIONS];
static int s_nreg;

uint8_t g_rct_bits_wram[RCT_WRAM_BYTES / 8 + 8];
uint8_t g_rct_bits_iram[RCT_IRAM_BYTES / 8 + 8];
uint8_t g_rct_bits_bwram[RCT_BWRAM_BYTES / 8 + 8];
volatile uint32_t g_rct_hit_count;
volatile uint32_t g_rct_epoch;
uint8_t g_rct_ctx_interp;
uint32_t g_rct_sa1_pc;

static uint8_t *bits_rw(int space) {
    return space == RCT_WRAM ? g_rct_bits_wram : space == RCT_IRAM ? g_rct_bits_iram : g_rct_bits_bwram;
}
static uint32_t space_bytes(int space) {
    return space == RCT_WRAM ? RCT_WRAM_BYTES : space == RCT_IRAM ? RCT_IRAM_BYTES : RCT_BWRAM_BYTES;
}

int rct_region_add(int space, uint32_t off, uint32_t len) {
    if (space < 0 || space >= RCT_NSPACE || !len || s_nreg >= RCT_MAX_REGIONS) return -1;
    if (off >= space_bytes(space) || len > space_bytes(space) - off) return -1;
    uint8_t *b = bits_rw(space);
    for (uint32_t i = off; i < off + len; i++) b[i >> 3] |= (uint8_t)(1u << (i & 7u));
    s_reg[s_nreg] = (RctRegion){ (uint8_t)space, off, len, 1 };
    return s_nreg++;
}
uint32_t rct_region_gen(int region) { return region >= 0 && region < s_nreg ? s_reg[region].gen + g_rct_epoch : 0; }
int rct_region_count(void) { return s_nreg; }
void rct_reset(void) {
    s_nreg = 0;
    memset(g_rct_bits_wram, 0, sizeof g_rct_bits_wram);
    memset(g_rct_bits_iram, 0, sizeof g_rct_bits_iram);
    memset(g_rct_bits_bwram, 0, sizeof g_rct_bits_bwram);
    g_rct_hit_count = 0;
    g_rct_epoch = 0;
}

/* ---- write log ---- */
#if RCT_LOG
extern uint32_t g_interp816_cur_pc __attribute__((weak));
extern const char *g_last_recomp_func __attribute__((weak));

static const char *const k_space[RCT_NSPACE] = { "wram", "iram", "bwram" };
static const char *const k_path[RCT_P_N] = { "store", "direct", "dma", "sa1-store", "scpu-sa1mem", "sa1-dma", "load" };

#define SITE_CAP 8192
typedef struct { uint64_t key; uint64_t count; uint32_t logged; uint8_t used, path, tier; int16_t region; uint64_t who; } Site;
static Site s_site[SITE_CAP];
static unsigned s_nsite;
static unsigned long s_site_dropped;
static FILE *s_log;
static unsigned s_per_site = 16;
static unsigned long s_cap = 1ul << 20, s_bytes, s_entries;
static unsigned long s_total;
static const uint64_t *s_clock;
static int s_exit_hooked;

void rct_set_clock(const uint64_t *master) { s_clock = master; }

static void log_summary(void) {
    if (!s_log) return;
    fprintf(s_log, "# summary: %lu hits on tracked bytes, %u sites, %lu entries logged, %lu site-table drops\n",
            s_total, s_nsite, s_entries, s_site_dropped);
    for (unsigned i = 0; i < SITE_CAP; i++) {
        const Site *t = &s_site[i];
        if (!t->used) continue;
        char who[40];
        if (t->tier == 'c') snprintf(who, sizeof who, "fn@%llx", (unsigned long long)t->who);
        else snprintf(who, sizeof who, "pc=%06llx", (unsigned long long)t->who);
        fprintf(s_log, "# site path=%s tier=%c %s region=%d count=%llu logged=%u\n", k_path[t->path], t->tier, who, t->region,
                (unsigned long long)t->count, t->logged);
    }
    fflush(s_log);
}

int rct_log_open(const char *path, unsigned per_site, unsigned long cap_bytes) {
    rct_log_close();
    s_log = fopen(path, "w");
    if (!s_log) return -1;
    s_per_site = per_site ? per_site : 16;
    s_cap = cap_bytes ? cap_bytes : (1ul << 20);
    s_bytes = s_entries = s_total = s_site_dropped = 0;
    s_nsite = 0;
    memset(s_site, 0, sizeof s_site);
    if (!s_exit_hooked) { s_exit_hooked = 1; atexit(log_summary); }
    return 0;
}
void rct_log_close(void) {
    if (!s_log) return;
    log_summary();
    fclose(s_log);
    s_log = NULL;
}
unsigned long rct_log_entries(void) { return s_entries; }
unsigned rct_log_sites(void) { return s_nsite; }

static void log_hit(int space, uint32_t off, int has_val, uint8_t oldv, uint8_t newv, int path, int region, uint32_t gen) {
    s_total++;
    if (!s_log) return;
    uint8_t tier;
    uint64_t who;
    if (path == RCT_P_SA1_STORE || path == RCT_P_SA1_DMA) { tier = 's'; who = g_rct_sa1_pc; }
    else if (path == RCT_P_STORE && g_rct_ctx_interp) { tier = 'i'; who = &g_interp816_cur_pc ? g_interp816_cur_pc : 0; }
    else if (path == RCT_P_STORE || path == RCT_P_DIRECT) { tier = 'c'; who = (uint64_t)(uintptr_t)(&g_last_recomp_func ? g_last_recomp_func : NULL); }
    else { tier = 'x'; who = 0; }
    const uint64_t key = (who * 0x9E3779B97F4A7C15ull) ^ ((uint64_t)path << 56) ^ ((uint64_t)(uint16_t)region << 40) ^ ((uint64_t)tier << 32);
    unsigned h = (unsigned)(key >> 20) & (SITE_CAP - 1u);
    Site *t = NULL;
    for (unsigned n = 0; n < SITE_CAP; n++, h = (h + 1u) & (SITE_CAP - 1u)) {
        if (!s_site[h].used) {
            s_site[h] = (Site){ .key = key, .used = 1, .path = (uint8_t)path, .tier = tier, .region = (int16_t)region, .who = who };
            s_nsite++;
            t = &s_site[h];
            break;
        }
        if (s_site[h].key == key && s_site[h].path == path && s_site[h].tier == tier && s_site[h].region == region && s_site[h].who == who) {
            t = &s_site[h];
            break;
        }
    }
    if (!t) { s_site_dropped++; return; }
    t->count++;
    if (t->logged >= s_per_site || s_bytes >= s_cap) return;
    t->logged++;
    char who_s[40];
    if (tier == 'c') {
        const char *fn = (const char *)(uintptr_t)who;
        snprintf(who_s, sizeof who_s, "fn=%.30s", fn ? fn : "?");
    } else snprintf(who_s, sizeof who_s, "pc=%06llx", (unsigned long long)who);
    char val_s[24];
    if (has_val) snprintf(val_s, sizeof val_s, "old=%02x new=%02x", oldv, newv);
    else snprintf(val_s, sizeof val_s, "range");
    const int n = fprintf(s_log, "clk=%llu %s:%05x %s path=%s tier=%c %s region=%d gen=%u\n",
                          (unsigned long long)(s_clock ? *s_clock : 0), k_space[space], off, val_s, k_path[path], tier, who_s, region, gen);
    if (n > 0) s_bytes += (unsigned long)n;
    s_entries++;
}

__attribute__((constructor)) static void rct_env_init(void) {
    const char *r = getenv("SNESRECOMP_RAM_WRITE_RANGES");
    if (r && *r) {
        const char *p = r;
        while (*p) {
            int sp = -1;
            if (!strncmp(p, "wram:", 5)) { sp = RCT_WRAM; p += 5; }
            else if (!strncmp(p, "iram:", 5)) { sp = RCT_IRAM; p += 5; }
            else if (!strncmp(p, "bwram:", 6)) { sp = RCT_BWRAM; p += 6; }
            else break;
            char *e;
            const unsigned long a = strtoul(p, &e, 16);
            if (*e != '-') break;
            const unsigned long z = strtoul(e + 1, &e, 16);
            if (z > a) rct_region_add(sp, (uint32_t)a, (uint32_t)(z - a));
            p = e;
            if (*p == ',') p++;
        }
    }
    const char *l = getenv("SNESRECOMP_RAM_WRITE_LOG");
    if (l && *l) {
        char path[1024];
        unsigned n = 16;
        snprintf(path, sizeof path, "%s", l);
        char *c = strchr(path, ',');
        if (c) { *c = 0; n = (unsigned)strtoul(c + 1, NULL, 10); }
        if (rct_log_open(path, n, 0) != 0) fprintf(stderr, "[ram-write-log] cannot open %s\n", path);
    }
}
#else
void rct_set_clock(const uint64_t *master) { (void)master; }
int rct_log_open(const char *path, unsigned per_site, unsigned long cap_bytes) { (void)path; (void)per_site; (void)cap_bytes; return -1; }
void rct_log_close(void) {}
unsigned long rct_log_entries(void) { return 0; }
unsigned rct_log_sites(void) { return 0; }
#define log_hit(...) ((void)0)
#endif

static const uint8_t *s_memory[RCT_NSPACE];
static uint32_t s_memory_size[RCT_NSPACE];
void rct_set_memory(int space, const uint8_t *mem, uint32_t size) {
    if (space < 0 || space >= RCT_NSPACE) return;
    s_memory[space] = mem;
    s_memory_size[space] = size;
}
const uint8_t *rct_memory(int space, uint32_t *size) {
    if (space < 0 || space >= RCT_NSPACE) { if (size) *size = 0; return NULL; }
    if (size) *size = s_memory_size[space];
    return s_memory[space];
}

volatile uint8_t g_rct_exit_pending;
uint64_t *g_rct_edge_due;
static inline void rct_hit_note(void) {
    g_rct_exit_pending = 1;
    if (g_rct_edge_due) *g_rct_edge_due = 0;
}

void rct_slow(int space, const uint8_t *mem, uint32_t off, unsigned len, uint32_t newval, int path) {
    (void)mem; (void)newval; (void)path;
    /* one bump per region per store, however many of its bytes the store covers; the log lists each covered byte */
    for (int r = 0; r < s_nreg; r++) {
        RctRegion *g = &s_reg[r];
        if (g->space != space || g->off >= off + len || g->off + g->len <= off) continue;
        g->gen++;
        g_rct_hit_count++;
        rct_hit_note();
        for (unsigned i = 0; i < len; i++) {
            const uint32_t o = off + i;
            if (o >= g->off && o - g->off < g->len)
                log_hit(space, o, 1, mem ? mem[o] : 0xFF, (uint8_t)(newval >> (8u * i)), path, r, g->gen);
        }
    }
}

void rct_slow_range(int space, const uint8_t *mem, uint32_t off, uint32_t len, int path) {
    (void)mem; (void)path;
    const uint32_t end = off + len;
    for (int r = 0; r < s_nreg; r++) {
        RctRegion *g = &s_reg[r];
        if (g->space != space || g->off >= end || g->off + g->len <= off) continue;
        g->gen++;
        g_rct_hit_count++;
        rct_hit_note();
        log_hit(space, off, 0, 0, 0, path, r, g->gen);
    }
}
