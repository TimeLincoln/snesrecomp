/* Handback and resume counters: see interp_handback_stats.h. */
#include "interp_handback_stats.h"

#include <stdio.h>
#include <stdlib.h>

/* The hard stop is the beam frame driver's. Weak, so a binary that links the
 * bridge without the driver (the C bridge test) still links; there every
 * deadline counts as a refresh stop (class 1). */
#if defined(__GNUC__) || defined(__clang__)
extern void snes_beam_frame_driver_deadlines(uint64_t *deadline, uint64_t *hard)
    __attribute__((weak));
#else
extern void snes_beam_frame_driver_deadlines(uint64_t *deadline, uint64_t *hard);
#endif

bool g_interp_hb_stats_on = false;

#define HB_TAB_CAP (1u << 16)  /* (class, resume pc) entries; power of two */
#define HB_TAGS 32             /* nested interpreter frames tagged at once */
#define HB_NCLS 8              /* classes 1-7 (index 0 unused) */
#define HB_NREASON 8
#define HB_RUN_BUCKETS 12

typedef struct {
    uint32_t key;              /* 0 = empty; else class << 24 | pc24 | bit 31 */
    uint64_t unwinds;          /* events at this resume pc */
    uint64_t cycles;           /* interpreted cycles charged while this entry was the tag */
} HbEntry;

static const char *const s_cls_name[HB_NCLS] = {
    "-", "deadline_refresh", "deadline_hard", "deadline_irq",
    "handback_in_place", "transfer_out", "other", "nested_balanced"};
static const char *const s_kind_name[2] = {"deadline", "handback"};
static const char *const s_reason_name[HB_NREASON] = {
    "taken", "no_record", "skipped_in_place", "record_s_mismatch",
    "record_pc_mismatch", "no_variant", "emulation", "owner_root"};
static const char *const s_run_name[HB_RUN_BUCKETS] = {
    "0", "1", "2", "3", "4", "5-8", "9-16", "17-32", "33-64", "65-256",
    "257-1024", "1025+"};

static const char *s_path;
static HbEntry *s_tab;
static uint64_t s_steps, s_dropped, s_inplace;
static uint64_t s_cls_count[HB_NCLS], s_cls_cycles[HB_NCLS];
static uint64_t s_reason[2][HB_NREASON];
static uint64_t s_run_hist[HB_RUN_BUCKETS][3];  /* runs, compiled instructions, cycles */

/* The unwind that the next interpreter step / resume block will see. */
static int s_pend_cls;                /* 0 none: names the tag pushed by the next step */
static int s_pend_kind = -1;          /* 0 deadline, 1 handback, -1 none: the next resume block's outcome */
static uint16_t s_pend_s;
static int s_xfer_valid;              /* a tail transfer to owner depth > 0 precedes the unwind */
static uint32_t s_site_pc24, s_target_pc24;
/* Tag stack: an unwound frame's interpreted cycles, until S rises above its S. */
static struct { int cls; uint32_t pc; uint16_t s; } s_tags[HB_TAGS];
static int s_ntag;
static bool s_run_active;
static uint64_t s_run_insns, s_run_c0;

static HbEntry *entry(int cls, uint32_t pc24) {
    const uint32_t key = ((uint32_t)cls << 24) | (pc24 & 0xFFFFFFu) | 0x80000000u;
    const uint32_t h = (key * 2654435761u) >> 16;
    for (uint32_t i = 0; i < HB_TAB_CAP; i++) {
        HbEntry *e = &s_tab[(h + i) & (HB_TAB_CAP - 1)];
        if (e->key == key) return e;
        if (!e->key) { e->key = key; return e; }
    }
    return NULL;
}

static int run_bucket(uint64_t n) {
    if (n <= 4) return (int)n;
    if (n <= 8) return 5;
    if (n <= 16) return 6;
    if (n <= 32) return 7;
    if (n <= 64) return 8;
    if (n <= 256) return 9;
    if (n <= 1024) return 10;
    return 11;
}

void interp_hb_stats_unwind(const CpuState *cpu, uint32_t resume_pc24,
                            int deadline, uint64_t master_deadline) {
    int cls;
    if (deadline) {
        uint64_t d = 0, hard = 0;
        if (snes_beam_frame_driver_deadlines)
            snes_beam_frame_driver_deadlines(&d, &hard);
        if (master_deadline != 0 && cpu->master_cycles >= master_deadline)
            cls = (hard && d >= hard) ? 2 : 1;
        else
            cls = 3;
    } else if (s_xfer_valid) {
        cls = (s_target_pc24 & 0xFFFFFFu) == (s_site_pc24 & 0xFFFFFFu) ? 4 : 5;
    } else {
        cls = 6;
    }
    s_xfer_valid = 0;
    s_cls_count[cls]++;
    HbEntry *e = entry(cls, resume_pc24);
    if (e) e->unwinds++; else s_dropped++;
    s_pend_cls = cls;
    s_pend_kind = cls <= 3 ? 0 : 1;
    s_pend_s = cpu->S;
}

void interp_hb_stats_tail(uint32_t site_pc24, uint32_t target_pc24) {
    s_site_pc24 = site_pc24;
    s_target_pc24 = target_pc24;
    s_xfer_valid = 1;
}

void interp_hb_stats_balanced(uint32_t target_pc24) {
    s_cls_count[7]++;
    HbEntry *e = entry(7, target_pc24);
    if (e) e->unwinds++; else s_dropped++;
}

void interp_hb_stats_inplace(void) { s_inplace++; }

void interp_hb_stats_step(uint32_t pc24, unsigned cycles, uint16_t sp, bool first_step) {
    s_steps++;
    while (s_ntag && sp > s_tags[s_ntag - 1].s) s_ntag--;
    if (s_pend_cls) {
        if (s_ntag < HB_TAGS) {
            s_tags[s_ntag].cls = s_pend_cls;
            s_tags[s_ntag].pc = pc24 & 0xFFFFFFu;
            s_tags[s_ntag].s = s_pend_s;
            s_ntag++;
        }
        s_pend_cls = 0;
    } else if (first_step) {
        s_ntag = 0;  /* a run start without an unwind: no frame is pending */
    }
    if (s_ntag) {
        const int cls = s_tags[s_ntag - 1].cls;
        s_cls_cycles[cls] += cycles;
        HbEntry *e = entry(cls, s_tags[s_ntag - 1].pc);
        if (e) e->cycles += cycles; else s_dropped++;
    }
}

void interp_hb_stats_resume(int reason) {
    if (s_pend_kind >= 0) {
        s_reason[s_pend_kind][reason]++;
        s_pend_kind = -1;
    }
}

void interp_hb_stats_run_begin(bool resumed, uint64_t cycles) {
    if (!resumed) return;
    s_run_active = true;
    s_run_insns = 0;
    s_run_c0 = cycles;
}

void interp_hb_stats_run_end(uint64_t cycles) {
    if (!s_run_active) return;
    s_run_active = false;
    const int b = run_bucket(s_run_insns);
    s_run_hist[b][0]++;
    s_run_hist[b][1] += s_run_insns;
    s_run_hist[b][2] += cycles - s_run_c0;
}

void interp_hb_stats_insn(void) {
    if (s_run_active) s_run_insns++;
}

/* Counters of the edge stops (weak: unit harnesses that do not link them print 0). */
extern uint64_t g_cpu_aot_edge_slow_count __attribute__((weak));
extern uint64_t interp_bridge_refresh_inplace_count(void) __attribute__((weak));
extern uint64_t interp_bridge_edge_irq_count(void) __attribute__((weak));

static void hb_write(void) {
    FILE *f = fopen(s_path, "w");
    if (!f) return;
    fprintf(f, "# snesrecomp handback stats v1 (SNESRECOMP_HANDBACK_STATS)\n");
    fprintf(f, "steps %llu\n", (unsigned long long)s_steps);
    fprintf(f, "inplace %llu\n", (unsigned long long)s_inplace);
    fprintf(f, "dropped %llu\n", (unsigned long long)s_dropped);
    fprintf(f, "edge_slow %llu\n", (unsigned long long)(&g_cpu_aot_edge_slow_count ? g_cpu_aot_edge_slow_count : 0));
    fprintf(f, "refresh_inplace %llu\n", (unsigned long long)(interp_bridge_refresh_inplace_count ? interp_bridge_refresh_inplace_count() : 0));
    fprintf(f, "edge_irq %llu\n", (unsigned long long)(interp_bridge_edge_irq_count ? interp_bridge_edge_irq_count() : 0));
    for (int c = 1; c < HB_NCLS; c++)
        fprintf(f, "cls %d %s %llu %llu\n", c, s_cls_name[c],
                (unsigned long long)s_cls_count[c], (unsigned long long)s_cls_cycles[c]);
    for (int k = 0; k < 2; k++)
        for (int r = 0; r < HB_NREASON; r++)
            fprintf(f, "reason %s %s %llu\n", s_kind_name[k], s_reason_name[r],
                    (unsigned long long)s_reason[k][r]);
    for (int b = 0; b < HB_RUN_BUCKETS; b++)
        fprintf(f, "run %s %llu %llu %llu\n", s_run_name[b],
                (unsigned long long)s_run_hist[b][0], (unsigned long long)s_run_hist[b][1],
                (unsigned long long)s_run_hist[b][2]);
    for (uint32_t i = 0; i < HB_TAB_CAP; i++) {
        const HbEntry *e = &s_tab[i];
        if (!e->key) continue;
        fprintf(f, "at %d %06X %llu %llu\n", (int)((e->key >> 24) & 0x7Fu),
                e->key & 0xFFFFFFu, (unsigned long long)e->unwinds,
                (unsigned long long)e->cycles);
    }
    fclose(f);
}

static void hb_exit(void) {
    hb_write();
}

static void hb_init(void) {
    const char *p = getenv("SNESRECOMP_HANDBACK_STATS");
    if (!p || !*p) return;
    s_tab = calloc(HB_TAB_CAP, sizeof *s_tab);
    if (!s_tab) return;
    s_path = p;
    g_interp_hb_stats_on = true;
    atexit(hb_exit);
}

/* Startup registration, as SNES_MOD_CONSTRUCTOR does elsewhere. */
#if defined(_MSC_VER) && !defined(__clang__)
#pragma section(".CRT$XCU", read)
static void hb_ctor(void) { hb_init(); }
__declspec(allocate(".CRT$XCU")) static void (*hb_ctor_ptr)(void) = hb_ctor;
#elif defined(__GNUC__) || defined(__clang__)
static void hb_ctor(void) __attribute__((constructor));
static void hb_ctor(void) { hb_init(); }
#else
#error "handback stats need a supported constructor mechanism"
#endif
