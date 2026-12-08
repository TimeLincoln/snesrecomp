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

#ifdef SNESRECOMP_RAM_PROBE   /* compile-time opt-in (-DSNESRECOMP_RAM_PROBE=1); the probe is off in every normal build */
/* ======================= RAM probe (throwaway; SNESRECOMP_RAM_PROBE=FILE) ======================= */
#include "ram_probe.h"
#include <string.h>
#include <unistd.h>
#include <sys/syscall.h>
#include <linux/perf_event.h>
#include "../common_rtl.h"
#include "cart.h"
#include "snes.h"
extern Snes *g_snes;
extern uint64_t g_interp_bridge_steps;

bool g_rp_on;
static const uint32_t rp_size[RP_NSP] = {0x20000, 0x800, 0x100000, 0};
static const char *const rp_name[RP_NSP] = {"wram", "iram", "bwram", "other"};
typedef struct {
    uint32_t key; uint8_t len, first[4], cur[4];
    uint32_t n, nv0, nchg, nentry;
    uint64_t cyc, cyc_v0, cyc_cold, cyc_chg, cyc_warm, cyc_g256, cyc_g64, cyc_skip;
    uint64_t n_cold, n_warm, n_g256, n_g64;
    uint64_t ir, ir_n, wr_same, wr_diff;
    uint8_t fk[4];
    uint32_t dg256[2], dg64[2];
} RpRec;
#define RP_CAP (1u << 16)
static RpRec *rp_tab; static uint32_t rp_nrec;
static uint32_t *rp_xown[RP_NSP];   /* byte -> rec index + 1 */
static uint8_t *rp_wk[RP_NSP], *rp_cp256[RP_NSP], *rp_cp64[RP_NSP];
static uint32_t *rp_pg256[RP_NSP], *rp_pg64[RP_NSP];
static uint8_t *rp_live[RP_NSP];
static uint32_t rp_live_sz[RP_NSP];
static const char *rp_path;
static int rp_fc, rp_fa;
static uint64_t rp_ir0;
/* totals */
static uint64_t rp_wr_total[RP_NSP][RK_N], rp_wr_cp256[RP_NSP], rp_wr_cp64[RP_NSP], rp_wr_codebyte[RP_NSP], rp_wr_codebyte_diff[RP_NSP];
static uint64_t rp_sc_steps, rp_sc_cyc, rp_sc_ram_steps[RP_NSP], rp_sc_ram_cyc[RP_NSP], rp_replayed_all, rp_replayed_ram[RP_NSP];
static uint64_t rp_sa_steps, rp_sa_clk, rp_sa_ram_steps[RP_NSP], rp_sa_ram_clk[RP_NSP], rp_sa_skip_ram_clk[RP_NSP];
static uint64_t rp_ir_ram_sum[2], rp_ir_ram_n[2], rp_ir_rom_sum[2], rp_ir_rom_n[2];   /* [0] S-CPU, [1] SA-1 */
static uint64_t rp_ir_ram_cnt[2], rp_ir_rom_cnt[2];
/* S-CPU step state */
static int rp_cs_ram = -1; static uint32_t rp_cs_off; static RpRec *rp_cs_rec; static int rp_cs_sampled; static uint64_t rp_cs_c0;
static int rp_in_step; static uint8_t rp_cur_op; static int rp_last_space = -1;
static int rp_prev_valid[2] = {0, 0}, rp_prev_space[2]; static uint32_t rp_prev_off[2];
static int rp_sa_sampled; static uint64_t rp_sa_c0;
static uint32_t rp_pcval; static uint8_t rp_cs_b[4]; static unsigned rp_cs_len;

static int rp_open(unsigned long long pmu) {
    struct perf_event_attr a; memset(&a, 0, sizeof a);
    a.type = PERF_TYPE_HARDWARE; a.size = sizeof a; a.config = PERF_COUNT_HW_INSTRUCTIONS | (pmu << 32);
    a.exclude_kernel = 1; a.exclude_hv = 1;
    return (int)syscall(SYS_perf_event_open, &a, 0, -1, -1, 0);
}
static uint64_t rp_ir(void) {
    uint64_t c = 0, a = 0;
    if (rp_fc >= 0 && read(rp_fc, &c, 8) != 8) c = 0;
    if (rp_fa >= 0 && read(rp_fa, &a, 8) != 8) a = 0;
    return c + a;
}
unsigned rp_op_len_impl(uint8_t op, int mf, int xf);

static RpRec *rp_find(uint32_t key, bool *isnew) {
    uint32_t h = (key * 2654435761u) >> 16;
    for (uint32_t i = 0; i < RP_CAP; i++) {
        RpRec *e = &rp_tab[(h + i) & (RP_CAP - 1)];
        if (e->key == key) { *isnew = false; return e; }
        if (!e->key) { e->key = key; *isnew = true; rp_nrec++; return e; }
    }
    return NULL;
}
static uint32_t rp_idx(const RpRec *r) { return (uint32_t)(r - rp_tab); }

void rp_write(int space, uint32_t off, uint8_t val, int kind) {
    if (!g_rp_on || space >= RP_OTHER) return;
    off &= rp_size[space] - 1;
    rp_wk[space][off] = (uint8_t)kind;
    rp_wr_total[space][kind]++;
    if (rp_cp256[space][off >> 8]) { rp_wr_cp256[space]++; rp_pg256[space][off >> 8]++; }
    if (rp_cp64[space][off >> 6]) { rp_wr_cp64[space]++; rp_pg64[space][off >> 6]++; }
    uint32_t o = rp_xown[space][off];
    if (o) {
        RpRec *r = &rp_tab[o - 1];
        uint32_t i = off - (r->key & 0xFFFFFFu);
        if (i < 4) {
            rp_wr_codebyte[space]++;
            if (val == r->cur[i]) r->wr_same++; else { r->wr_diff++; rp_wr_codebyte_diff[space]++; }
        }
    }
}
void rp_cpu_write(uint32_t off, uint8_t val) {
    rp_write(RP_WRAM, off, val, rp_in_step ? ((rp_cur_op == 0x54 || rp_cur_op == 0x44) ? RK_MOVE : RK_STORE_I) : RK_STORE_C);
}
void rp_dma_write(uint32_t off, uint8_t val) { rp_write(RP_WRAM, off, val, RK_DMA); }

/* record one execution; returns the rec */
static RpRec *rp_exec(int space, uint32_t off, unsigned len, const uint8_t *b, uint64_t cyc, int side) {
    bool isnew;
    const uint32_t key = ((uint32_t)(space + 1) << 24) | (off & 0xFFFFFFu);
    RpRec *r = rp_find(key, &isnew);
    if (!r) return NULL;
    const uint32_t m = rp_size[space] - 1;
    const uint32_t pa = (off & m) >> 8, pb = ((off + len - 1) & m) >> 8, qa = (off & m) >> 6, qb = ((off + len - 1) & m) >> 6;
    r->n++; r->cyc += cyc;
    if (isnew) {
        r->len = (uint8_t)len; memcpy(r->first, b, len); memcpy(r->cur, b, len);
        for (unsigned i = 0; i < len; i++) { r->fk[i] = rp_wk[space][(off + i) & m]; rp_xown[space][(off + i) & m] = rp_idx(r) + 1; }
        rp_cp256[space][pa] = 1; rp_cp256[space][pb] = 1; rp_cp64[space][qa] = 1; rp_cp64[space][qb] = 1;
        r->n_cold++; r->cyc_cold += cyc; r->nv0++; r->cyc_v0 += cyc;
        goto snap;
    }
    {
        const bool eq = !memcmp(r->cur, b, len);
        if (!memcmp(r->first, b, len)) { r->nv0++; r->cyc_v0 += cyc; }
        if (!eq) {
            r->nchg++; r->cyc_chg += cyc; memcpy(r->cur, b, len);
            for (unsigned i = 0; i < len; i++) rp_xown[space][(off + i) & m] = rp_idx(r) + 1;
            goto snap;
        }
        r->n_warm++; r->cyc_warm += cyc;
        if (rp_pg256[space][pa] == r->dg256[0] && rp_pg256[space][pb] == r->dg256[1]) { r->n_g256++; r->cyc_g256 += cyc; }
        else { r->dg256[0] = rp_pg256[space][pa]; r->dg256[1] = rp_pg256[space][pb]; }
        if (rp_pg64[space][qa] == r->dg64[0] && rp_pg64[space][qb] == r->dg64[1]) { r->n_g64++; r->cyc_g64 += cyc; }
        else { r->dg64[0] = rp_pg64[space][qa]; r->dg64[1] = rp_pg64[space][qb]; }
        goto entry;
    }
snap:
    r->dg256[0] = rp_pg256[space][pa]; r->dg256[1] = rp_pg256[space][pb];
    r->dg64[0] = rp_pg64[space][qa]; r->dg64[1] = rp_pg64[space][qb];
entry:
    if (!(rp_prev_valid[side] && rp_prev_space[side] == space &&
          (off > rp_prev_off[side] ? off - rp_prev_off[side] : rp_prev_off[side] - off) <= 32)) r->nentry++;
    return r;
}

void rp_sa1_mem(uint8_t *iram, uint32_t isz, uint8_t *bwram, uint32_t bsz) {
    rp_live[RP_IRAM] = iram; rp_live_sz[RP_IRAM] = isz; rp_live[RP_BWRAM] = bwram; rp_live_sz[RP_BWRAM] = bsz;
}

void rp_scpu_begin(uint32_t pc24, int mf, int xf) {
    const uint8_t bank = (uint8_t)(pc24 >> 16); const uint16_t addr = (uint16_t)pc24;
    int space = -1; uint32_t off = 0;
    if (bank == 0x7E || bank == 0x7F) { space = RP_WRAM; off = ((uint32_t)(bank & 1) << 16) | addr; }
    else if ((bank & 0x7F) < 0x40 && addr < 0x2000) { space = RP_WRAM; off = addr; }
    else if (g_snes && g_snes->cart && g_snes->cart->sa1 &&
             ((bank >= 0x40 && bank < 0x50) || ((bank & 0x7F) < 0x40 && ((addr >= 0x3000 && addr < 0x3800) || (addr >= 0x6000 && addr < 0x8000))))) { space = RP_OTHER; off = pc24; }
    rp_cs_ram = space; rp_cs_off = off; rp_cs_rec = NULL; rp_cs_sampled = 0; rp_last_space = space; rp_in_step = 1;
    rp_pcval = pc24;
    static uint32_t cnt_ram, cnt_rom;
    if (space >= 0) {
        if (!((++cnt_ram) & 3u)) { rp_cs_sampled = 1; rp_cs_c0 = rp_ir(); }
        if (space == RP_WRAM) {
            const uint8_t op = g_ram[off];
            rp_cur_op = op;
            unsigned len = rp_op_len(op, mf, xf);
            uint8_t b[4] = {0, 0, 0, 0};
            for (unsigned i = 0; i < len; i++) b[i] = g_ram[(off + i) & 0x1FFFF];
            memcpy(rp_cs_b, b, 4); rp_cs_len = len;
            return;
        }
        rp_prev_valid[0] = 0;
        return;
    }
    rp_cur_op = 0; rp_prev_valid[0] = 0;
    if (!((++cnt_rom) & 63u)) { rp_cs_sampled = 1; rp_cs_c0 = rp_ir(); }
}
void rp_scpu_end(int cyc) {
    uint64_t d = 0;
    if (rp_cs_sampled) d = rp_ir() - rp_cs_c0;
    rp_in_step = 0;
    rp_sc_steps++; rp_sc_cyc += (uint64_t)cyc;
    if (rp_cs_ram >= 0) { rp_sc_ram_steps[rp_cs_ram]++; rp_sc_ram_cyc[rp_cs_ram] += (uint64_t)cyc; }
    if (rp_cs_ram == RP_WRAM) {
        rp_cs_rec = rp_exec(RP_WRAM, rp_cs_off, rp_cs_len, rp_cs_b, (uint64_t)cyc, 0);
        rp_prev_valid[0] = 1; rp_prev_space[0] = RP_WRAM; rp_prev_off[0] = rp_cs_off;
    }
    if (rp_cs_sampled) {
        if (rp_cs_ram >= 0) { rp_ir_ram_sum[0] += d; rp_ir_ram_n[0]++; if (rp_cs_rec) { rp_cs_rec->ir += d; rp_cs_rec->ir_n++; } }
        else { rp_ir_rom_sum[0] += d; rp_ir_rom_n[0]++; }
    }
}
void rp_replayed(uint64_t n) {
    rp_replayed_all += n;
    if (rp_last_space >= 0) rp_replayed_ram[rp_last_space] += n;
}
void rp_sa1_begin(void) {
    static uint32_t cnt;
    rp_sa_sampled = 0;
    if (!((++cnt) & 15u)) { rp_sa_sampled = 1; rp_sa_c0 = rp_ir(); }
}
static uint64_t rp_sa_d;
static void rp_sa1_sample(int ram, RpRec *r) {
    if (!rp_sa_sampled) return;
    const uint64_t d = rp_sa_d;
    rp_sa_sampled = 0;
    if (ram) { rp_ir_ram_sum[1] += d; rp_ir_ram_n[1]++; if (r) { r->ir += d; r->ir_n++; } }
    else { rp_ir_rom_sum[1] += d; rp_ir_rom_n[1]++; }
}
void rp_sa1_other(uint32_t clocks, uint32_t pc24) {
    if (rp_sa_sampled) rp_sa_d = rp_ir() - rp_sa_c0;
    (void)pc24; rp_sa_steps++; rp_sa_clk += clocks; rp_prev_valid[1] = 0;
    rp_sa1_sample(0, NULL);
}
void rp_sa1_end(int space, uint32_t off, const uint8_t *b4, int mf, int xf, uint32_t clocks, uint32_t pc24) {
    (void)pc24;
    if (rp_sa_sampled) rp_sa_d = rp_ir() - rp_sa_c0;
    rp_sa_steps++; rp_sa_clk += clocks;
    rp_sa_ram_steps[space]++; rp_sa_ram_clk[space] += clocks;
    unsigned len = rp_op_len(b4[0], mf, xf);
    RpRec *r = rp_exec(space, off, len, b4, clocks, 1);
    rp_prev_valid[1] = 1; rp_prev_space[1] = space; rp_prev_off[1] = off;
    rp_sa1_sample(1, r);
}
void rp_sa1_skip(int space, uint32_t off, uint64_t clocks) {
    rp_sa_skip_ram_clk[space] += clocks;
    bool isnew; RpRec *r = rp_find(((uint32_t)(space + 1) << 24) | (off & 0xFFFFFFu), &isnew);
    if (r && !isnew) r->cyc_skip += clocks;
}

/* ---- report ---- */
static int rp_cmp(const void *a, const void *b) { uint32_t x = (*(const RpRec * const *)a)->key, y = (*(const RpRec * const *)b)->key; return x < y ? -1 : x > y; }
static void rp_report(void) {
    FILE *f = fopen(rp_path, "w");
    if (!f) return;
    const uint64_t ir_end = rp_ir();
    fprintf(f, "total_ir %llu\n", (unsigned long long)(ir_end - rp_ir0));
    fprintf(f, "scpu steps %llu cyc %llu replayed %llu\n", (unsigned long long)rp_sc_steps, (unsigned long long)rp_sc_cyc, (unsigned long long)rp_replayed_all);
    for (int s = 0; s < RP_NSP; s++)
        fprintf(f, "scpu_ram %s steps %llu cyc %llu replayed %llu\n", rp_name[s], (unsigned long long)rp_sc_ram_steps[s], (unsigned long long)rp_sc_ram_cyc[s], (unsigned long long)rp_replayed_ram[s]);
    fprintf(f, "sa1 steps %llu clk %llu\n", (unsigned long long)rp_sa_steps, (unsigned long long)rp_sa_clk);
    for (int s = 0; s < RP_NSP; s++)
        fprintf(f, "sa1_ram %s steps %llu clk %llu skipclk %llu\n", rp_name[s], (unsigned long long)rp_sa_ram_steps[s], (unsigned long long)rp_sa_ram_clk[s], (unsigned long long)rp_sa_skip_ram_clk[s]);
    for (int k = 0; k < 2; k++)
        fprintf(f, "ir_sample %s ram_n %llu ram_sum %llu rom_n %llu rom_sum %llu\n", k ? "sa1" : "scpu", (unsigned long long)rp_ir_ram_n[k], (unsigned long long)rp_ir_ram_sum[k], (unsigned long long)rp_ir_rom_n[k], (unsigned long long)rp_ir_rom_sum[k]);
    for (int s = 0; s < 3; s++) {
        fprintf(f, "writes %s", rp_name[s]);
        for (int k = 0; k < RK_N; k++) fprintf(f, " k%d=%llu", k, (unsigned long long)rp_wr_total[s][k]);
        fprintf(f, " to_codepage256=%llu to_codepage64=%llu to_codebytes=%llu to_codebytes_changed=%llu\n", (unsigned long long)rp_wr_cp256[s], (unsigned long long)rp_wr_cp64[s], (unsigned long long)rp_wr_codebyte[s], (unsigned long long)rp_wr_codebyte_diff[s]);
    }
    RpRec **v = malloc(sizeof *v * (rp_nrec + 1)); uint32_t n = 0;
    for (uint32_t i = 0; i < RP_CAP; i++) if (rp_tab[i].key) v[n++] = &rp_tab[i];
    qsort(v, n, sizeof *v, rp_cmp);
    const uint8_t *rom = g_snes && g_snes->cart ? g_snes->cart->rom : NULL; const uint32_t romsz = rom ? g_snes->cart->romSize : 0;
    uint32_t i = 0;
    while (i < n) {
        const int sp = (int)(v[i]->key >> 24) - 1; const uint32_t start = v[i]->key & 0xFFFFFFu;
        uint32_t end = start + v[i]->len, j = i + 1;
        while (j < n && (int)(v[j]->key >> 24) - 1 == sp && (v[j]->key & 0xFFFFFFu) <= end + 8) { uint32_t e2 = (v[j]->key & 0xFFFFFFu) + v[j]->len; if (e2 > end) end = e2; j++; }
        RpRec t; memset(&t, 0, sizeof t);
        uint32_t nrec = j - i; uint64_t kinds[RK_N] = {0};
        for (uint32_t q = i; q < j; q++) { RpRec *r = v[q]; t.n += r->n; t.cyc += r->cyc; t.cyc_v0 += r->cyc_v0; t.cyc_cold += r->cyc_cold; t.cyc_chg += r->cyc_chg; t.cyc_warm += r->cyc_warm; t.cyc_g256 += r->cyc_g256; t.cyc_g64 += r->cyc_g64; t.cyc_skip += r->cyc_skip; t.nentry += r->nentry; t.nchg += r->nchg; t.wr_same += r->wr_same; t.wr_diff += r->wr_diff; t.ir += r->ir; t.ir_n += r->ir_n; t.n_cold += r->n_cold; t.n_warm += r->n_warm; t.nv0 += r->nv0; kinds[r->fk[0] % RK_N]++; }
        uint32_t len = end - start; uint8_t *img = malloc(len + 1); uint8_t *known = calloc(len + 1, 1);
        for (uint32_t k = 0; k < len; k++) img[k] = (sp == RP_WRAM) ? g_ram[(start + k) & 0x1FFFF] : (rp_live[sp] && rp_live_sz[sp] ? rp_live[sp][(start + k) % rp_live_sz[sp]] : 0);
        for (uint32_t q = i; q < j; q++) { uint32_t o = (v[q]->key & 0xFFFFFFu) - start; for (unsigned b = 0; b < v[q]->len; b++) { img[o + b] = v[q]->first[b]; known[o + b] = 1; } }
        long full = -1; unsigned nfull = 0; uint32_t segbytes = 0, segtot = 0;
        if (rom && len >= 6 && sp != RP_OTHER) {
            const uint8_t *p = rom; uint32_t left = romsz;
            while (left >= len) { const uint8_t *h = memmem(p, left, img, len); if (!h) break; if (full < 0) full = h - rom; nfull++; if (nfull > 8) break; left -= (uint32_t)(h - p) + 1; p = h + 1; }
            for (uint32_t k = 0; k < len;) { if (!known[k]) { k++; continue; } uint32_t e = k; while (e < len && known[e]) e++; segtot += e - k; if (e - k >= 6 && memmem(rom, romsz, img + k, e - k)) segbytes += e - k; k = e; }
        }
        fprintf(f, "range %s %06x-%06x recs %u bytes %u n %llu cyc %llu entries %llu cold %llu chg %llu warm %llu g256 %llu g64 %llu v0 %llu skip %llu ir_sum %llu ir_n %llu wr_same %llu wr_diff %llu nchg %u rom %s%lx nrom %u seg %u/%u fk",
                rp_name[sp], start, end, nrec, len, (unsigned long long)t.n, (unsigned long long)t.cyc, (unsigned long long)t.nentry, (unsigned long long)t.cyc_cold, (unsigned long long)t.cyc_chg, (unsigned long long)t.cyc_warm, (unsigned long long)t.cyc_g256, (unsigned long long)t.cyc_g64, (unsigned long long)t.cyc_v0, (unsigned long long)t.cyc_skip, (unsigned long long)t.ir, (unsigned long long)t.ir_n, (unsigned long long)t.wr_same, (unsigned long long)t.wr_diff, (unsigned)t.nchg, full < 0 ? "-" : "@", full < 0 ? 0 : (unsigned long)full, nfull, segbytes, segtot);
        for (int k = 0; k < RK_N; k++) fprintf(f, " %llu", (unsigned long long)kinds[k]);
        fprintf(f, "\n");
        free(img); free(known);
        i = j;
    }
    free(v);
    fclose(f);
}
static void rp_init(void) {
    const char *p = getenv("SNESRECOMP_RAM_PROBE");
    if (!p || !*p) return;
    rp_path = p;
    rp_tab = calloc(RP_CAP, sizeof *rp_tab);
    for (int s = 0; s < 3; s++) {
        rp_xown[s] = calloc(rp_size[s], 4); rp_wk[s] = calloc(rp_size[s], 1);
        rp_cp256[s] = calloc(rp_size[s] / 256 + 1, 1); rp_cp64[s] = calloc(rp_size[s] / 64 + 1, 1);
        rp_pg256[s] = calloc(rp_size[s] / 256 + 1, 4); rp_pg64[s] = calloc(rp_size[s] / 64 + 1, 4);
    }
    rp_fc = rp_open(4); rp_fa = rp_open(10);
    rp_ir0 = rp_ir();
    g_rp_on = true;
    atexit(rp_report);
}
static void rp_ctor(void) __attribute__((constructor));
static void rp_ctor(void) { rp_init(); }
#endif /* SNESRECOMP_RAM_PROBE */
