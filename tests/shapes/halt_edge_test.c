/* The 4-clock question (silo-inventory.md, 12b disagreement 1): does the old core check an HDMA request / a refresh point 4 clocks before a read's
 * end (interp_bridge.c bridge_hdma_place, `c->end - 4u` for reads) while it publishes the refresh at the end of the cycle holding its point
 * (bridge_sa1_publish_cycle)? Built against interp_bridge.c itself, on bridge_test.c's fixture.
 *   (A) publication: LDA abs from slow ROM (four 8-clock cycles, three reads + the data read); for every refresh point 0..39 the old core's REFRESH entry
 *       starts at the END of the cycle holding the point, reads included. The bsnes table does not follow it (D7: bsnes starts the stall 4 clocks before a
 *       read's end); the fpga table does. The check pins the old core's value and that the difference is exactly the first part of a read under bsnes.
 *   (B) placement: for every (refresh point, request time) the hook's answer (start, preempted) equals a model of the walk that uses the table's
 *       check lead, with lead 4 (old core, bsnes native) AND with lead 0 (fpga native): the answers are identical, so the end-4 check never
 *       changes where an HDMA lands; it only places the 40-clock stall 4 clocks earlier inside the read in the walk's own bookkeeping.
 * Per timing reference the same (the old core does not read it); the table's native column says which reference each rule belongs to. */
/* runner/src/sha256.c wraps recomp-mod-core's C++ rmod_sha256_bytes, which this build does not link: the capture journal digest is not under test */
#include <stddef.h>
#include <stdint.h>
__attribute__((weak)) int rmod_sha256_bytes(const void *data, size_t size, uint8_t out[32]) { (void)data; (void)size; for (int i = 0; i < 32; i++) out[i] = 0; return 0; }
#define main bridge_test_main
#include "../interp816/bridge_test.c"
#undef main
#include "snes/shapes/halt_shapes.h"

static const HaltShape *H(ShapeRef ref, HaltRole role) { unsigned n; const HaltShape *t = scpu_halt_shapes(ref, &n); return halt_shape_find(t, n, role); }

typedef struct { uint32_t end, speed; int read; } Cy;
static uint64_t model_step(uint64_t i0, uint32_t off, uint64_t refresh, uint64_t *shift) {
  uint64_t at = i0 + off + *shift;
  if (!*shift && refresh <= at) { *shift = 40; at += 40; }
  return at;
}
/* bridge_hdma_place's walk with the check lead read from a halt shape */
static int model_place(const HaltShape *hs, uint64_t i0, const Cy *c, unsigned n, uint32_t next_fetch, uint32_t second, uint64_t trigger, uint64_t refresh,
                       uint64_t *start, uint32_t *pre) {
  uint64_t shift = 0; unsigned seen = n;
  for (unsigned j = 0; j < n && seen == n; j++) {
    const uint64_t early = halt_shape_seen_check(hs, c[j].end, c[j].speed, c[j].read, UINT64_MAX);   /* the end-4 check exists for reads */
    if (c[j].read && c[j].speed > 4u && early != c[j].end && model_step(i0, (uint32_t)early + 0u, refresh, &shift) >= trigger) seen = j;
    else if (model_step(i0, c[j].end, refresh, &shift) >= trigger) seen = j;
  }
  if (seen == n) return 0;
  uint64_t end = i0 + c[n - 1].end + shift;
  if (seen + 1u < n) end = model_step(i0, c[seen + 1u].end, refresh, &shift);
  else { const uint64_t e = end + next_fetch; end = !shift && refresh <= e ? e + 40u : e; }
  *start = end;
  *pre = seen + 2u < n ? c[seen + 2u].speed : seen + 2u == n ? next_fetch : second;
  return 1;
}

int main(int argc, char **argv) {
  const unsigned stride = argc > 1 ? (unsigned)atoi(argv[1]) : 1u;   /* grid step for the (B) sweep */
  setenv("SNESRECOMP_HANDBACK_INPLACE", "1", 1);
  setenv("SNESRECOMP_AOT_LOG_CHECK", "1", 1);
  const char *journal = "tier2_halt_edge_test.jsonl";
  remove(journal);
  setenv("SNESRECOMP_TIER2_JOURNAL", journal, 1);
  interp_bridge_set_diagnostics(1);
  RAM = malloc(MEMSZ);
  g_test_cart.type = CART_LOROM;
  g_test_snes.cart = &g_test_cart;
  g_test_cart.logPublishes = true; g_test_cart.noteCpuCycle = note_cpu_cycle; g_test_cart.noteCpuPattern = note_cpu_pattern;   /* a board that keeps the log (SA-1 style) */
  static const uint8_t code[] = { 0xAD, 0x00, 0x90, 0x60 };   /* LDA $9000 ; RTS, from $00:8000 (slow ROM: 8-clock cycles) */
  static const Cy cy[4] = { {8, 8, 1}, {16, 8, 1}, {24, 8, 1}, {32, 8, 1} };
  const uint64_t base = 1000;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    g_test_cart.logPublishes = true; g_test_cart.noteCpuCycle = note_cpu_cycle; g_test_cart.noteCpuPattern = note_cpu_pattern;
    const HaltShape *rf = H((ShapeRef)r, HALT_ROLE_REFRESH), *hl = H((ShapeRef)r, HALT_ROLE_HDMA_LINE);
    /* (A) */
    for (unsigned p = 0; p <= 32; p++) {
      memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
      g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c);
      load(0x8000, code, sizeof code);
      cpu_push_jsr_return_frame(&g_c);
      g_c.master_cycles = base;
      g_test_refresh_point = base + p;
      g_test_halt_note = false; g_sync_n = 0;
      (void)interp_bridge_run(&g_c, 0x008000);
      g_test_refresh_point = UINT64_MAX;
      unsigned want_c = 0; while (cy[want_c].end < p) want_c++;
      bool found = false; uint64_t at = 0;
      for (unsigned i = 0; i < g_sync_n && i < sizeof g_sync_log / sizeof *g_sync_log; i++)
        if (g_sync_log[i].kind == SA1_CPU_CYCLE_REFRESH) { found = true; at = g_sync_log[i].start; break; }
      /* the old core publishes at the end of the cycle holding the point under both references (the referee, bridge_sa1_publish_cycle); the TABLE is the
       * reference's own rule: bsnes starts the stall inside the read's step sequence, 4 clocks before its end (spec D7, facts/dma-bsnes-conformance.md), fpga at the
       * cycle end */
      const uint64_t table = base + halt_shape_publish_at(rf, cy[want_c].end, cy[want_c].speed, cy[want_c].read, p);
      const bool in_first_part = p <= cy[want_c].end - 4u;
      const uint64_t native = base + (rf->native_publish_rule == HALT_PUBLISH_MID_READ && cy[want_c].read && in_first_part ? cy[want_c].end - 4u : cy[want_c].end);
      CHECK(found && at == base + cy[want_c].end, "(A) point +%u: the old core published at +%lld, cycle end +%u", p, found ? (long long)(at - base) : -1ll, cy[want_c].end);
      CHECK(table == native, "(A) point +%u: the %s table publishes at the reference's own point", p, shape_ref_name((ShapeRef)r));
      CHECK((table != at) == (r == SHAPE_REF_BSNES && in_first_part), "(A) the old core's publication differs from the %s table exactly for points in a read's first part (bsnes only)", shape_ref_name((ShapeRef)r));
    }
    /* (B) on a plain board: a board that keeps the log clamps the halt to the instruction's end (bridge_hdma_cut_tail, silo-inventory 12b disagreement 2) */
    g_test_cart.logPublishes = false; g_test_cart.noteCpuCycle = NULL; g_test_cart.noteCpuPattern = NULL;
    static const uint32_t leads[2] = { 4, 0 };
    for (unsigned p = 0; p <= 40; p += stride)
      for (unsigned T = 1; T <= 46; T += stride) {
        memset(RAM, 0, MEMSZ); init_cpu(); g_aot_called = 0;
        g_c.emulation = 0; g_c.m_flag = 1; g_c.x_flag = 1; cpu_mirrors_to_p(&g_c);
        load(0x8000, code, sizeof code);
        cpu_push_jsr_return_frame(&g_c);
        g_c.master_cycles = base;
        g_test_refresh_point = p == 40 ? UINT64_MAX : base + p;
        g_hdma_probe_n = 1; g_hdma_probe_at[0] = base + T; g_hdma_probe_ok[0] = false;
        (void)interp_bridge_run(&g_c, 0x008000);
        g_test_refresh_point = UINT64_MAX;
        const uint64_t refresh = p == 40 ? UINT64_MAX : base + p;
        bool agree_old = true; uint64_t first_start = 0; uint32_t first_pre = 0; int first_ok = -1;
        for (unsigned k = 0; k < 2; k++) {
          HaltShape probe = *hl; probe.seen_check_read_lead = leads[k];
          uint64_t st = 0; uint32_t pre = 0;
          const int ok = model_place(&probe, base, cy, 4, 8, 6, base + T, refresh, &st, &pre);
          if (first_ok < 0) { first_ok = ok; first_start = st; first_pre = pre; if (ok != g_hdma_probe_ok[0] || (ok && (st != g_hdma_probe_start[0] || pre != g_hdma_probe_cc[0]))) agree_old = false; }
          CHECK(ok == first_ok && (!ok || (st == first_start && pre == first_pre)), "(B) point %u request +%u: lead %u gives (%d, %llu, %u), lead 4 gives (%d, %llu, %u)", p, T, leads[k], ok, (unsigned long long)st, pre, first_ok, (unsigned long long)first_start, first_pre);
        }
        CHECK(agree_old, "(B) point %u request +%u: the old core's answer (%d, %llu, %u) equals the model with the old core's lead", p, T, g_hdma_probe_ok[0], (unsigned long long)g_hdma_probe_start[0], g_hdma_probe_cc[0]);
      }
  }
  printf("halt_edge_test: %d/%d checks passed\n", g_check - g_fail, g_check);
  remove(journal);
  return g_fail ? 1 : 0;
}
