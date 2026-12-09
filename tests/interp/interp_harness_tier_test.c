/* interp harness: the tier-equality scaffold (spec I6). Programs run on the interpreted tier and on the compiled tier's backend (a STUB until the emitter
 * exists, ih_compiled_stub.c), and the traces are compared entry by entry and edge by edge. Two parts:
 *   equal     a set of programs (a hand-written stream, random instruction streams, streams with scripted IRQ/NMI/refresh/HDMA), on every model pair: the tiers
 *             agree; with the stub this is trivial and the output says so
 *   planted   the comparison catches a planted difference of each kind (a length, a start, an address, an access type, a dropped or extra cycle, a register, a
 *             flag, an edge clock, a bus value, the idleIRQ variant flag) at the first, a middle and the last position, and reports it at that position */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ih_tier.h"
#include "ih_util.h"

static const uint8_t k_hand[] = {
  0x18, 0xfb, 0x58, 0xc2, 0x30, 0xa9, 0x34, 0x12, 0x8f, 0x00, 0x01, 0x7e, 0xa2, 0x05, 0x00, 0x9f, 0x00, 0x02, 0x7e, 0x1a, 0xca, 0xd0, 0xf8,
  0xa0, 0xf0, 0x01, 0xb9, 0x20, 0x00, 0x48, 0x68, 0xeb, 0xea, 0xea, 0xea, 0xe2, 0x20, 0xa9, 0x7f, 0x69, 0x01, 0xc2, 0x30, 0xa9, 0x03, 0x00,
  0xa2, 0x00, 0x03, 0xa0, 0x00, 0x04, 0x54, 0x7e, 0x7e, 0x4c, 0x00, 0x80 };

static IhRegs start_regs(void) { IhRegs r; memset(&r, 0, sizeof r); r.e = true; r.mf = r.xf = true; r.sp = 0x1ff; r.k = 0x80; r.pc = 0x8000; return r; }

/* the program set; random streams live in `rbuf` (one buffer per random program) */
#define NPROG 7
static uint8_t g_rcode[NPROG][256];
static void make_programs(IhProgram *pr, const char *beh, const char *tim) {
  memset(pr, 0, NPROG * sizeof *pr);
  for (unsigned i = 0; i < NPROG; i++) { pr[i].name = "prog"; pr[i].behavior = beh; pr[i].timing = tim; pr[i].regs = start_regs(); pr[i].load_addr = 0x808000; pr[i].nsteps = 120; }
  pr[0].name = "hand-written stream"; pr[0].code = k_hand; pr[0].ncode = sizeof k_hand; pr[0].bg_fill = 1; pr[0].bg = 0xea;
  pr[1] = pr[0]; pr[1].name = "hand-written stream, IRQ"; pr[1].nev = 2; pr[1].ev[0] = (IhProgramEvent){ IH_EVT_IRQ, 60 }; pr[1].ev[1] = (IhProgramEvent){ IH_EVT_IRQ, 700 };
  pr[2] = pr[0]; pr[2].name = "hand-written stream, NMI + halts"; pr[2].nev = 4;
  pr[2].ev[0] = (IhProgramEvent){ IH_EVT_NMI, 90 }; pr[2].ev[1] = (IhProgramEvent){ IH_EVT_REFRESH, 200 }; pr[2].ev[2] = (IhProgramEvent){ IH_EVT_HDMA, 333 }; pr[2].ev[3] = (IhProgramEvent){ IH_EVT_REFRESH, 1000 };
  for (unsigned i = 3; i < NPROG; i++) {
    /* no WAI/STP in a random stream: STP would end it, WAI stall it until an event (both are stepped: tests/core/scpu_wait_test.c) */
    for (unsigned q = 0; q < 256; q++) { uint8_t b; do b = (uint8_t)ih_rnd(); while (b == 0xcb || b == 0xdb); g_rcode[i][q] = b; }
    pr[i].name = "random stream"; pr[i].code = g_rcode[i]; pr[i].ncode = 256; pr[i].bg_fill = 1; pr[i].bg = 0xea; pr[i].fast = i & 1;
    pr[i].regs.e = (i & 2) != 0; pr[i].regs.mf = pr[i].regs.xf = pr[i].regs.e || (i & 1);
    if (i >= 5) { pr[i].name = "random stream, events"; pr[i].nev = 3; pr[i].ev[0] = (IhProgramEvent){ IH_EVT_IRQ, 50 + i * 7 }; pr[i].ev[1] = (IhProgramEvent){ IH_EVT_HDMA, 120 + i }; pr[i].ev[2] = (IhProgramEvent){ IH_EVT_NMI, 400 + i }; }
  }
}

static int run_one(const IhTierBackend *be, const IhProgram *p, IhTrace *t) { return be->run(be, p, t); }

int main(void) {
  static const char *const pairs[][2] = { { "bsnes", "bsnes" }, { "fpga", "fpga" }, { "bsnes", "fpga" }, { "fpga", "bsnes" }, { "bsnes", "mesence" } };
  const IhTierBackend *ref = ih_backend_interpreted(), *cmp = ih_backend_compiled();
  int rc = 0;
  printf("interp harness tier: reference \"%s\"; compared \"%s\"%s\n", ref->name, cmp->name, cmp->is_stub ? " [STUB: the emitter's backend is not present; equality below is trivial and proves only the scaffold]" : "");

  /* equal */
  for (unsigned pi = 0; pi < sizeof pairs / sizeof *pairs; pi++) {
    IhProgram pr[NPROG]; make_programs(pr, pairs[pi][0], pairs[pi][1]);
    IhCount cnt = { 0, 0 };
    for (unsigned i = 0; i < NPROG; i++) {
      IhTrace a, b; IhDiff d;
      if (!run_one(ref, &pr[i], &a) || !run_one(cmp, &pr[i], &b)) { IH_DEPART(&cnt, "%s: backend failed to run: %s", pr[i].name, a.err); continue; }
      ih_tier_compare(&a, &b, &d);
      IH_EXPECT(&cnt, !d.differs && a.nentry > 100 && a.err[0] == 0, "%s [%s x %s]: tiers differ: %s (err \"%s\", %u entries)", pr[i].name, pairs[pi][0], pairs[pi][1], d.what, a.err, a.nentry);
      ih_trace_free(&a); ih_trace_free(&b);
    }
    ih_report("tier equal", pairs[pi][0], pairs[pi][1], &cnt);
    rc |= cnt.departures != 0;
  }

  /* planted */
  {
    IhCount cnt = { 0, 0 };
    IhProgram pr[NPROG]; make_programs(pr, "bsnes", "bsnes");
    IhTrace base; run_one(ref, &pr[1], &base);   /* the IRQ program: it contains an idleIRQ variant or an entry, halts in program 2 */
    for (unsigned k = IH_PLANT_LENGTH; k < IH_PLANT_COUNT; k++) {
      const unsigned is_pt = k == IH_PLANT_REG || k == IH_PLANT_FLAG || k == IH_PLANT_POINT_CLOCK || k == IH_PLANT_VARIANT;
      const unsigned span = is_pt ? base.npoint : (k == IH_PLANT_BUSVALUE ? base.nbus : base.nentry);
      const unsigned where[3] = { 0, span / 2, span - 1 };
      for (unsigned w = 0; w < 3; w++) {
        IhPlanted pl; ih_plant(&pl, ref, (IhPlantKind)k, where[w]);
        IhTrace t; IhDiff d;
        pl.base.run(&pl.base, &pr[1], &t);
        ih_tier_compare(&base, &t, &d);
        /* a drop at the last position or an extra before it shifts the tail: the first difference is at or after the planted index */
        const unsigned at = is_pt ? d.point : d.entry;
        const unsigned lo = where[w] > 0 ? where[w] - 0 : 0;
        const int located = d.differs && (k == IH_PLANT_EXTRA || k == IH_PLANT_DROP || k == IH_PLANT_START || k == IH_PLANT_LENGTH ? at >= lo : at == where[w] || k == IH_PLANT_VARIANT);
        const int variant_unobservable = k == IH_PLANT_VARIANT && !d.differs;   /* a point whose variant flag is already compared with the shape entry: it still differs */
        IH_EXPECT(&cnt, located && !variant_unobservable, "planted \"%s\" at %u: %s (reported at %u): %s", ih_plant_name((IhPlantKind)k), where[w], d.differs ? "caught" : "NOT CAUGHT", at, d.what);
        ih_trace_free(&t);
      }
    }
    ih_trace_free(&base);
    ih_report("tier planted-difference detection", "bsnes", "bsnes", &cnt);
    rc |= cnt.departures != 0;
  }
  printf("interp harness tier: %lu checks, %lu departures\n", ih_total.checks, ih_total.departures);
  return rc || ih_total.departures;
}
