#define _POSIX_C_SOURCE 200809L
/* The idleIRQ variant follows the shape table's variant rows (spec I1, 5.2): the cycle that becomes a read of PC is the one where the table's S65_X_IRQ entry
 * differs from the nominal one, at the bus speed of PC's region and the MEMSEL in effect. bsnes and fpga: the last cycle of the 31 two-cycle implied opcodes;
 * mesence: also XBA and STP, at their FIRST internal cycle (MesenCE SnesCpu.Shared.h:388-396 IdleOrRead from AddrMode_Imp; facts/mesence-conformance.md 2,
 * MESENCE_STP_XBA_IDLE_IRQ). An IRQ pending from the start (due 0, I clear), every model, slow ROM ($00) and fast ROM ($80, MEMSEL 1), native M8X8:
 *   - the reference: the table's variant entry, each cycle at its kind's length (a read of PC + idx at the region's speed, an internal cycle at the model's);
 *   - per instruction, interpreted (core_scpu_step) and compiled (core_bridge_publish_insn), and in a composed block (core_bridge_publish_block, cut at the
 *     member): the first unit equals the reference cycle by cycle, and the three extents agree; the interrupt entry follows.
 * STP is not stepped here (its own test: the wait). Synthetic code only. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; CoreBridge br; CoreInterruptEvent irq; } Rig;
static void rig_init(Rig *r, const ShapeModel *m, uint32_t pc24, uint8_t op, int fast) {
  memset(r, 0, sizeof *r);
  core_plain_bus_init(&r->pb, &r->bus);
  r->pb.mem[pc24] = op; memset(r->pb.mem + pc24 + 1, 0xea, 8);
  r->pb.mem[0xffee] = 0x00; r->pb.mem[0xffef] = 0x90; r->pb.mem[0x9000] = 0x40;
  core_scpu_init(&r->c, &r->bus, m); core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  r->c.fast = fast;
  core_bridge_init(&r->br, &r->s, &r->s.member[0], &r->c);
  CoreMachineState st; memset(&st, 0, sizeof st);
  st.pc24 = pc24; st.sp = 0x01ff; st.e = 0; st.flags = 0x30;   /* native M8 X8, I clear */
  core_bridge_handback(&r->br, &st);
  core_scpu_irq_init(&r->irq, &r->c, QM_EVENT_IRQ, 0, 1); core_sched_schedule(&r->s, &r->irq.irq.ev);
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }

static unsigned g_cases, g_read_not_last;
static void one(const char *model, uint8_t op, uint32_t pc24, int fast) {
  const ShapeModel *m = shape_model_find(model);
  const unsigned mode = 1;
  const uint32_t key = S65_KEY(op, mode, S65_CLS_INSN, 0);
  const Shape65Table *t = shape65_for(m);
  const int has = shape65_irq_idle_reads_pc(t, op, mode) && shape_model_idle_reads_pc(m, QM_EVENT_IRQ);
  const S65Shape *sh = shape65_lookup(t, key, has ? S65_X_IRQ : 0);
  /* the reference from the table */
  QmEntry ref[CORE_SCPU_MAX_CYCLES]; uint64_t at = 0;
  for (unsigned i = 0; i < sh->sh.n; i++) {
    const unsigned k = sh->sh.c[i].kind;
    const uint32_t a = k == AOT_CY_INTERNAL ? 0 : (pc24 & 0xff0000u) | ((pc24 + sh->sh.c[i].idx) & 0xffffu);
    ref[i].start = at; ref[i].length = k == AOT_CY_INTERNAL ? m->internal_clocks : shape_bus_clocks(m, a, fast); ref[i].arg = a;
    ref[i].reserved = core_scpu_kind_type(k);
    at += ref[i].length;
    if (has && i + 1 < sh->sh.n && k != AOT_CY_INTERNAL && shape65_lookup(t, key, 0)->sh.c[i].kind == AOT_CY_INTERNAL) g_read_not_last++;
  }
  uint64_t ext[3];
  for (int p = 0; p < 3; p++) {
    Rig r; rig_init(&r, m, pc24, op, fast);
    if (p == 0) core_scpu_step(&r.s, &r.s.member[0], &r.c);
    else if (p == 1) {
      uint32_t ad[CORE_SCPU_MAX_CYCLES]; const S65Shape *nom = shape65_lookup(t, key, 0);
      for (unsigned i = 0; i < nom->sh.n; i++) ad[i] = nom->sh.c[i].kind == AOT_CY_INTERNAL ? 0 : (pc24 & 0xff0000u) | ((pc24 + nom->sh.c[i].idx) & 0xffffu);
      interp816_runOpcode(r.c.cpu);
      CHECK(core_bridge_publish_insn(&r.br, key, 0, ad, nom->sh.n) != 0);
    } else {
      QmBlockMember bm[3]; for (unsigned i = 0; i < 3; i++) bm[i] = (QmBlockMember){ i ? S65_KEY(0xea, mode, S65_CLS_INSN, 0) : key, pc24 + i, 0 };
      QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, bm, 3 };
      QmBlockUnit blk; QmEdge edges[256];
      CHECK(core_bridge_publish_block(&r.br, &blk, &def, edges, 256) != 0);
      CHECK(blk.def->member_count == 1);   /* cut at the first member: the IRQ is taken after it */
    }
    ext[p] = core_log_clock(&r.c.log);
    if (p < 2) {   /* the per-instruction units: cycle by cycle */
      CHECK(r.c.log.count == sh->sh.n);
      for (unsigned i = 0; i < r.c.log.count && i < sh->sh.n; i++) {
        const QmEntry *e = &r.c.log.e[i];
        if (e->start != ref[i].start || e->length != ref[i].length || e->arg != ref[i].arg || e->reserved != ref[i].reserved) {
          fprintf(stderr, "FAIL %s op %02x %06x fast %d %s: cycle %u type %u adr %06x %llu+%llu, table variant type %u adr %06x %llu+%llu\n", model, op, pc24, fast,
                  p ? "compiled" : "interp", i, e->reserved, e->arg, (unsigned long long)e->start, (unsigned long long)e->length, ref[i].reserved, ref[i].arg,
                  (unsigned long long)ref[i].start, (unsigned long long)ref[i].length);
          g_fail++; break;
        }
      }
    }
    CHECK(r.c.cpu->irqWanted);   /* taken next */
    if (p == 0) { core_scpu_step(&r.s, &r.s.member[0], &r.c); CHECK(r.c.cpu->pc == 0x9000); }
    rig_free(&r);
  }
  if (ext[0] != at || ext[1] != at || ext[2] != at)
    { fprintf(stderr, "FAIL %s op %02x %06x fast %d: extent interp %llu compiled %llu block %llu, table %llu\n", model, op, pc24, fast, (unsigned long long)ext[0], (unsigned long long)ext[1], (unsigned long long)ext[2], (unsigned long long)at); g_fail++; }
  g_cases++;
}

int main(void) {
  shape_models_register_builtins();
  static const char *models[] = { "bsnes", "fpga", "mesence" };
  static const uint8_t ops[] = { 0xeb, 0xea, 0xaa, 0x18 };   /* XBA, NOP, TAX, CLC */
  for (unsigned mi = 0; mi < 3; mi++) for (unsigned oi = 0; oi < sizeof ops; oi++) { one(models[mi], ops[oi], 0x008000, 0); one(models[mi], ops[oi], 0x808000, 1); }
  CHECK(g_read_not_last == 2);   /* mesence XBA, slow and fast: the variant read is not the last cycle */
  printf("idleIRQ variant rows: %u cases (%u with the read before the last cycle), 3 models, slow and fast ROM\n", g_cases, g_read_not_last);
  if (g_fail) { printf("idleIRQ variant rows: %d failures\n", g_fail); return 1; }
  printf("idleIRQ variant rows: ok\n");
  return 0;
}
