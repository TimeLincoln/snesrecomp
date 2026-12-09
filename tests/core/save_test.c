#define _POSIX_C_SOURCE 200809L
/* Save-state framework: the walk saves and loads every member through its ops; a state saved mid-run and loaded into a fresh core
 * continues with exactly the same cycle log; derived state is restarted. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_save.h"
#include "core_scpu.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail, g_handler;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static void count_fail(const char *m) { (void)m; g_handler++; }

/* a memory stream usable for save and load */
typedef struct Mem { uint8_t buf[1 << 14]; size_t pos, size; int overflow; } Mem;
typedef struct Stream { SaveLoadInfo info; Mem mem; } Stream;
static void stream_func(SaveLoadInfo *info, void *data, size_t n) {
  Stream *s = (Stream *)info;
  if (s->mem.pos + n > sizeof s->mem.buf) { s->mem.overflow = 1; return; }
  if (info->loading) memcpy(data, s->mem.buf + s->mem.pos, n); else memcpy(s->mem.buf + s->mem.pos, data, n);
  s->mem.pos += n; if (s->mem.pos > s->mem.size) s->mem.size = s->mem.pos;
}
static void stream_open(Stream *s, int loading) { s->info.func = stream_func; s->info.peek = NULL; s->info.loading = loading != 0; s->mem.pos = 0; }

static const uint8_t k_prog[] = {
  0x18, 0xfb, 0x58, 0xc2, 0x30, 0xa9, 0x34, 0x12, 0x8f, 0x00, 0x01, 0x7e, 0xa2, 0x08, 0x00,
  0x9f, 0x00, 0x02, 0x7e, 0x1a, 0xca, 0xd0, 0xf8, 0x48, 0x68, 0xeb, 0x4c, 0x1a, 0x80
};
typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; } Rig;
static void rig_init(Rig *r) {
  memset(r, 0, sizeof *r);
  core_plain_bus_init(&r->pb, &r->bus); memcpy(r->pb.mem + 0x8000, k_prog, sizeof k_prog); r->pb.mem[0xfffc] = 0; r->pb.mem[0xfffd] = 0x80;
  core_scpu_init(&r->c, &r->bus, shape_model_find("bsnes")); core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  core_scpu_set_pc(&r->c, 0x8000); r->c.cpu->sp = 0x1ff;
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }

static void test_log_restart(void) {
  CoreLog l; core_log_init(&l, 0); CoreCursor c; core_cursor_attach(&c, &l);
  QmEntry e; memset(&e, 0, sizeof e); e.start = 0; e.length = 10; core_log_append(&l, &e);
  QmEntry o; core_cursor_next(&c, &o);
  core_log_restart(&l, 500);
  CHECK(l.count == 0 && core_log_frontier(&l) == 500 && core_log_clock(&l) == 500 && !core_cursor_next(&c, &o));
  e.start = 500; CHECK(core_log_append(&l, &e) && core_cursor_next(&c, &o) && o.start == 500);   /* the cursor follows the restart */
  core_cursor_detach(&c); core_log_free(&l);
}

static void test_roundtrip(void) {
  Rig a; rig_init(&a);
  for (unsigned i = 0; i < 37; i++) core_scpu_step(&a.s, &a.s.member[0], &a.c);
  Stream st; memset(&st, 0, sizeof st); stream_open(&st, 0);
  CHECK(core_sched_saveload(&a.s, &st.info) && !st.mem.overflow && st.mem.size > 0);
  uint8_t wram[0x400]; memcpy(wram, a.pb.mem + 0x7e0000, sizeof wram);   /* the bus's memory belongs to the bus, not to the S-CPU member */
  const size_t base = a.c.log.count; const uint64_t t0 = core_log_clock(&a.c.log);
  for (unsigned i = 0; i < 60; i++) core_scpu_step(&a.s, &a.s.member[0], &a.c);   /* the original keeps going */

  Rig b; rig_init(&b);
  memcpy(b.pb.mem + 0x7e0000, wram, sizeof wram);
  stream_open(&st, 1);
  CHECK(core_sched_saveload(&b.s, &st.info) && !st.mem.overflow && st.mem.pos == st.mem.size);
  CHECK(core_log_clock(&b.c.log) == t0 && b.c.part.clock == t0 && b.c.log.count == 0);   /* log restarted at the saved account */
  CHECK(core_sched_next(&b.s) == ANNOUNCE_NEVER);
  for (unsigned i = 0; i < 60; i++) core_scpu_step(&b.s, &b.s.member[0], &b.c);
  CHECK(b.c.log.count == a.c.log.count - base);
  unsigned bad = 0;
  for (size_t i = 0; i < b.c.log.count && base + i < a.c.log.count; i++) {
    const QmEntry *x = &a.c.log.e[base + i], *y = &b.c.log.e[i];
    if (x->start != y->start || x->length != y->length || x->arg != y->arg || x->reserved != y->reserved || x->pos != y->pos) bad++;
  }
  CHECK(bad == 0 && core_log_clock(&a.c.log) == core_log_clock(&b.c.log));
  CHECK(a.c.cpu->pc == b.c.cpu->pc && a.c.cpu->a == b.c.cpu->a && a.c.cpu->x == b.c.cpu->x && a.c.cpu->sp == b.c.cpu->sp);
  rig_free(&a); rig_free(&b);
}

static void test_mismatch_and_inflight(void) {
  core_set_fail_handler(count_fail); g_handler = 0;
  Rig a; rig_init(&a);
  Stream st; memset(&st, 0, sizeof st); stream_open(&st, 0);
  QmUnit u; qm_unit_init(&u, &qm_unit_default_ops, QM_UNIT_INSN, QM_PART_SCPU, 0, 16);
  core_log_set_inflight(&a.c.log, &u);
  CHECK(!core_sched_saveload(&a.s, &st.info) && g_handler == 1);          /* a unit in flight: not at an edge */
  core_log_set_inflight(&a.c.log, NULL);
  stream_open(&st, 0); CHECK(core_sched_saveload(&a.s, &st.info));
  st.mem.buf[0] ^= 0x55;                                                  /* the member's kind tag */
  stream_open(&st, 1); CHECK(!core_sched_saveload(&a.s, &st.info) && g_handler == 2);
  core_set_fail_handler(NULL); rig_free(&a);
}

static void test_describe(void) {
  Rig a; rig_init(&a); for (unsigned i = 0; i < 3; i++) core_scpu_step(&a.s, &a.s.member[0], &a.c);
  char buf[512]; const int n = core_sched_describe(&a.s, buf, sizeof buf);
  CHECK(n > 0 && strstr(buf, "kind=scpu") && strstr(buf, "clock=") && strstr(buf, "pc=00"));
  rig_free(&a);
}

int main(void) {
  shape_models_register_builtins();
  test_log_restart(); test_roundtrip(); test_mismatch_and_inflight(); test_describe();
  CHECK(core_events_unshaped() == 0);
  if (g_fail) { fprintf(stderr, "core save: %d failures\n", g_fail); return 1; }
  printf("core save: ok\n"); return 0;
}
