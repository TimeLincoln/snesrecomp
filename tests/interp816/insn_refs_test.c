/*
 * insn_refs: the facts dump's REF rows (insn_rules_data.h ir_op_refs: which opcodes read an R3 switch, in emulation mode) are what the interpreter does.
 * Every opcode runs on the bsnes and the mesence interpreter from the same random state and memory (emulation mode and native mode): the opcodes whose bus
 * sequences or registers differ between the engines must be a subset of the REF opcodes, and every REF opcode must differ in at least one run. A switch
 * an opcode reads but the row does not list (or the reverse) would make the emitter share one body between engines that differ.
 */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "interp816.h"
#include "insn_rules_data.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

static uint64_t rng_s = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(void) { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17; return (uint32_t)(rng_s >> 16); }

enum { EV_R, EV_W, EV_I };
typedef struct { uint8_t t, v; uint32_t adr; } Ev;
#define MAXEV 48
typedef struct { Ev ev[MAXEV]; unsigned n; uint32_t seed; uint32_t pc24; uint8_t code[4]; } Bus;
static uint8_t at(const Bus *b, uint32_t adr) {
  if ((adr >> 16) == (b->pc24 >> 16) && ((adr - b->pc24) & 0xffffu) < 4u) return b->code[(adr - b->pc24) & 3u];
  uint32_t h = (adr ^ b->seed) * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
  return (uint8_t)h;
}
static void push(Bus *b, int t, uint32_t adr, uint8_t v) { if (b->n < MAXEV) b->ev[b->n++] = (Ev){ (uint8_t)t, v, adr }; }
static uint8_t rd(void *m, uint32_t adr) { Bus *b = m; uint8_t v = at(b, adr); push(b, EV_R, adr, v); return v; }
static void wr(void *m, uint32_t adr, uint8_t v) { push(m, EV_W, adr, v); }
static void idle(void *m) { push(m, EV_I, 0, 0); }

static void setup(Interp816 *c, Bus *b, unsigned op, bool e, unsigned seed_state) {
  uint64_t save = rng_s; rng_s ^= (uint64_t)seed_state * 0x2545f4914f6cdd1dull; if (!rng_s) rng_s = 1;
  memset(b, 0, sizeof *b);
  b->seed = rnd(); b->pc24 = 0x80c000u | (rnd() % 0x100); b->code[0] = (uint8_t)op; b->code[1] = (uint8_t)rnd(); b->code[2] = (uint8_t)rnd(); b->code[3] = (uint8_t)rnd();
  memset(c, 0, sizeof *c);
  c->mem = b; c->read = rd; c->write = wr; c->idle = idle; c->brkHookEnabled = false;
  c->e = e; c->mf = e || (rnd() & 1); c->xf = e || (rnd() & 1);
  c->a = (uint16_t)rnd(); c->x = (uint16_t)rnd(); c->y = (uint16_t)rnd();
  if (c->xf) { c->x &= 0xff; c->y &= 0xff; }
  c->dp = (uint16_t)(rnd() % 4 == 0 ? rnd() & 0xff00 : rnd());
  if (rnd() % 3 == 0) { c->dp |= 1; c->x = (uint16_t)(c->xf ? (0xffu - (c->dp & 0xffu) - b->code[1]) & 0xffu : (0xffu - (c->dp & 0xffu) - b->code[1]) & 0xffffu); }
  c->sp = e ? (uint16_t)(0x100 | (rnd() % 8 == 0 ? 0xffu : (rnd() & 0xff))) : (uint16_t)rnd(); c->db = (uint8_t)rnd(); c->k = 0x80; c->pc = (uint16_t)b->pc24;
  c->n = rnd() & 1; c->v = rnd() & 1; c->z = rnd() & 1; c->c = rnd() & 1; c->d = rnd() & 1;
  rng_s = save;
}
static bool same(const Interp816 *x, const Bus *bx, const Interp816 *y, const Bus *by) {
  if (bx->n != by->n) return false;
  for (unsigned i = 0; i < bx->n; i++) if (bx->ev[i].t != by->ev[i].t || bx->ev[i].adr != by->ev[i].adr || bx->ev[i].v != by->ev[i].v) return false;
  return x->a == y->a && x->x == y->x && x->y == y->y && x->sp == y->sp && x->pc == y->pc && x->c == y->c && x->z == y->z && x->n == y->n && x->v == y->v;
}

int main(void) {
  static unsigned differs[256], refs[256];
  for (unsigned op = 0; op < 256; op++) refs[op] = ir_op_refs(&insn_rules_bsnes, (uint8_t)op);
  for (unsigned trial = 0; trial < 3000; trial++)
  for (unsigned op = 0; op < 256; op++) {
    if (op == 0x00 || op == 0x02 || op == 0xcb || op == 0xdb) continue;   /* BRK COP WAI STP: handed to the core */
    const bool e = trial & 1;
    Interp816 cb, cm; Bus bb, bm;
    setenv("SNESRECOMP_EXEC_MODEL", "bsnes", 1); setup(&cb, &bb, op, e, trial); cb.ops = NULL; interp816_replayOpcode(&cb);
    setenv("SNESRECOMP_EXEC_MODEL", "mesence", 1); setup(&cm, &bm, op, e, trial); cm.ops = NULL; interp816_replayOpcode(&cm);
    if (!same(&cb, &bb, &cm, &bm)) differs[op]++;
  }
  unsigned fail = 0;
  for (unsigned op = 0; op < 256; op++) {
    if (differs[op] && !refs[op]) { printf("FAIL op %02x differs between the engines but no REF row lists it\n", op); fail++; }
    if (refs[op] && !differs[op]) { printf("FAIL op %02x has a REF row but never differs between the engines\n", op); fail++; }
  }
  printf("insn_refs: %u failures\n", fail);
  return fail ? 1 : 0;
}
