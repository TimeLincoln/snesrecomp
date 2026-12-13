/* core_capture.c: see core_capture.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdlib.h>
#include <string.h>
#include "core_capture.h"

typedef struct RamRec {
  uint32_t pc24, woff, first_field, changes, wpc, wsrc;
  uint64_t execs, ver[4];
  uint8_t used, len, first[4], last[4], nver, nent, wkind;
  struct { uint8_t mode; uint64_t count; } ent[8];
} RamRec;
typedef struct StepRec { uint32_t key; uint8_t used, cls; uint64_t count; } StepRec;
typedef struct RootRec { uint32_t key; uint8_t used, how; uint64_t count; } RootRec;
enum { PREV_START, PREV_COMPILED, PREV_INTERRUPT, PREV_DYN, PREV_RAM, PREV_RAM_XFER, PREV_PLAIN };
enum { HOW_START, HOW_INTERRUPT, HOW_DYNAMIC, HOW_FROM_RAM, HOW_EXIT };   /* HOW_EXIT + exit code */
#define ROOT_CAP 16384u

struct CoreCapture {
  CoreBoard *b; CoreScpu *c; CeCtx *x;
  uint8_t wkind[0x20000]; uint32_t wpc[0x20000], wsrc[0x20000];
  RamRec *ram; uint64_t ram_over;
  StepRec *step; uint64_t step_over;
  RootRec *root; uint64_t root_over;
  uint64_t cls[CAP_C_COUNT];
  /* the step in progress */
  uint32_t pc; uint8_t mode, bytes[4]; int exitc; unsigned field;
  int prev;
};

static uint8_t s_all_bits[0x20000 / 8];
const uint8_t *core_capture_all_bits(void) { if (!s_all_bits[0]) memset(s_all_bits, 0xff, sizeof s_all_bits); return s_all_bits; }

CoreCapture *core_capture_new(CoreBoard *b, CoreScpu *c, CeCtx *x) {
  CoreCapture *k = calloc(1, sizeof *k);
  if (!k) return NULL;
  k->b = b; k->c = c; k->x = x;
  k->ram = calloc(CORE_CAPTURE_RAM_CAP, sizeof *k->ram); k->step = calloc(CORE_CAPTURE_STEP_CAP, sizeof *k->step); k->root = calloc(ROOT_CAP, sizeof *k->root);
  if (!k->ram || !k->step || !k->root) { core_capture_free(k); return NULL; }
  k->prev = PREV_START;
  return k;
}
void core_capture_free(CoreCapture *k) { if (!k) return; free(k->ram); free(k->step); free(k->root); free(k); }
uint64_t core_capture_class(const CoreCapture *k, unsigned cls) { return cls < CAP_C_COUNT ? k->cls[cls] : 0; }

void core_capture_on_wram(void *ctx, uint32_t off, unsigned kind, uint32_t src) {
  CoreCapture *k = ctx;
  if (off == CORE_WRAM_ALL) { if (k->x) ce_wram_written(k->x, off); return; }
  k->wkind[off] = (uint8_t)kind; k->wpc[off] = k->c->last_pc24; k->wsrc[off] = kind == CORE_WK_CPU ? k->c->cpu->x : src;
  if (k->x) { const uint8_t *bits = ce_wram_code_bits(k->x); if (bits[off >> 3] >> (off & 7) & 1) ce_wram_written(k->x, off); }
}

static int wram_off(uint32_t a) {
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (bank == 0x7e || bank == 0x7f) return (int)(a & 0x1ffffu);
  if ((bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) && adr < 0x2000) return adr;
  return -1;
}
/* the 65816 instruction length (opcode, M or E, X or E) */
static unsigned op_len(uint8_t op, int m, int x) {
  switch (op) {
    case 0x09: case 0x29: case 0x49: case 0x69: case 0x89: case 0xa9: case 0xc9: case 0xe9: return m ? 2 : 3;
    case 0xa0: case 0xa2: case 0xc0: case 0xe0: return x ? 2 : 3;
    case 0x20: case 0x62: case 0x82: case 0x44: case 0x54: case 0xf4: return 3;
    case 0x22: case 0x5c: return 4;
    case 0x40: case 0x60: return 1;
    default: break;
  }
  switch (op & 0x0f) {
    case 0x8: case 0xa: case 0xb: return 1;
    case 0x9: case 0xc: case 0xd: case 0xe: return 3;
    case 0xf: return 4;
    default: return 2;
  }
}
static int is_dynamic(uint8_t op) { return op == 0x6c || op == 0x7c || op == 0xdc || op == 0xfc || op == 0x60 || op == 0x6b || op == 0x40; }
static int is_transfer(uint8_t op) { return is_dynamic(op) || op == 0x20 || op == 0x22 || op == 0x4c || op == 0x5c || op == 0x82; }
static int never_root(uint8_t op) { return op == 0x00 || op == 0x02 || op == 0xcb || op == 0xdb; }
static uint64_t fnv(const uint8_t *p, unsigned n) { uint64_t h = 0xcbf29ce484222325ull; for (unsigned i = 0; i < n; i++) h = (h ^ p[i]) * 0x100000001b3ull; return h; }
static uint64_t fnv64_bytes(const uint8_t *p, size_t n) { uint64_t h = 0xcbf29ce484222325ull; for (size_t i = 0; i < n; i++) h = (h ^ p[i]) * 0x100000001b3ull; return h; }
static uint32_t slot(uint32_t key, uint32_t cap) { return (uint32_t)(((uint64_t)key * 0x9e3779b97f4a7c15ull) >> 40) & (cap - 1); }

void core_capture_before(CoreCapture *k, int exit_code, unsigned field) {
  const Interp816 *cpu = k->c->cpu;
  k->pc = ((uint32_t)cpu->k << 16) | cpu->pc;
  k->mode = (uint8_t)((cpu->e ? 4 : 0) | (cpu->mf ? 2 : 0) | (cpu->xf ? 1 : 0));
  for (unsigned i = 0; i < 4; i++) { uint8_t v = 0; k->c->bus.peek(k->c->bus.ctx, (k->pc & 0xff0000u) | ((k->pc + i) & 0xffffu), &v); k->bytes[i] = v; }
  k->exitc = exit_code; k->field = field;
}
void core_capture_compiled(CoreCapture *k) { k->prev = PREV_COMPILED; }

static void ram_step(CoreCapture *k, int w, int entry) {
  const int e = k->mode >> 2 & 1, m = e || (k->mode >> 1 & 1), x = e || (k->mode & 1);
  const unsigned len = op_len(k->bytes[0], m, x);
  uint8_t cur[4] = { 0 };
  for (unsigned i = 0; i < len; i++) cur[i] = k->b->wram[((uint32_t)w + i) & 0x1ffffu];
  uint32_t h = slot(k->pc, CORE_CAPTURE_RAM_CAP);
  for (unsigned p = 0; p < 64; p++, h = (h + 1) & (CORE_CAPTURE_RAM_CAP - 1)) {
    RamRec *r = &k->ram[h];
    if (!r->used) {
      r->used = 1; r->pc24 = k->pc; r->woff = (uint32_t)w; r->len = (uint8_t)len; memcpy(r->first, cur, 4); memcpy(r->last, cur, 4);
      r->ver[0] = fnv(cur, len); r->nver = 1; r->first_field = k->field;
      r->wkind = k->wkind[w]; r->wpc = k->wpc[w]; r->wsrc = k->wsrc[w];
    } else if (r->pc24 != k->pc) continue;
    else if (r->len != len || memcmp(r->last, cur, 4)) {
      r->changes++; r->len = (uint8_t)len; memcpy(r->last, cur, 4);
      const uint64_t v = fnv(cur, len);
      int seen = 0; for (unsigned i = 0; i < r->nver; i++) seen |= r->ver[i] == v;
      if (!seen && r->nver < 4) r->ver[r->nver++] = v;
    }
    r->execs++;
    if (entry) {
      unsigned i = 0;
      while (i < r->nent && r->ent[i].mode != k->mode) i++;
      if (i < 8) { if (i == r->nent) { r->ent[i].mode = k->mode; r->ent[i].count = 0; r->nent++; } r->ent[i].count++; }
    }
    return;
  }
  k->ram_over++;
}
static void count_step(CoreCapture *k, unsigned cls) {
  const uint32_t key = k->pc << 3 | k->mode;
  uint32_t h = slot(key, CORE_CAPTURE_STEP_CAP);
  for (unsigned p = 0; p < 64; p++, h = (h + 1) & (CORE_CAPTURE_STEP_CAP - 1)) {
    StepRec *s = &k->step[h];
    if (!s->used) { s->used = 1; s->key = key; s->cls = (uint8_t)cls; }
    else if (s->key != key) continue;
    s->count++;
    return;
  }
  k->step_over++;
}
static void add_root(CoreCapture *k, unsigned how) {
  const uint32_t key = k->pc << 3 | k->mode;
  uint32_t h = slot(key, ROOT_CAP);
  for (unsigned p = 0; p < 64; p++, h = (h + 1) & (ROOT_CAP - 1)) {
    RootRec *r = &k->root[h];
    if (!r->used) { r->used = 1; r->key = key; r->how = (uint8_t)how; }
    else if (r->key != key) continue;
    r->count++;
    return;
  }
  k->root_over++;
}
static int has_any(const CeCtx *x, uint32_t pc) {
  for (int i = 0; i < 8; i++) if (ce_lookup(x, pc, i >> 2 & 1, i >> 1 & 1, i & 1) >= 0) return 1;
  return 0;
}

/* Is the byte at bank:adr read from the cartridge ROM? cart_getRomPtr_ref has no pointer for a SuperFX cart (the GSU owns the ROM bus), so those
 * carts use their CPU-visible ROM windows: banks $00-$3F/$80-$BF at $8000-$FFFF and the linear $40-$5F/$C0-$DF. */
static int rom_at(const Cart *cart, uint8_t bank, uint16_t adr) {
  if (cart->type != CART_SUPERFX) return cart_getRomPtr_ref((Cart *)cart, bank, adr) != NULL;
  const unsigned b = bank & 0x7f;
  if (bank == 0x7e || bank == 0x7f) return 0;
  return b < 0x40 ? adr >= 0x8000 : b < 0x60;
}

void core_capture_after(CoreCapture *k) {
  const CoreScpu *c = k->c;
  const unsigned cls = (c->last_key >> 11) & 7;
  if (cls == S65_CLS_IRQ || cls == S65_CLS_NMI) { k->cls[CAP_C_INTERRUPT]++; k->prev = PREV_INTERRUPT; return; }
  if (cls != S65_CLS_INSN) { k->cls[CAP_C_WAIT]++; return; }
  const int handback = k->exitc == CE_EXIT_NO_ENTRY || k->exitc == CE_EXIT_MODE || k->exitc == CE_EXIT_GENERATION || k->exitc == CE_EXIT_CODE_WRITE;
  const uint8_t op = k->bytes[0];
  const int w = wram_off(k->pc);
  if (w >= 0) {
    const int entry = handback || (k->prev != PREV_RAM);
    k->cls[CAP_C_RAM]++;
    ram_step(k, w, entry);
    k->prev = is_transfer(op) ? PREV_RAM_XFER : PREV_RAM;
    return;
  }
  if (!rom_at(k->b->cart, (uint8_t)(k->pc >> 16), (uint16_t)k->pc)) { k->cls[CAP_C_OTHER]++; k->prev = is_dynamic(op) ? PREV_DYN : PREV_PLAIN; return; }
  const int e = k->mode >> 2 & 1, m = k->mode >> 1 & 1, x = k->mode & 1;
  unsigned how = 0; int entry = 1;
  if (handback) how = HOW_EXIT + (unsigned)k->exitc;
  else if (k->prev == PREV_START) how = HOW_START;
  else if (k->prev == PREV_INTERRUPT) how = HOW_INTERRUPT;
  else if (k->prev == PREV_DYN) how = HOW_DYNAMIC;
  else if (k->prev == PREV_RAM || k->prev == PREV_RAM_XFER) how = HOW_FROM_RAM;
  else entry = 0;
  unsigned sc;
  if (k->x && ce_lookup(k->x, k->pc, e, m, x) >= 0) sc = CAP_C_INTERP_REASON;
  else {
    sc = k->x && (has_any(k->x, k->pc) || has_any(k->x, k->pc ^ 0x800000u)) ? CAP_C_ENTRY_MISS : CAP_C_NO_ENTRY;
    count_step(k, sc);
    if (entry && !never_root(op)) add_root(k, how);
  }
  k->cls[sc]++;
  k->prev = is_dynamic(op) ? PREV_DYN : PREV_PLAIN;
}

/* ---- output ---- */
static const char *kind_name(const RamRec *r, uint8_t op) {
  static const char *const n[CORE_WK_COUNT] = { "none", "cpu", "cpu_port", "dma_port", "dma_a", "hdma_port", "hdma_a", "load" };
  if (r->wkind == CORE_WK_CPU && op == 0x54) return "mvn";
  if (r->wkind == CORE_WK_CPU && op == 0x44) return "mvp";
  return r->wkind < CORE_WK_COUNT ? n[r->wkind] : "?";
}
static const char *how_name(unsigned how) {
  switch (how) { case HOW_START: return "start"; case HOW_INTERRUPT: return "interrupt"; case HOW_DYNAMIC: return "dynamic"; case HOW_FROM_RAM: return "from ram"; default: break; }
  return ce_exit_name((int)how - HOW_EXIT);
}
static int by_place(const void *a, const void *b) {
  const RamRec *p = *(RamRec *const *)a, *q = *(RamRec *const *)b;
  const uint32_t pb = p->pc24 >> 16, qb = q->pc24 >> 16;
  if (pb != qb) return pb < qb ? -1 : 1;
  return p->woff < q->woff ? -1 : p->woff > q->woff;
}
static int by_key(const void *a, const void *b) { const uint32_t p = *(const uint32_t *)a, q = *(const uint32_t *)b; return p < q ? -1 : p > q; }

int core_capture_write(const CoreCapture *k, FILE *f, const uint8_t *rom, size_t rom_len, const char *module, const CoreStatePair *pair, int module_bound,
                       unsigned frames, uint64_t compiled_steps, uint64_t interp_steps) {
  static const char *const cn[CAP_C_COUNT] = { "interrupt", "wait", "ram", "no_entry", "entry_miss", "interp_reason", "other" };
  static const unsigned corder[CAP_C_COUNT] = { CAP_C_ENTRY_MISS, CAP_C_INTERP_REASON, CAP_C_INTERRUPT, CAP_C_NO_ENTRY, CAP_C_OTHER, CAP_C_RAM, CAP_C_WAIT };
  fprintf(f, "{\"classes\": {");
  for (unsigned i = 0; i < CAP_C_COUNT; i++) fprintf(f, "%s\"%s\": %llu", i ? ", " : "", cn[corder[i]], (unsigned long long)k->cls[corder[i]]);
  fprintf(f, "}, \"compiled_steps\": %llu, \"format\": 2, \"frames\": %u, \"interp_steps\": %llu, \"model\": \"%s\", \"module\": \"%s\", \"module_bound\": %s, "
          "\"overflow\": {\"ram\": %llu, \"roots\": %llu, \"steps\": %llu},\n \"pair\": {\"behavior\": \"%s\", \"insn_hash\": \"%016llx\", \"tables_hash\": \"%016llx\", "
          "\"timing\": \"%s\"},\n \"ram_code\": [", (unsigned long long)compiled_steps, frames, (unsigned long long)interp_steps, pair->timing, module ? module : "",
          module_bound ? "true" : "false", (unsigned long long)k->ram_over, (unsigned long long)k->root_over, (unsigned long long)k->step_over, pair->behavior,
          (unsigned long long)pair->insn_hash, (unsigned long long)pair->tables_hash, pair->timing);
  /* RAM code: instructions merged into ranges (same execution bank, gaps of at most 8 bytes); gap bytes are WRAM's at the end of the run */
  const RamRec **v = malloc(CORE_CAPTURE_RAM_CAP * sizeof *v); unsigned n = 0;
  if (!v) return 0;
  for (unsigned i = 0; i < CORE_CAPTURE_RAM_CAP; i++) if (k->ram[i].used) v[n++] = &k->ram[i];
  qsort(v, n, sizeof *v, by_place);
  for (unsigned i = 0, nr = 0; i < n; nr++) {
    unsigned j = i + 1; uint32_t end = v[i]->woff + v[i]->len;
    while (j < n && (v[j]->pc24 >> 16) == (v[i]->pc24 >> 16) && v[j]->woff <= end + 8) { if (v[j]->woff + v[j]->len > end) end = v[j]->woff + v[j]->len; j++; }
    const uint32_t lo = v[i]->woff, len = end - lo;
    uint8_t *bytes = malloc(len ? len : 1); uint64_t execs = 0; unsigned first_field = ~0u; int modified = 0;
    for (uint32_t q = 0; q < len; q++) bytes[q] = k->b->wram[(lo + q) & 0x1ffffu];
    for (unsigned q = i; q < j; q++) {
      for (unsigned t = 0; t < v[q]->len; t++) bytes[v[q]->woff - lo + t] = v[q]->last[t];
      execs += v[q]->execs; if (v[q]->first_field < first_field) first_field = v[q]->first_field; modified |= v[q]->changes != 0;
    }
    uint8_t wop = 0; const RamRec *r0 = v[i];
    if (r0->wkind == CORE_WK_CPU) k->c->bus.peek(k->c->bus.ctx, r0->wpc, &wop);
    uint32_t src = r0->wsrc;
    if (wop == 0x54 || wop == 0x44) { uint8_t sb = 0; k->c->bus.peek(k->c->bus.ctx, (r0->wpc & 0xff0000u) | ((r0->wpc + 2) & 0xffffu), &sb); src = (uint32_t)sb << 16 | (src & 0xffff); }
    fprintf(f, "%s\n  {\"bytes\": \"", nr ? "," : "");
    for (uint32_t q = 0; q < len; q++) fprintf(f, "%02x", bytes[q]);
    fprintf(f, "\", \"entries\": [");
    unsigned ne = 0;
    for (unsigned q = i; q < j; q++)
      for (unsigned t = 0; t < v[q]->nent; t++) {
        const uint8_t md = v[q]->ent[t].mode;
        fprintf(f, "%s{\"count\": %llu, \"e\": %u, \"m\": %u, \"pc24\": %u, \"x\": %u}", ne++ ? ", " : "", (unsigned long long)v[q]->ent[t].count, md >> 2 & 1, md >> 1 & 1,
                (unsigned)v[q]->pc24, md & 1);
      }
    fprintf(f, "], \"exec_pc24\": %u, \"execs\": %llu, \"first_field\": %u, \"insns\": [", (unsigned)((r0->pc24 & 0xff0000u) | (lo & 0xffffu)),
            (unsigned long long)execs, first_field);
    for (unsigned q = i; q < j; q++) {
      fprintf(f, "%s{\"changes\": %u, \"execs\": %llu, \"len\": %u, \"pc24\": %u, \"versions\": [", q > i ? ", " : "", v[q]->changes, (unsigned long long)v[q]->execs,
              v[q]->len, (unsigned)v[q]->pc24);
      for (unsigned t = 0; t < v[q]->nver; t++) fprintf(f, "%s\"%016llx\"", t ? ", " : "", (unsigned long long)v[q]->ver[t]);
      fprintf(f, "]}");
    }
    fprintf(f, "], \"modified\": %s, \"woff\": %u, \"writer\": {\"kind\": \"%s\", \"pc24\": %u, \"src\": %u}}", modified ? "true" : "false", (unsigned)lo,
            kind_name(r0, wop), (unsigned)r0->wpc, (unsigned)src);
    free(bytes);
    i = j;
  }
  free(v);
  fprintf(f, "],\n \"rom\": {\"fnv1a64\": \"%016llx\", \"size\": %llu},\n \"roots\": [", (unsigned long long)fnv64_bytes(rom, rom_len), (unsigned long long)rom_len);
  uint32_t *keys = malloc((ROOT_CAP > CORE_CAPTURE_STEP_CAP ? ROOT_CAP : CORE_CAPTURE_STEP_CAP) * sizeof *keys);
  if (!keys) return 0;
  unsigned nk = 0;
  for (unsigned i = 0; i < ROOT_CAP; i++) if (k->root[i].used) keys[nk++] = i;
  for (unsigned i = 0; i < nk; i++) keys[i] = k->root[keys[i]].key;
  qsort(keys, nk, sizeof *keys, by_key);
  for (unsigned i = 0; i < nk; i++) {
    uint32_t h = slot(keys[i], ROOT_CAP);
    while (k->root[h].key != keys[i] || !k->root[h].used) h = (h + 1) & (ROOT_CAP - 1);
    const RootRec *r = &k->root[h];
    fprintf(f, "%s\n  {\"count\": %llu, \"e\": %u, \"how\": \"%s\", \"m\": %u, \"pc24\": %u, \"x\": %u}", i ? "," : "", (unsigned long long)r->count, keys[i] >> 2 & 1,
            how_name(r->how), keys[i] >> 1 & 1, keys[i] >> 3, keys[i] & 1);
  }
  fprintf(f, "],\n \"steps\": [");
  nk = 0;
  for (unsigned i = 0; i < CORE_CAPTURE_STEP_CAP; i++) if (k->step[i].used) keys[nk++] = k->step[i].key;
  qsort(keys, nk, sizeof *keys, by_key);
  for (unsigned i = 0; i < nk; i++) {
    uint32_t h = slot(keys[i], CORE_CAPTURE_STEP_CAP);
    while (k->step[h].key != keys[i] || !k->step[h].used) h = (h + 1) & (CORE_CAPTURE_STEP_CAP - 1);
    const StepRec *s = &k->step[h];
    fprintf(f, "%s\n  {\"class\": \"%s\", \"count\": %llu, \"e\": %u, \"m\": %u, \"pc24\": %u, \"x\": %u}", i ? "," : "", cn[s->cls], (unsigned long long)s->count,
            keys[i] >> 2 & 1, keys[i] >> 1 & 1, keys[i] >> 3, keys[i] & 1);
  }
  free(keys);
  fprintf(f, "]}\n");
  return !ferror(f);
}
#else
typedef int core_capture_disabled;
#endif
