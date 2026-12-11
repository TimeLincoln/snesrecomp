#define _POSIX_C_SOURCE 200809L
/* The execution model's S-CPU / PPU-facing points and device rules: MECHANICS. Every point is execution model (spec 6.2): the board reads it from
 * the run's EXECUTION model (ShapeScpuPoints), so a mixed pair (execution model X, cost model Y) takes X's point. Each section reads the value it
 * checks from the execution model of the run (X(exec)) and checks that the engine applies it, in every pair of bsnes / mesence / fpga (execution
 * x cost). No value here is a reference value: what each model's values should be, with their sources (bsnes v115 file:line, MesenCE file:line,
 * fpga facts / bench), is checked by tests/shapes/exec_model_values_test.c. The rules' descriptions below say what the mechanism does; the
 * bsnes v115 citations name where the rule comes from (designs/exec-inventory.md section 2). Tier: the interpreted path (core_scpu_step).
 *
 * nmi_seen  the vblank NMI. bsnes v115 sfc/cpu/timing.cpp:11-16 stepOnce polls at every hcounter = 2 mod 4; cpu/irq.cpp:7-17 nmiPoll: the hc 2
 *           poll of line vdisp raises nmiLine and nmiHold, the hc 6 poll lowers nmiHold and (NMI enabled) sets nmiTransition; lastCycle()
 *           (irq.cpp:89-94) at the START of the last cycle takes it: seen at line start + 6 (taken when 6 <= the last cycle's start).
 *           mesence 6 (SetNmiFlag(1) at hClock 6), fpga 5 (facts/dma-fpga-sim.md: the flag 5 after VBLANK). Checked: the board's NMI event
 *           due per pair, and the instruction it is taken after: a loop of LDA abs (4 x 8 clocks), the entry follows the first LDA whose
 *           last cycle starts at or after due - sample, sample = the pair's cut-rule sample offset (still the cost model's until step (b):
 *           bsnes / mesence 0, fpga -1); swept over 16 alignments so the last cycle starts at every even clock of the line, incl. 6..11.
 * autojoy   the auto-joypad read. bsnes v115 sfc/cpu/timing.cpp:6-16 joypadEdge at every counter.cpu multiple of 256 (from power-on) on lines >= vdisp,
 *           the counter reset at line 0 (:103-109); :204-274: counter 0 caches $4200 bit 0; autoJoypadActive ($4212 bit 0, io.cpp:39) = counter <= 15 at
 *           every edge whatever the enable: busy from the first 256-multiple at or after the vblank line start for 4096 clocks; enabled: the pads are
 *           latched at that edge (latch(1), latch(0)), $4218-$421F cleared, and one bit shifted in per edge 0..15 (bit 0 with the clear). mesence and
 *           fpga keep their current rules (130 + 256-grid / 4224, and 3 + 128 mod 256 / 4352; pads at start + 128; busy only when enabled).
 *           Checked per pair, enabled and not, 8 alignments: a loop reads $4212 and $4218 through the read, every read's value against the rule at
 *           its sample clock (6-clock reads: start + 2); and the pad sample: pads changed between the start and start + 128 reach the read under
 *           mesence / fpga, not under bsnes.
 * joyser    the auto read goes through the pads' serial ports (device rule). bsnes v115 timing.cpp:249-270 shifts controllerPort->data() per edge after
 *           latch(1), latch(0) at counter 0; controller/gamepad/gamepad.cpp: latch() resets the pad's counter and takes the buttons on the fall, data()
 *           returns bit[counter++] (1 from 16 on). So a $4016 read during the auto read returns the pad's next bit and takes it from the auto read
 *           ($4218 then holds the remaining bits and a 1 at the end). Checked: a $4016 read swept through the read (one per run, away from the edges),
 *           its value and the final $4218/$4219 against that model. mesence / fpga keep their current rule (the read takes all 16 bits at its sample
 *           point: a later $4016 read returns 1, $4218 = the pad).
 * readpt    the read sample point. bsnes v115 cpu/memory.cpp:9-46 read(): dmaEdge, step(len - 4), bus.read, step(4): a register is sampled at the
 *           cycle's start + len - 4 (6-clock: +2, 8: +4, 12: +8). Observed through the 12-clock $4016 read against the serial auto read's first
 *           edge S (joyser): a read whose cycle starts at c0 reads before the edge iff c0 + point < S (then: the pad's bit 15 of the power-on
 *           latch, 0, and the auto read is clean, $4218 = the pad), else after it (bit 14, and the auto read loses that bit). mesence and fpga keep
 *           their constant +2 (MesenCE's rule is also speed - 4: a value change held for its own branch). Swept over NOPs and a delay loop from
 *           power-on so c0 runs through S - 16 .. S + 8.
 * rdnmi     $4210 bit 7. bsnes v115 cpu/irq.cpp:7-17 nmiPoll at every hcounter = 2 mod 4: the hc 2 poll of line vdisp sets nmiLine and nmiHold, the
 *           hc 6 poll lowers nmiHold; the hc 2 poll of line 0 (vcounter(2) < vdisp) clears nmiLine; irq.cpp:53-59 rdnmi(): returns nmiLine and clears
 *           it unless nmiHold: a read sampled at the vblank line's hc 2..5 returns 1 and keeps it. Checked: a loop of $4210 reads swept over the
 *           vblank line start (every even phase) and over the field start (no read in between), each value against that model at its sample clock
 *           (6-clock reads: start + 2). mesence: set and field clear at 2 (its rows), no keep applied by the core; fpga: 0 and 0, no keep.
 * hnest     an HDMA inside a running general DMA (D9). bsnes v115 cpu/timing.cpp:161-193 dmaEdge: with dmaActive and hdmaPending the HDMA runs at
 *           the next dmaEdge (after the set-up step<8> dma.cpp:19, after a channel's step<8> and after each byte, dma.cpp:111,117), no request
 *           age, and with dmaEnable() true no alignment and no tail: hdmaRun = step<8> + the work (dma.cpp:35-41). So the HDMA lands at the
 *           first DMA byte end E >= its request D and its first byte is written at E + 8 + 8. The rule before (from the newer tree): age 16
 *           and an 8-clock alignment step. mesence: E - D >= 8, no alignment; fpga: E >= D, no alignment (their rows, unchanged). The HDMA's
 *           set-up clocks are the cost model's (bsnes / mesence 8, fpga 9). Checked: a 256-byte DMA to B $FF swept over an HDMA line
 *           request (HDMA to B $FF, one byte per line), every request inside the byte run.
 * power     power-on register contents and the S-CPU register device rules (S3; refs/bsnes-probes/S3). bsnes v115 cpu/cpu.hpp:138-146,201-232
 *           (io.pio = $FF, wrmpya = $FF, wrdiva = $FFFF; every DMA channel field all ones), cpu/io.cpp:44 ($4213 RDIO returns io.pio = the
 *           WRIO value), :65-92 (readDMA: $43x0-$43xB and $43xF, $43xF the $43xB register; $43xC-$43xE open bus). So at power-on: $43xx =
 *           $FF except $43xC-E = open bus, $4213 = $FF, WRMPYB = 2 alone gives $01FE, WRDIVB = 2 alone $7FFF r 1. mesence / fpga: their current
 *           rules (all 0, $43xC-E read back, $4213 open bus). Checked: power-on reads of $4300-$437F (LDA abs,X: open bus = $43), $4213 (open bus
 *           $42), the two ALU results; and that $43xF writes $43xB under bsnes.
 * mdr       S-CPU reads of $4000-$43FF do not update the open bus (S24; refs/bsnes-probes/S24). bsnes v115 cpu/memory.cpp:43-44: r.mdr = data
 *           only when (address & $40FC00) != $4000. Checked as the probe: 16-bit LDA $437F ($437F = $5A written; $4380 unmapped) and LDA $421F
 *           ($4220 unmapped): the high byte is the open bus after the low byte's read: bsnes the operand's high byte ($43 / $42), mesence / fpga
 *           (their current rule: every read updates it) $5A / $00; control LDA $1FFF ($2000 unmapped): $A5 under every model.
 * timeup    $4211 bit 7 keep window (P15). bsnes v115 cpu/irq.cpp:19-32 irqPoll: the poll that raises irqLine sets irqHold, the next poll (4 clocks
 *           later) clears it; :61-68 timeup() clears irqLine only when irqHold is 0: a read sampled in [rise, rise + 4) returns 1 and keeps it.
 *           mesence / fpga: no keep applied by the core (their current rule; mesence's TIMEUP_KEEP row is not read by the core: held). Checked: a
 *           V-IRQ (I flag set) and a loop of $4211 reads swept over the rise (rise = the cost model's IRQ rows, as the board), each value against
 *           that model at its sample clock (start + 2).
 * wriolatch $4201 bit 7 going 1 -> 0 latches the counters (P26). bsnes v115 cpu/io.cpp:138-141 (io.pio bit 7 set, data bit 7 clear:
 *           ppu.latchCounters() at the write, cpu/memory.cpp:79-80 after the cycle's clocks). Checked: STZ $4201 at a swept clock from power-on
 *           (WRIO $FF), then $213F bit 6 (latched), $213C/$213C/$213D/$213D: bsnes exec latched, V = the write's line, H = the latch dot rows at
 *           the write's end (as a $2137 latch there); mesence / fpga: not latched (their current rule; held).
 * irqlock  a $4200 write sets irqLock (S9). bsnes v115 cpu/irq.cpp:34-51 nmitimenUpdate sets status.irqLock; cpu/memory.cpp clears it after the
 *           next bus or idle cycle's clocks; irq.cpp:89-94 lastCycle() (at the start of an instruction's last cycle) skips the interrupt tests while
 *           it is set. So a 16-bit STA $4200 (its $4200 write is the next-to-last cycle) enabling the NMI while the $4210 flag is up has the NMI
 *           taken after the NEXT instruction; an 8-bit STA $4200 (the last cycle) after the next instruction under every model. mesence / fpga:
 *           no lock rule (their current rule); their 16-bit store's NMI is deferred today by their cut rules (the cost model's until step (b)). Checked: wait for vblank ($4212), STA $4200 (16-bit or 8-bit)
 *           at 8 phases, then NOPs; the instruction the NMI entry follows.
 * oamreset  OAM address reset on a $2100 write during line vdisp while the OLD value had force blank (P31; refs/bsnes-probes/P31). bsnes v115
 *           ppu-fast/io.cpp:196-198: INIDISP write with io.displayDisable set and vcounter() == vdisp() -> oamAddressReset(), whatever the new
 *           value. Checked: force blank on, OAM bytes $40-$5F = $40-$5F, the address base $20 and the internal address moved to byte $48; $2100 =
 *           $80 written on line vdisp (just after the $4212 vblank flag rises), or on line vdisp + 1 (control); then a $2138 read: $40 (reset) or
 *           $48. mesence / fpga: their current rule (no reset on the write; held).
 * short339  HTIME 339 on the 1360-clock line (P13). bsnes v115 cpu/irq.cpp:29 compares hcounter(10) with (HTIME + 1) * 4 = 1360, which the short
 *           line never reaches (cnt/counter-inline.hpp:55-58): no match there and none carried to the next line. The old core's rule (kept for
 *           fpga): a match at line 241 H 0. mesence: none (its row). Checked: H-IRQ at HTIME 339 over two fields; in a field whose line 240 is
 *           1360 clocks, the IRQ events due inside line 241 (a match carried from line 240; line 241's own match is due in line 242).
 * interlace the interlace bit's sample point (P3). bsnes v115 ppu/counter/counter-inline.hpp:20-23: time.interlace = ppu.interlace() at V = 128,
 *           and the field's length (vperiod += interlace && !field) and short line follow it. Ours took it at the field start (mesence / fpga
 *           keep that: held). Checked: $2133 = 1 written at line 100 or 200 of field 0 (interlace off before); the clocks between the NMIs of
 *           field 0 and field 1 against the line rows with field 0's interlace = the bit at its sample point.
 * ppuwin    OAM / CGRAM access while the PPU displays (P29-P30). bsnes v115 ppu-fast/io.cpp:43-77 (the harness's fast PPU): with the display on
 *           and vcounter < vdisp an OAM read takes latch.oamAddress and an OAM write goes to $0218 (a high-table byte, $18); with the display on,
 *           0 < vcounter < vdisp and 88 <= hcounter < 1096 a CGRAM read or write takes latch.cgramAddress; the fast PPU never sets either latch
 *           (ppu.hpp:60-61: 0). The CPU's addresses still advance. mesence / fpga: their current rule in the new core (the CPU's addresses).
 *           Checked: display on, inside one line's window: CGRAM entry 6 written, entry 5 read, OAM word $10 read and written; read back in
 *           force blank. Power-on INIDISP: bsnes v115 ppu-fast/ppu.cpp:193 (io = {}: displayDisable = 1) = $80; mesence / fpga 0 (held).
 * vramblk   VRAM port gate while the PPU displays (P28). bsnes v115 ppu-fast/io.cpp:31-32 writeVRAM, MesenCE SnesPpu.cpp:1737-1744 / :2159-2166, the MiSTer
 *           RTL PPU.vhd:775-779: with the display on and the beam on a visible line (line 0 included) a VRAM data write is dropped, whoever makes it. The
 *           execution model's ppu_hdma_vram_block says whether an HDMA write is dropped too (1) or exempt (0: the leaf's old rule). Checked: an HDMA
 *           table writing $2118 on line 0, and a CPU write to $2118 in the middle of a visible line, display on; VRAM read back from the leaf.
 * field     $213F bit 7, the field flag of a non-interlaced run (PPU-37). bsnes v115 ppu-fast/io.cpp:177 ORs field() = the counter's field (cnt/counter-inline.hpp:
 *           field = 0 at power-on, counter.hpp:37; ppu-fast/ppu.cpp:179 power -> PPUcounter::reset; it flips when vcounter wraps to 0, :29-31). The execution model's ppu_field_power is the flag of
 *           the power-on frame; each later frame flips it. Checked: $213F read early in the power-on frame and once per vblank over 5 frames. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_ppu.h"
#include "core_scpu.h"
#include "shapes/scpu_timing.h"
#include "shapes/dma_shape.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static const char *const k_models[3] = { "bsnes", "mesence", "fpga" };

typedef struct Asm { uint8_t b[0x800]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }

enum { EV_MAX = 1 << 15, STEP_MAX = 1 << 16 };
typedef struct Rec { QmKind kind; uint64_t due; } Rec;
typedef struct Step { uint64_t start, end; uint32_t pc; uint8_t op; } Step;
static uint32_t s_rig_ram;   /* the cartridge RAM size of the next rig */
typedef struct Rig {
  const ShapeModel *em, *cm;
  CoreBoard *b; CoreScpu *c; CorePpu *p; CoreSched s;
  uint8_t *rom;
  Rec rec[EV_MAX]; unsigned nrec;
  Step *st; unsigned nst;
} Rig;
static void tap(void *ctx, QmKind kind, uint64_t due) { Rig *r = ctx; if (r->nrec < EV_MAX) r->rec[r->nrec++] = (Rec){ kind, due }; }

/* ROM (LoROM, slow): main at $8000, NMI handler at $9000 (native $FFEA), IRQ handler at $9100 ($FFEE) */
static void rig_init(Rig *r, const char *exec, const char *cost, const Asm *main_code, const Asm *nmi, const Asm *irq) {
  memset(r, 0, sizeof *r);
  r->em = shape_model_find(exec); r->cm = shape_model_find(cost);
  r->rom = calloc(0x10000, 1);
  memcpy(r->rom, main_code->b, main_code->n);
  if (nmi) memcpy(r->rom + 0x1000, nmi->b, nmi->n);
  if (irq) memcpy(r->rom + 0x1100, irq->b, irq->n);
  if (s_rig_ram) { unsigned n = 0; while ((0x400u << n) < s_rig_ram) n++; r->rom[0x7fd8] = (uint8_t)n; }   /* the header declares the RAM (the bsnes model sizes the cartridge RAM from it) */
  r->rom[0x7fea] = 0x00; r->rom[0x7feb] = 0x90; r->rom[0x7fee] = 0x00; r->rom[0x7fef] = 0x91;
  r->b = calloc(1, sizeof *r->b); r->c = calloc(1, sizeof *r->c); r->p = calloc(1, sizeof *r->p);
  r->st = calloc(STEP_MAX, sizeof *r->st);
  CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, s_rig_ram));
  CHECK(core_scpu_init_pair(r->c, &r->b->bus, r->em, r->cm)); CHECK(core_ppu_init(r->p, r->cm));
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log);
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p);
  r->b->tap = tap; r->b->tap_ctx = r;
  core_board_attach_sched(r->b, &r->s);
  core_scpu_set_pc(r->c, 0x008000); r->c->cpu->sp = 0x1ff;
}
static void rig_run(Rig *r, uint64_t until) {
  while (core_log_clock(&r->c->log) < until) {
    Step *x = r->nst < STEP_MAX ? &r->st[r->nst++] : NULL;
    const uint32_t pc = ((uint32_t)r->c->cpu->k << 16) | r->c->cpu->pc;
    if (x) { x->start = core_log_clock(&r->c->log); x->pc = pc; x->op = pc >= 0x8000 && pc < 0x10000 ? r->rom[pc - 0x8000] : 0; }
    core_scpu_step(&r->s, &r->s.member[0], r->c);
    if (x) x->end = core_log_clock(&r->c->log);
  }
}
static void rig_free(Rig *r) {
  core_scpu_free(r->c); core_ppu_free(r->p); core_board_free(r->b); free(r->c); free(r->p); free(r->b); free(r->rom); free(r->st);
}
/* the start of line v at or after `from` */
static uint64_t line_start(const Rig *r, uint64_t from, uint32_t v) {
  CoreBeam b; uint64_t t = from;
  for (;;) { core_ppu_beam_at(r->p, t, &b); if (b.v == v && b.line_start >= from) return b.line_start; t = b.line_start + b.line_len; }
}
/* the run's execution model's points (the values under test are read from it: this file checks that the engine applies them in every pair; the values
 * themselves are checked against their sources in tests/shapes/exec_model_values_test.c) */
static const ShapeScpuPoints *X(const char *exec) { return shape_model_scpu(shape_model_find(exec)); }
/* the cut rules' interrupt sample offset (cost model until step (b)): clocks after the last cycle's start */
static int nmi_sample(const ShapeModel *cm) { return !strcmp(cm->name, "fpga") ? -1 : 0; }

/* ---- nmi_seen ---- */
static int nmi_seen_want(const char *exec) { return X(exec)->nmi_seen; }
static unsigned s_win_hits;   /* cases whose deciding last start fell in [point, point + 6) */
static void test_nmi_seen(const char *exec, const char *cost, unsigned align) {
  Asm a = { { 0 }, 0 }, n = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xa9, 0x80); e3(&a, 0x8d, 0x4200);   /* CLC XCE LDA #$80 STA $4200 */
  for (unsigned i = 0; i < align; i++) e1(&a, 0xea);                       /* NOP x align (14 clocks each) */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  for (unsigned i = 0; i < 60; i++) e3(&a, 0xad, 0x0000);                  /* LDA $0000 (fetch, 2 operands, WRAM read: 4 x 8) */
  e3(&a, 0x4c, loop);                                                      /* JMP loop */
  e1(&n, 0x40);                                                            /* RTI */
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, &n, NULL);
  rig_run(r, 2ull * 262 * 1364 + 4000);
  const uint32_t vdisp = core_ppu_vdisp(r->p);
  const int want = nmi_seen_want(exec), samp = nmi_sample(r->cm);
  uint64_t v = 0;
  for (unsigned f = 0; f < 2; f++) {
    v = line_start(r, v + 1, vdisp);
    const uint64_t due = v + (uint64_t)want;
    const Rec *nr = NULL;
    for (unsigned i = 0; i < r->nrec && !nr; i++) if (r->rec[i].kind == QM_EVENT_NMI && r->rec[i].due >= v && r->rec[i].due < v + 1364) nr = &r->rec[i];
    CHECK(nr != NULL);
    if (nr && nr->due != due) { fprintf(stderr, "  nmi_seen (%s, %s) align %u field %u: NMI due line + %lld, want + %d\n", exec, cost, align, f,
                                        (long long)(nr->due - v), want); g_fail++; }
    /* the entry: the first step whose PC was the handler's after a step that started in main; L = the step before it */
    unsigned e = 0;
    for (unsigned i = 1; i < r->nst && !e; i++) if (r->st[i].start >= v && r->st[i].pc == 0x9000 && r->st[i - 1].pc != 0x9000 && r->st[i - 1].pc != 0x9001) e = i - 1;
    if (!e || e < 2) { CHECK(e >= 2); continue; }
    const Step *L = &r->st[e - 1], *P = &r->st[e - 2];
    if (L->op != 0xad || P->op != 0xad || L->end - L->start != 32 || P->end - P->start != 32) continue;   /* a refresh or another opcode: not judged */
    const int64_t ls = (int64_t)(L->end - 8 - v), ps = (int64_t)(P->end - 8 - v);
    const int ok = ls + samp >= want && ps + samp < want;
    if (!ok) { fprintf(stderr, "  nmi_seen (%s, %s) align %u field %u: taken after the LDA whose last cycle starts at line + %lld (previous + %lld); want the first at >= %d\n",
                       exec, cost, align, f, (long long)ls, (long long)ps, want - samp); g_fail++; }
    if (ls >= want && ls < want + 6) s_win_hits++;

  }
  rig_free(r); free(r);
}

/* ---- autojoy ---- */
typedef struct Joy { unsigned from, grid, phase, sample, busy, any; uint16_t edges[17]; } Joy;
static Joy joy_want(const char *exec) {
  const ShapeAutoJoy *x = &X(exec)->joy;
  Joy j = { x->from, x->grid, x->phase, x->sample, x->busy, x->busy_any, { 0 } };
  if (x->nedges != 17) { fprintf(stderr, "  %s: the auto read has %u edges; this test reads 17 (a clear and 16 bits)\n", exec, x->nedges); g_fail++; }
  for (unsigned i = 0; i < 17 && i < x->nedges; i++) j.edges[i] = x->edges[i];
  return j;
}
static uint64_t joy_start(const Joy *j, uint64_t vbl) { const uint64_t f = vbl + j->from; return f + (j->phase + j->grid - f % j->grid) % j->grid; }
static unsigned s_joy_reads;
static void test_autojoy(const char *exec, const char *cost, int en, unsigned align) {
  Asm a = { { 0 }, 0 };
  enum { N = 40 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xc2, 0x10);                         /* CLC XCE REP #$10 */
  e2(&a, 0xa9, (uint8_t)en); e3(&a, 0x8d, 0x4200);                         /* LDA #en STA $4200 */
  const uint16_t w = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x10, (uint8_t)(w - (0x8000 + a.n + 2)));   /* wait: LDA $4212 BPL wait (vblank) */
  for (unsigned i = 0; i < align; i++) e1(&a, 0xea);
  e3(&a, 0xa2, 0x0000);                                                    /* LDX #0 */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e1(&a, 0x9f); e3(&a, 0x00, 0x7e20);                /* LDA $4212 STA $7E2000,X */
  e3(&a, 0xad, 0x4218); e1(&a, 0x9f); e3(&a, 0x00, 0x7e60);                /* LDA $4218 STA $7E6000,X */
  e1(&a, 0xe8); e3(&a, 0xe0, N); e2(&a, 0xd0, (uint8_t)(loop - (0x8000 + a.n + 2)));   /* INX CPX #N BNE loop */
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  const Joy j = joy_want(exec);
  const uint16_t pad = 0xa5c3;
  r->b->ports.live[0] = pad;
  rig_run(r, 262ull * 1364 + 20000);
  const uint64_t vbl = line_start(r, 0, core_ppu_vdisp(r->p)), S = joy_start(&j, vbl);
  /* the loop's reads, by the steps the rig recorded: the k-th LDA $4212 / LDA $4218 at the loop's address stored at X = k; the register read is the
   * fourth cycle (three 8-clock ROM cycles before it), sampled 2 clocks in (a 6-clock read); a step with a halt inside (not 30 clocks) is not judged */
  uint64_t t12[N], t18[N]; unsigned n12 = 0, n18 = 0;
  for (unsigned i = 0; i < r->nst; i++) {
    const Step *x = &r->st[i];
    const uint64_t t = x->end - x->start == 30 ? x->start + 24 + 2 : 0;
    if (x->pc == loop && n12 < N) t12[n12++] = t;
    if (x->pc == (uint32_t)loop + 7u && n18 < N) t18[n18++] = t;
  }
  unsigned bad = 0;
  for (unsigned k = 0; k < N && n12 == N && n18 == N; k++) {
    if (t12[k]) {
      const uint64_t t = t12[k];
      const int want = t >= S && t < S + j.busy && (en || j.any), got = r->b->wram[0x2000 + k] & 1;
      if (got != want && bad++ < 4) fprintf(stderr, "  autojoy (%s, %s) en %d align %u: $4212 at start %+lld busy %d, want %d\n", exec, cost, en, align, (long long)(t - S), got, want);
      s_joy_reads++;
    }
    if (t18[k]) {
      const uint64_t t = t18[k];
      unsigned kk = 0; for (unsigned e = 0; e < 17; e++) if (S + j.edges[e] <= t) kk = e + 1;
      const unsigned bits = kk ? kk - 1 : 0;
      const uint16_t v = !en || !kk ? 0 : bits >= 16 ? pad : (uint16_t)(pad >> (16 - bits));
      const uint8_t got = r->b->wram[0x6000 + k];
      if (got != (uint8_t)v && bad++ < 4) fprintf(stderr, "  autojoy (%s, %s) en %d align %u: $4218 at start %+lld = %02x, want %02x\n", exec, cost, en, align, (long long)(t - S), got, (uint8_t)v);
    }
  }
  g_fail += bad != 0;
  rig_free(r); free(r);
}
/* the pads are taken at start + sample: changed at start + 2 (before start + 128), they reach the read iff sample > 2 */
static void test_autojoy_sample(const char *exec, const char *cost) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x4200);
  const uint16_t w1 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xf0, (uint8_t)(w1 - (0x8000 + a.n + 2)));
  const uint16_t w2 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xd0, (uint8_t)(w2 - (0x8000 + a.n + 2)));
  e3(&a, 0xad, 0x4218); e3(&a, 0x8d, 0x1010); e3(&a, 0xad, 0x4219); e3(&a, 0x8d, 0x1011);
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  const Joy j = joy_want(exec);
  const uint16_t pa[2] = { 0x1111, 0 }, pb[2] = { 0xa5c3, 0 };
  core_board_set_pads(r->b, pa, 0);
  const uint64_t vbl = line_start(r, 0, core_ppu_vdisp(r->p)), S = joy_start(&j, vbl);
  rig_run(r, S + 1);
  const uint64_t t1 = core_log_clock(&r->c->log);
  core_board_set_pads(r->b, pb, t1);
  rig_run(r, S + 8000);
  const uint16_t got = (uint16_t)(r->b->wram[0x1010] | r->b->wram[0x1011] << 8), want = t1 > S + j.sample ? 0x1111 : 0xa5c3;
  if (got != want) fprintf(stderr, "  autojoy sample (%s, %s): pads changed at start %+lld, read %04x want %04x (taken at start + %u)\n", exec, cost,
                           (long long)(t1 - S), got, want, j.sample);
  CHECK(got == want && (t1 <= S + 128));
  rig_free(r); free(r);
}

/* ---- joyser ---- */
static unsigned s_joyser_judged;
static void test_joyser(const char *exec, const char *cost, unsigned d) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x4200);       /* CLC XCE LDA #1 STA $4200 */
  const uint16_t w1 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xf0, (uint8_t)(w1 - (0x8000 + a.n + 2)));   /* wait for busy */
  e2(&a, 0xa2, (uint8_t)d);                                                    /* LDX #d */
  const uint16_t dl = (uint16_t)(0x8000 + a.n);
  e1(&a, 0xca); e2(&a, 0xd0, (uint8_t)(dl - (0x8000 + a.n + 2)));             /* DEX BNE */
  const uint16_t rd = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4016); e3(&a, 0x8d, 0x1000);                                  /* LDA $4016 STA $1000 */
  const uint16_t w2 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xd0, (uint8_t)(w2 - (0x8000 + a.n + 2)));   /* wait for the end */
  e3(&a, 0xad, 0x4218); e3(&a, 0x8d, 0x1010); e3(&a, 0xad, 0x4219); e3(&a, 0x8d, 0x1011);
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  const uint16_t pad = 0xa5c3;
  r->b->ports.live[0] = pad;
  const Joy j = joy_want(exec);
  rig_run(r, 262ull * 1364 + 20000);
  const uint64_t vbl = line_start(r, 0, core_ppu_vdisp(r->p)), S = joy_start(&j, vbl);
  const Step *x = NULL;
  for (unsigned i = 0; i < r->nst && !x; i++) if (r->st[i].pc == rd) x = &r->st[i];
  CHECK(x != NULL);
  if (!x || x->end - x->start != 36) { rig_free(r); free(r); return; }
  const uint64_t c0 = x->start + 24, c1 = c0 + 12;   /* the $4016 read's cycle */
  for (unsigned e = 0; e < 17; e++) if (S + j.edges[e] >= c0 && S + j.edges[e] <= c1) { rig_free(r); free(r); return; }   /* an edge inside the cycle: not judged */
  if (c0 < S + j.sample || c1 >= S + j.busy) { rig_free(r); free(r); return; }   /* only reads inside the auto read */
  uint8_t want_v; uint16_t want_reg;
  if (X(exec)->joy.serial) {   /* serial: the edges before the read, the read, the edges after, on one pad counter */
    unsigned cnt = 0; uint16_t reg = 0; int done = 0; want_v = 0;
    for (unsigned e = 1; e < 17; e++) {
      if (!done && S + j.edges[e] > c0) { want_v = cnt >= 16 ? 1 : (uint8_t)(pad >> (15 - cnt) & 1); cnt++; done = 1; }
      reg = (uint16_t)(reg << 1 | (cnt >= 16 ? 1 : (pad >> (15 - cnt) & 1))); cnt++;
    }
    if (!done) want_v = 1;
    want_reg = reg;
  } else { want_v = 1; want_reg = pad; }
  const uint8_t got_v = r->b->wram[0x1000] & 1; const uint16_t got_reg = (uint16_t)(r->b->wram[0x1010] | r->b->wram[0x1011] << 8);
  if (got_v != want_v || got_reg != want_reg) { fprintf(stderr, "  joyser (%s, %s) d %u: $4016 read at start %+lld = %u want %u; $4218 %04x want %04x\n", exec, cost, d,
                                                        (long long)(c0 - S), got_v, want_v, got_reg, want_reg); g_fail++; }
  s_joyser_judged++;
  rig_free(r); free(r);
}

/* ---- ports (DEV-01): a port with no device ---- */
/* The run's port setup (core_board_set_ports): a port set to "none" holds the bsnes v115 empty-port device (sfc/controller/controller.cpp:41 builds a plain Controller;
 * controller.hpp:20 data() returns 0, whatever the strobe or the clock), so $4016 / $4017 bit 0 reads 0 on every read and the auto-joypad registers of that port shift in
 * 0; a pad on the other port is unaffected (bits 0..15 the buttons in the serial order, then 1). The same in every execution x cost pair (MesenCE and the RTL read 0 too). */
static unsigned s_ports_judged;
static void test_ports(const char *exec, const char *cost, unsigned none1, unsigned none2) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);                                                  /* CLC XCE */
  e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x4016); e2(&a, 0xa9, 0x00); e3(&a, 0x8d, 0x4016);   /* strobe 1, 0: the pads latch */
  for (unsigned i = 0; i < 18; i++) { e3(&a, 0xad, 0x4017); e3(&a, 0x8d, (uint16_t)(0x1100 + i)); }
  for (unsigned i = 0; i < 18; i++) { e3(&a, 0xad, 0x4016); e3(&a, 0x8d, (uint16_t)(0x1200 + i)); }
  e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x4200);                                    /* LDA #1 STA $4200 */
  const uint16_t w1 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xf0, (uint8_t)(w1 - (0x8000 + a.n + 2)));   /* wait for busy */
  const uint16_t w2 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xd0, (uint8_t)(w2 - (0x8000 + a.n + 2)));   /* wait for the end */
  for (unsigned i = 0; i < 4; i++) { e3(&a, 0xad, (uint16_t)(0x4218 + i)); e3(&a, 0x8d, (uint16_t)(0x1010 + i)); }
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  const uint16_t pad[2] = { 0xa5c3, 0x5a3c };
  core_board_set_ports(r->b, none1, none2);
  r->b->ports.live[0] = pad[0]; r->b->ports.live[1] = pad[1];
  rig_run(r, 262ull * 1364 * 2);
  const unsigned none[2] = { none1, none2 };
  unsigned bad = 0;
  for (unsigned p = 0; p < 2; p++) {
    for (unsigned i = 0; i < 18; i++) {
      const uint8_t want = none[p] ? 0 : i < 16 ? (uint8_t)(pad[p] >> (15 - i) & 1) : 1, got = r->b->wram[(p ? 0x1100 : 0x1200) + i];
      const uint8_t mask = p ? 0x1f : 0x03, wantv = p ? (uint8_t)(0x1c | want) : want;
      if ((got & mask) != wantv && bad++ < 4) fprintf(stderr, "  ports (%s, %s) none %u %u: $401%c read %u = %02x, want %02x (masked %02x)\n", exec, cost, none1, none2, p ? '7' : '6', i, got, wantv, mask);
    }
    const uint16_t reg = (uint16_t)(r->b->wram[0x1010 + 2 * p] | r->b->wram[0x1011 + 2 * p] << 8), want = none[p] ? 0 : pad[p];
    if (reg != want && bad++ < 4) fprintf(stderr, "  ports (%s, %s) none %u %u: $421%c = %04x, want %04x\n", exec, cost, none1, none2, p ? 'A' : '8', reg, want);
  }
  g_fail += bad != 0;
  s_ports_judged++;
  rig_free(r); free(r);
}

/* ---- readpt ---- */
static unsigned s_readpt_win;
static void test_readpt(const char *exec, const char *cost, unsigned d, unsigned nops) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xc2, 0x10); e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x4200);   /* CLC XCE REP #$10 LDA #1 STA $4200 */
  for (unsigned i = 0; i < nops; i++) e1(&a, 0xea);
  e3(&a, 0xa2, (uint16_t)d);                                                  /* LDX #d (16-bit): a delay to the vblank line */
  const uint16_t dl = (uint16_t)(0x8000 + a.n);
  e1(&a, 0xca); e2(&a, 0xd0, (uint8_t)(dl - (0x8000 + a.n + 2)));
  const uint16_t rd = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4016); e3(&a, 0x8d, 0x1000);
  const uint16_t w2 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xf0, (uint8_t)(w2 - (0x8000 + a.n + 2)));   /* busy */
  const uint16_t w3 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xd0, (uint8_t)(w3 - (0x8000 + a.n + 2)));   /* end */
  e3(&a, 0xad, 0x4218); e3(&a, 0x8d, 0x1010); e3(&a, 0xad, 0x4219); e3(&a, 0x8d, 0x1011);
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  const uint16_t pad = 0xa5c3;
  r->b->ports.live[0] = pad;
  const Joy j = joy_want(exec);
  rig_run(r, 262ull * 1364 + 20000);
  const uint64_t vbl = line_start(r, 0, core_ppu_vdisp(r->p)), S = joy_start(&j, vbl);
  const Step *x = NULL;
  for (unsigned i = 0; i < r->nst && !x; i++) if (r->st[i].pc == rd) x = &r->st[i];
  if (!x || x->end - x->start != 36) { rig_free(r); free(r); return; }
  const uint64_t c0 = x->start + 24;
  if (c0 + 16 < S || c0 > S + 8) { rig_free(r); free(r); return; }
  const ShapeScpuPoints *xp = X(exec);
  const unsigned point = xp->read_sample_end ? 12u - xp->read_sample_end : xp->read_sample;   /* the 12-clock read's sample point */
  const int after = c0 + point >= S + (xp->joy.serial ? 0 : j.sample);
  uint8_t want_v; uint16_t want_reg;
  if (xp->joy.serial) { want_v = after ? (uint8_t)(pad >> 14 & 1) : 0; want_reg = after ? 0xcb87 : pad; }
  else { want_v = after ? 1 : 0; want_reg = pad; }
  const uint8_t got_v = r->b->wram[0x1000] & 1; const uint16_t got_reg = (uint16_t)(r->b->wram[0x1010] | r->b->wram[0x1011] << 8);
  if (got_v != want_v || got_reg != want_reg) { fprintf(stderr, "  readpt (%s, %s): $4016 cycle at S %+lld (sample +%u): %u want %u; $4218 %04x want %04x\n", exec, cost,
                                                        (long long)(c0 - S), point, got_v, want_v, got_reg, want_reg); g_fail++; }
  if (point != 2 && (c0 + 2 < S) != (c0 + point < S)) s_readpt_win++;
  rig_free(r); free(r);
}

/* ---- rdnmi ---- */
typedef struct Rdnmi { unsigned set, clear, keep_from, keep_len; } Rdnmi;
static Rdnmi rdnmi_want(const char *exec) { const ShapeScpuPoints *x = X(exec); return (Rdnmi){ x->rdnmi_set, x->rdnmi_clear, x->rdnmi_keep_from, x->rdnmi_keep_len }; }
static unsigned s_rdnmi_keep, s_rdnmi_set, s_rdnmi_clear;
static void test_rdnmi(const char *exec, const char *cost, unsigned d, unsigned nops) {
  Asm a = { { 0 }, 0 };
  enum { N = 12 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xc2, 0x10);
  for (unsigned i = 0; i < nops; i++) e1(&a, 0xea);
  e3(&a, 0xa2, (uint16_t)d);
  const uint16_t dl = (uint16_t)(0x8000 + a.n);
  e1(&a, 0xca); e2(&a, 0xd0, (uint8_t)(dl - (0x8000 + a.n + 2)));
  e3(&a, 0xa2, 0x0000);
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4210); e1(&a, 0x9f); e3(&a, 0x00, 0x7e20);                   /* LDA $4210 STA $7E2000,X */
  e1(&a, 0xe8); e3(&a, 0xe0, N); e2(&a, 0xd0, (uint8_t)(loop - (0x8000 + a.n + 2)));
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  rig_run(r, 2ull * 262 * 1364);
  const Rdnmi w = rdnmi_want(exec);
  const uint32_t vdisp = core_ppu_vdisp(r->p);
  const uint64_t v1 = line_start(r, 0, vdisp), f1 = line_start(r, v1, 0);
  /* the model over the reads in order: the flag rises at v1 + set, falls at f1 + clear; a read clears it unless inside the keep window */
  int line = 0; uint64_t last = 0; unsigned k = 0, bad = 0;
  for (unsigned i = 0; i < r->nst && k < N; i++) {
    const Step *x = &r->st[i];
    if (x->pc != loop) continue;
    const uint64_t t = x->start + 24 + 2;
    const int judged = x->end - x->start == 30;
    /* events between the previous read and this one */
    if (last < v1 + w.set && t >= v1 + w.set) line = 1;
    if (last < f1 + w.clear && t >= f1 + w.clear) line = 0;
    const int want = line;
    if (line && !(t >= v1 + w.keep_from && t < v1 + w.keep_from + w.keep_len)) line = 0;
    const int got = r->b->wram[0x2000 + k] >> 7;
    if (judged) {
      if (got != want && bad++ < 3) fprintf(stderr, "  rdnmi (%s, %s) d %u n %u: read %u at vblank line %+lld / field %+lld = %d, want %d\n", exec, cost, d, nops, k,
                                            (long long)(t - v1), (long long)t - (long long)f1, got, want);
      s_rdnmi_keep += t >= v1 + w.keep_from && t < v1 + w.keep_from + w.keep_len;
      s_rdnmi_set += t >= v1 && t < v1 + w.set;
      s_rdnmi_clear += t >= f1 && t < f1 + w.clear;
    }
    last = t; k++;
  }
  CHECK(k == N);
  g_fail += bad != 0;
  rig_free(r); free(r);
}

/* ---- hnest ---- */
/* the pair's DMA shape of `kind` as the board composes it (core_board.c pair_dma_shape): the cost model's clocks, the execution model's placement */
static DmaShape pair_shape(const char *exec, const char *cost, uint8_t kind) {
  unsigned n = 0, m = 0;   /* the set first: n is read after the call fills it */
  const DmaShape *cset = scpu_dma_shapes(shape_ref_parse(cost, SHAPE_REF_BSNES), &n), *s = dma_shape_find(cset, n, kind);
  DmaShape out = *s;
  const DmaNative *x = X(exec)->dma_native ? &X(exec)->dma_native[kind == QM_UNIT_DMA_HDMA] : NULL;
  const DmaShape *eset = scpu_dma_shapes(shape_ref_parse(exec, SHAPE_REF_BSNES), &m), *e = dma_shape_find(eset, m, kind);
  if (!x) x = &e->native;
  out.native.landing = x->landing; out.native.nested = x->nested; out.native.same_edge = x->same_edge;
  return out;
}
/* an HDMA request lands at the first general DMA byte end E with E - D >= the general shape's HDMA landing age (slots part); its first byte is written
 * at the landing + the HDMA's set-up clocks + one slot (8), with no alignment step (nested align_grid 0: the only nested rule this test covers) */
static unsigned hnest_age(const char *exec, const char *cost) { return pair_shape(exec, cost, QM_UNIT_DMA_GENERAL).native.landing.min_age[DMA_LK_HDMA][DMA_PART_SLOTS]; }
static unsigned hnest_setup(const char *exec, const char *cost) {
  const DmaShape h = pair_shape(exec, cost, QM_UNIT_DMA_HDMA);
  if (h.native.nested.align_grid) { fprintf(stderr, "  hnest (%s, %s): a nested alignment step (%u): not covered by this test\n", exec, cost, h.native.nested.align_grid); g_fail++; }
  return h.setup_clocks;
}
static unsigned s_hnest_judged;
static void test_hnest(const char *exec, const char *cost, unsigned d, unsigned nops) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xc2, 0x10);                                         /* CLC XCE REP #$10 */
  e3(&a, 0xad, 0x4212); e2(&a, 0x10, 0xfb);                                               /* wait for vblank */
  static const uint16_t regs[][2] = { { 0x4310, 0x00 }, { 0x4311, 0xff }, { 0x4312, 0x00 }, { 0x4313, 0x84 }, { 0x4314, 0x00 }, { 0x420c, 0x02 },   /* HDMA ch 1: $8400 -> B $FF */
                                      { 0x4300, 0x00 }, { 0x4301, 0xff }, { 0x4302, 0x00 }, { 0x4303, 0x80 }, { 0x4304, 0x00 }, { 0x4305, 0x00 }, { 0x4306, 0x01 } };   /* DMA ch 0: 256 bytes */
  for (unsigned i = 0; i < sizeof regs / sizeof regs[0]; i++) { e2(&a, 0xa9, (uint8_t)regs[i][1]); e3(&a, 0x8d, regs[i][0]); }
  e3(&a, 0xad, 0x4212); e2(&a, 0x30, 0xfb);                                               /* wait for the vblank's end (the HDMA init ran) */
  for (unsigned i = 0; i < nops; i++) e1(&a, 0xea);
  e3(&a, 0xa2, (uint16_t)d);
  const uint16_t dl = (uint16_t)(0x8000 + a.n);
  e1(&a, 0xca); e2(&a, 0xd0, (uint8_t)(dl - (0x8000 + a.n + 2)));
  e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x420b);                                               /* start the DMA */
  e2(&a, 0x80, 0xfe);
  CHECK(a.n <= 0x400);
  a.b[0x400] = 0xff; for (unsigned i = 0; i < 127; i++) a.b[0x401 + i] = 0x11; a.b[0x480] = 0x00; a.n = 0x481;   /* 127 lines, one byte each */
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  rig_run(r, 2ull * 262 * 1364);
  /* the DMA's byte writes and the HDMA's; the HDMA line requests */
  uint64_t g0 = UINT64_MAX, g1 = 0;
  for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_UNIT_DMA_GENERAL) { if (g0 == UINT64_MAX) g0 = r->rec[i].due; g1 = r->rec[i].due; }
  CHECK(g0 != UINT64_MAX);
  const unsigned age = hnest_age(exec, cost), want_gap = hnest_setup(exec, cost) + 8;
  unsigned bad = 0;
  for (unsigned i = 0; i < r->nrec; i++) {
    if (r->rec[i].kind != QM_EVENT_HALT_HDMA) continue;
    const uint64_t D = r->rec[i].due;
    if (D < g0 + 64 || D + 128 > g1) continue;   /* only requests well inside the byte run */
    uint64_t E = UINT64_MAX, H = UINT64_MAX, L = 0;
    for (unsigned k = 0; k < r->nrec; k++) {
      if (r->rec[k].kind == QM_UNIT_DMA_GENERAL && r->rec[k].due >= D + age && E == UINT64_MAX) E = r->rec[k].due;
      if (r->rec[k].kind == QM_UNIT_DMA_HDMA && r->rec[k].due > D && H == UINT64_MAX) H = r->rec[k].due;
    }
    for (unsigned k = 0; k < r->nrec; k++) if (r->rec[k].kind == QM_UNIT_DMA_GENERAL && r->rec[k].due < H) L = r->rec[k].due;
    s_hnest_judged++;
    if ((L != E || H - L != want_gap) && bad++ < 2)
      fprintf(stderr, "  hnest (%s, %s) d %u n %u: request at line %+lld: landed after the byte at D%+lld (want D%+lld), first HDMA byte at landing + %llu (want + %u)\n",
              exec, cost, d, nops, (long long)(D % 1364), (long long)L - (long long)D, (long long)E - (long long)D, (unsigned long long)(H - L), want_gap);
  }
  g_fail += bad != 0;
  rig_free(r); free(r);
}

/* ---- power ---- */
static void stl(Asm *a, uint16_t adr) { e1(a, 0x8f); e1(a, (uint8_t)adr); e1(a, (uint8_t)(adr >> 8)); e1(a, 0x7e); }   /* STA $7Exxxx */
static void test_power(const char *exec, const char *cost) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);                                                              /* CLC XCE (8-bit A, X) */
  e2(&a, 0xa2, 0x00);
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xbd, 0x4300); e1(&a, 0x9f); e3(&a, 0x00, 0x7e20);                                /* LDA $4300,X STA $7E2000,X */
  e1(&a, 0xe8); e2(&a, 0xe0, 0x80); e2(&a, 0xd0, (uint8_t)(loop - (0x8000 + a.n + 2)));
  e3(&a, 0xad, 0x4213); stl(&a, 0x2080);                                              /* $4213 */
  e2(&a, 0xa9, 0x02); e3(&a, 0x8d, 0x4203);                                                /* WRMPYB = 2 alone */
  for (unsigned i = 0; i < 8; i++) e1(&a, 0xea);
  e3(&a, 0xad, 0x4216); stl(&a, 0x2081); e3(&a, 0xad, 0x4217); stl(&a, 0x2082);
  e2(&a, 0xa9, 0x02); e3(&a, 0x8d, 0x4206);                                                /* WRDIVB = 2 alone */
  for (unsigned i = 0; i < 16; i++) e1(&a, 0xea);
  for (unsigned i = 0; i < 4; i++) { e3(&a, 0xad, (uint16_t)(0x4214 + i)); stl(&a, (uint16_t)(0x2083 + i)); }
  e2(&a, 0xa9, 0x5a); e3(&a, 0x8d, 0x431f); e3(&a, 0xad, 0x431b); stl(&a, 0x2087);    /* $431F = $5A, then read $431B */
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  rig_run(r, 60000);
  const ShapeScpuPoints *x = X(exec);
  const uint8_t *w = &r->b->wram[0x2000];
  unsigned bad = 0;
  for (unsigned i = 0; i < 0x80; i++) {
    const unsigned f = i & 15;
    const uint8_t want = x->dma_unused_open && f >= 12 && f <= 14 ? 0x43 : x->power_dma;   /* open bus: LDA $43xx,X's operand high byte */
    if (w[i] != want && bad++ < 3) fprintf(stderr, "  power (%s, %s): $43%02X = %02x, want %02x\n", exec, cost, i, w[i], want);
  }
  const unsigned mul = x->power_wrmpya * 2u, quo = x->power_wrdiva / 2u, rem = x->power_wrdiva % 2u;   /* WRMPYB = 2, WRDIVB = 2 with the power-on WRMPYA / WRDIVA */
  const uint8_t want_rest[8] = { x->rdio_wrio ? 0xff : 0x42 /* WRIO at power-on $FF, else the open bus */, (uint8_t)mul, (uint8_t)(mul >> 8), (uint8_t)quo, (uint8_t)(quo >> 8),
                                 (uint8_t)rem, (uint8_t)(rem >> 8), x->dma_unused_open ? 0x5a : x->power_dma };
  static const char *const names[8] = { "$4213", "$4216 (mul)", "$4217 (mul)", "$4214 (div)", "$4215 (div)", "$4216 (div)", "$4217 (div)", "$431B after $431F" };
  for (unsigned i = 0; i < 8; i++) if (w[0x80 + i] != want_rest[i] && bad++ < 6) fprintf(stderr, "  power (%s, %s): %s = %02x, want %02x\n", exec, cost, names[i], w[0x80 + i], want_rest[i]);
  g_fail += bad != 0;
  rig_free(r); free(r);
}

/* ---- mdr ---- */
static void test_mdr(const char *exec, const char *cost) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  e2(&a, 0xa9, 0x5a); e3(&a, 0x8d, 0x437f); e2(&a, 0xa9, 0xa5); e3(&a, 0x8d, 0x1fff);
  e2(&a, 0xc2, 0x20);                                                                     /* REP #$20 */
  e3(&a, 0xad, 0x437f); e3(&a, 0x8d, 0x0100); e3(&a, 0xad, 0x421f); e3(&a, 0x8d, 0x0102); e3(&a, 0xad, 0x1fff); e3(&a, 0x8d, 0x0104);
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  rig_run(r, 20000);
  const int keep = X(exec)->io_reads_keep_mdr;   /* kept: the open bus is the operand's high byte; else the low byte's read */
  const uint8_t want[3] = { keep ? 0x43 : 0x5a, keep ? 0x42 : 0x00, 0xa5 };
  static const char *const names[3] = { "$437F", "$421F", "$1FFF" };
  unsigned bad = 0;
  for (unsigned i = 0; i < 3; i++) if (r->b->wram[0x101 + 2 * i] != want[i] && bad++ < 3)
    fprintf(stderr, "  mdr (%s, %s): LDA %s high byte %02x, want %02x\n", exec, cost, names[i], r->b->wram[0x101 + 2 * i], want[i]);
  g_fail += bad != 0;
  rig_free(r); free(r);
}

/* ---- timeup ---- */
static unsigned s_timeup_keep;
static void test_timeup(const char *exec, const char *cost, unsigned d, unsigned nops) {
  Asm a = { { 0 }, 0 };
  enum { N = 12, VT = 20 };
  e1(&a, 0x18); e1(&a, 0xfb); e1(&a, 0x78); e2(&a, 0xc2, 0x10);                          /* CLC XCE SEI REP #$10 */
  e2(&a, 0xa9, VT); e3(&a, 0x8d, 0x4209); e3(&a, 0x9c, 0x420a); e2(&a, 0xa9, 0x20); e3(&a, 0x8d, 0x4200);   /* V-IRQ at line VT */
  for (unsigned i = 0; i < nops; i++) e1(&a, 0xea);
  e3(&a, 0xa2, (uint16_t)d);
  const uint16_t dl = (uint16_t)(0x8000 + a.n);
  e1(&a, 0xca); e2(&a, 0xd0, (uint8_t)(dl - (0x8000 + a.n + 2)));
  e3(&a, 0xa2, 0x0000);
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4211); e1(&a, 0x9f); e3(&a, 0x00, 0x7e20);                               /* LDA $4211 STA $7E2000,X */
  e1(&a, 0xe8); e3(&a, 0xe0, N); e2(&a, 0xd0, (uint8_t)(loop - (0x8000 + a.n + 2)));
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  rig_run(r, 40000);
  const unsigned keep = X(exec)->timeup_keep_len;
  const DevRef ref = (DevRef)shape_ref_parse(cost, SHAPE_REF_BSNES);
  const uint64_t R = scpu_irq_line_clock(ref, scpu_irq_match_clock(ref, line_start(r, 0, VT), 0, 0));
  int up = 0, risen = 0; unsigned k = 0, bad = 0;   /* the flag over the reads in order: up from R; a read clears it unless inside [R, R + keep) */
  for (unsigned i = 0; i < r->nst && k < N; i++) {
    const Step *x = &r->st[i];
    if (x->pc != loop) continue;
    const uint64_t t = x->start + 24 + 2;
    if (!risen && t >= R) up = risen = 1;
    const int want = up, in_keep = up && t < R + keep;
    const int got = r->b->wram[0x2000 + k] >> 7;
    if (x->end - x->start == 30) {
      if (got != want && bad++ < 3) fprintf(stderr, "  timeup (%s, %s) d %u n %u: read %u at rise %+lld = %d, want %d\n", exec, cost, d, nops, k, (long long)t - (long long)R, got, want);
      s_timeup_keep += in_keep && keep;
    }
    if (up && !in_keep) up = 0;
    k++;
  }
  CHECK(k == N);
  g_fail += bad != 0;
  rig_free(r); free(r);
}

/* ---- wriolatch ---- */
static unsigned s_wrio_judged;
static void test_wriolatch(const char *exec, const char *cost, unsigned d, unsigned nops) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xc2, 0x10);
  for (unsigned i = 0; i < nops; i++) e1(&a, 0xea);
  e3(&a, 0xa2, (uint16_t)d);
  const uint16_t dl = (uint16_t)(0x8000 + a.n);
  e1(&a, 0xca); e2(&a, 0xd0, (uint8_t)(dl - (0x8000 + a.n + 2)));
  const uint16_t wr = (uint16_t)(0x8000 + a.n);
  e3(&a, 0x9c, 0x4201);                                                                    /* STZ $4201 */
  static const uint16_t rd[5] = { 0x213f, 0x213c, 0x213c, 0x213d, 0x213d };
  for (unsigned i = 0; i < 5; i++) { e3(&a, 0xad, rd[i]); e1(&a, 0x8f); e1(&a, (uint8_t)i); e1(&a, 0x20); e1(&a, 0x7e); }   /* LDA reg STA $7E20xx */
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  rig_run(r, 48ull * d + 5000);
  const Step *w = NULL;
  for (unsigned i = 0; i < r->nst && !w; i++) if (r->st[i].pc == wr) w = &r->st[i];
  CHECK(w != NULL);
  if (w) {
    const int bs = X(exec)->wrio_latch != 0;
    const uint8_t *m = &r->b->wram[0x2000];
    const unsigned latched = m[0] >> 6 & 1, h = (unsigned)(m[1] | (m[2] & 1) << 8), v = (unsigned)(m[3] | (m[4] & 1) << 8);
    CoreBeam bm; core_ppu_beam_at(r->p, w->end, &bm);
    const unsigned want_h = scpu_latch_dot((DevRef)shape_ref_parse(cost, SHAPE_REF_BSNES), (unsigned)(w->end - bm.line_start), bm.line_len != 1364);
    int bad = latched != (unsigned)bs;
    if (bs && !bad) { bad = v != bm.v || h != want_h; s_wrio_judged++; }
    if (bad) { fprintf(stderr, "  wriolatch (%s, %s) d %u n %u: latched %u h %u v %u, want latched %d h %u v %u\n", exec, cost, d, nops, latched, h, v, bs, want_h, bm.v); g_fail++; }
  }
  rig_free(r); free(r);
}

/* ---- irqlock ---- */
static void test_irqlock(const char *exec, const char *cost, int wide, unsigned nops) {
  Asm a = { { 0 }, 0 }, n = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  e3(&a, 0xad, 0x4212); e2(&a, 0x10, 0xfb);                                                /* wait for vblank (the $4210 flag is up, not read) */
  for (unsigned i = 0; i < nops; i++) e1(&a, 0xea);
  if (wide) { e2(&a, 0xc2, 0x20); e3(&a, 0xa9, 0x0080); } else e2(&a, 0xa9, 0x80);         /* REP #$20 LDA #$0080 | LDA #$80 */
  const uint16_t sta = (uint16_t)(0x8000 + a.n);
  e3(&a, 0x8d, 0x4200);                                                                    /* STA $4200: NMI enabled with the flag up */
  for (unsigned i = 0; i < 8; i++) e1(&a, 0xea);
  e2(&a, 0x80, 0xfe);
  e1(&n, 0x40);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, &n, NULL);
  rig_run(r, 262ull * 1364 + 20000);
  unsigned e = 0;
  for (unsigned i = 1; i < r->nst && !e; i++) if (r->st[i].pc == 0x9000 && r->st[i - 1].pc != 0x9000) e = i - 1;
  CHECK(e >= 1);
  if (e >= 1) {
    const uint32_t got = r->st[e - 1].pc;
    /* deferred by bsnes's lock (execution model), or already by the cost model's interrupt cut rule (mesence NMI_ENABLE, fpga sample -1: still the
     * cost model's until step (b), as in nmi_seen) */
    const int lock = wide && (X(exec)->irq_lock || strcmp(cost, "bsnes"));   /* the cost side: mesence / fpga cut rules (cost data until step (b)) */
    const uint32_t want = (uint32_t)(lock || !wide ? sta + 3 : sta);
    if (got != want) { fprintf(stderr, "  irqlock (%s, %s) %s n %u: NMI after the instruction at %04x, want %04x\n", exec, cost, wide ? "16-bit" : "8-bit", nops, got, want); g_fail++; }
  }
  rig_free(r); free(r);
}

/* ---- oamreset ---- */
static void test_oamreset(const char *exec, const char *cost, int late) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xc2, 0x10);
  e2(&a, 0xa9, 0x80); e3(&a, 0x8d, 0x2100);                                                /* force blank */
  e2(&a, 0xa9, 0x20); e3(&a, 0x8d, 0x2102); e3(&a, 0x9c, 0x2103);                          /* base word $20 */
  e3(&a, 0xa2, 0x0040);
  const uint16_t f = (uint16_t)(0x8000 + a.n);
  e2(&a, 0x86, 0x00); e2(&a, 0xa5, 0x00); e3(&a, 0x8d, 0x2104); e1(&a, 0xe8); e3(&a, 0xe0, 0x0060); e2(&a, 0xd0, (uint8_t)(f - (0x8000 + a.n + 2)));   /* bytes $40-$5F = $40-$5F */
  e2(&a, 0xa9, 0x20); e3(&a, 0x8d, 0x2102);
  for (unsigned i = 0; i < 8; i++) { e2(&a, 0xa9, (uint8_t)(0x40 + i)); e3(&a, 0x8d, 0x2104); }   /* the address now byte $48 */
  e3(&a, 0xad, 0x4212); e2(&a, 0x10, 0xfb);                                                /* the vblank line starts */
  if (late) { e3(&a, 0xa2, 0x0030); const uint16_t dl = (uint16_t)(0x8000 + a.n); e1(&a, 0xca); e2(&a, 0xd0, (uint8_t)(dl - (0x8000 + a.n + 2))); }   /* to line vdisp + 1 */
  const uint16_t wr = (uint16_t)(0x8000 + a.n);
  e2(&a, 0xa9, 0x80); e3(&a, 0x8d, 0x2100);
  e3(&a, 0xad, 0x2138); e1(&a, 0x8f); e1(&a, 0x00); e1(&a, 0x20); e1(&a, 0x7e);
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  rig_run(r, 262ull * 1364 + 20000);
  const Step *w = NULL;
  for (unsigned i = 0; i < r->nst && !w; i++) if (r->st[i].pc == (uint32_t)wr + 2) w = &r->st[i];
  CHECK(w != NULL);
  if (w) {
    CoreBeam bm; core_ppu_beam_at(r->p, w->end, &bm);
    const unsigned vd = core_ppu_vdisp(r->p);
    CHECK(bm.v == vd + (late ? 1u : 0u));
    const uint8_t want = !late && X(exec)->inidisp_oam_reset ? 0x40 : 0x48, got = r->b->wram[0x2000];
    if (got != want) { fprintf(stderr, "  oamreset (%s, %s) %s: $2138 = %02x, want %02x (write on line %u)\n", exec, cost, late ? "line vdisp + 1" : "line vdisp", got, want, bm.v); g_fail++; }
  }
  rig_free(r); free(r);
}

/* ---- short339 ---- */
static unsigned s_short_fields;
static void test_short339(const char *exec, const char *cost) {
  Asm a = { { 0 }, 0 }, q = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  e2(&a, 0xa9, 0x53); e3(&a, 0x8d, 0x4207); e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x4208);       /* HTIME 339 */
  e2(&a, 0xa9, 0x10); e3(&a, 0x8d, 0x4200); e1(&a, 0x58);                                   /* H-IRQ, CLI */
  e2(&a, 0x80, 0xfe);
  e3(&q, 0xad, 0x4211); e1(&q, 0x40);                                                      /* ack, RTI */
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, &q);
  rig_run(r, 3ull * 262 * 1364);
  /* fpga's carried match applies to a match the long lines have (the comparator's rows, still the cost model's: mesence's HTIME 339 match is past every
   * line's end, 10 + 4 * 339 = 1366) */
  const unsigned want = X(exec)->irq_short_end_due >= 0 && strcmp(cost, "mesence") ? 1 : 0;
  uint64_t t = 0;
  for (unsigned f = 0; f < 2; f++) {
    const uint64_t l240 = line_start(r, t + 1, 240), l241 = line_start(r, l240, 241);
    t = l241;
    if (l241 - l240 != 1360) continue;
    unsigned n = 0;
    for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_EVENT_IRQ && r->rec[i].due >= l241 && r->rec[i].due < l241 + 1364) n++;
    s_short_fields++;
    if (n != want) { fprintf(stderr, "  short339 (%s, %s) field %u: %u IRQ events due in line 241, want %u\n", exec, cost, f, n, want); g_fail++; }
  }
  rig_free(r); free(r);
}

/* ---- interlace ---- */
static void test_interlace(const char *exec, const char *cost, unsigned d) {
  Asm a = { { 0 }, 0 }, n = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xc2, 0x10);
  e2(&a, 0xa9, 0x80); e3(&a, 0x8d, 0x4200);                                                /* NMI on */
  e3(&a, 0xa2, (uint16_t)d);
  const uint16_t dl = (uint16_t)(0x8000 + a.n);
  e1(&a, 0xca); e2(&a, 0xd0, (uint8_t)(dl - (0x8000 + a.n + 2)));
  const uint16_t wr = (uint16_t)(0x8000 + a.n);
  e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x2133);                                                /* interlace on */
  e2(&a, 0x80, 0xfe);
  e1(&n, 0x40);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, &n, NULL);
  rig_run(r, 2ull * 263 * 1364 + 4000);
  uint64_t nm[2]; unsigned k = 0;
  for (unsigned i = 0; i < r->nrec && k < 2; i++) if (r->rec[i].kind == QM_EVENT_NMI) nm[k++] = r->rec[i].due;
  const Step *w = NULL;
  for (unsigned i = 0; i < r->nst && !w; i++) if (r->st[i].pc == (uint32_t)wr + 2) w = &r->st[i];
  CHECK(k == 2 && w);
  if (k == 2 && w) {
    const unsigned wline = (unsigned)(w->end / 1364);   /* field 0 lines before it are all 1364 clocks */
    const unsigned il = X(exec)->interlace_line;
    const int il0 = il ? wline < il : 0;
    const HaltShape *L = r->p->lines;
    uint64_t want = 0;
    for (unsigned v = 225; v < halt_shape_native_field_lines(L, 0, il0); v++) want += halt_shape_native_line_clocks(L, v, 0, il0);
    for (unsigned v = 0; v < 225; v++) want += halt_shape_native_line_clocks(L, v, 1, 1);
    if (nm[1] - nm[0] != want) { fprintf(stderr, "  interlace (%s, %s) written on line %u: NMI to NMI %llu, want %llu (field 0 interlace %d)\n", exec, cost, wline,
                                         (unsigned long long)(nm[1] - nm[0]), (unsigned long long)want, il0); g_fail++; }
  }
  rig_free(r); free(r);
}

/* ---- ppuwin ---- */
static unsigned s_ppuwin_judged;
static void stl8(Asm *a, uint16_t adr) { e1(a, 0x8f); e1(a, (uint8_t)adr); e1(a, (uint8_t)(adr >> 8)); e1(a, 0x7e); }
static void sti(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }
static void test_ppuwin(const char *exec, const char *cost, unsigned d, unsigned nops) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xc2, 0x10);
  sti(&a, 0x80, 0x2100);
  sti(&a, 0x00, 0x2121); sti(&a, 0x0b, 0x2122); sti(&a, 0x0a, 0x2122);                     /* CGRAM 0 = $0A0B */
  sti(&a, 0x05, 0x2121); sti(&a, 0x0d, 0x2122); sti(&a, 0x0c, 0x2122);                     /* CGRAM 5 = $0C0D */
  sti(&a, 0x00, 0x2102); e3(&a, 0x9c, 0x2103); sti(&a, 0x77, 0x2104); sti(&a, 0x00, 0x2104);   /* OAM byte 0 = $77 */
  sti(&a, 0x0f, 0x2100);                                                                   /* display on */
  for (unsigned i = 0; i < nops; i++) e1(&a, 0xea);
  e3(&a, 0xa2, (uint16_t)d);
  const uint16_t dl = (uint16_t)(0x8000 + a.n);
  e1(&a, 0xca); e2(&a, 0xd0, (uint8_t)(dl - (0x8000 + a.n + 2)));
  const uint16_t first = (uint16_t)(0x8000 + a.n);
  sti(&a, 0x06, 0x2121); sti(&a, 0x11, 0x2122); sti(&a, 0x22, 0x2122);                     /* CGRAM write (entry 6) */
  sti(&a, 0x05, 0x2121); e3(&a, 0xad, 0x213b); stl8(&a, 0x2000); e3(&a, 0xad, 0x213b); stl8(&a, 0x2001);   /* CGRAM read (entry 5) */
  sti(&a, 0x10, 0x2102); e3(&a, 0xad, 0x2138); stl8(&a, 0x2002);                           /* OAM read (byte $20) */
  sti(&a, 0x10, 0x2102); sti(&a, 0x33, 0x2104);
  const uint16_t last = (uint16_t)(0x8000 + a.n);
  sti(&a, 0x44, 0x2104);                                                                   /* OAM write (word $10) */
  sti(&a, 0x80, 0x2100);
  sti(&a, 0x00, 0x2121); e3(&a, 0xad, 0x213b); stl8(&a, 0x2010); e3(&a, 0xad, 0x213b); stl8(&a, 0x2011);
  sti(&a, 0x06, 0x2121); e3(&a, 0xad, 0x213b); stl8(&a, 0x2012); e3(&a, 0xad, 0x213b); stl8(&a, 0x2013);
  sti(&a, 0x10, 0x2102); e3(&a, 0xad, 0x2138); stl8(&a, 0x2014); e3(&a, 0xad, 0x2138); stl8(&a, 0x2015);
  sti(&a, 0x0c, 0x2102); sti(&a, 0x01, 0x2103); e3(&a, 0xad, 0x2138); stl8(&a, 0x2016);     /* high table byte $18 */
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  if ((r->p->ppu->inidisp & 0x80) != (X(exec)->ppu_power_inidisp & 0x80)) { fprintf(stderr, "  ppuwin (%s, %s): INIDISP at power-on = %02x\n", exec, cost, r->p->ppu->inidisp); g_fail++; }
  rig_run(r, 48ull * d + 20000);
  const Step *f = NULL, *l = NULL;
  for (unsigned i = 0; i < r->nst; i++) { if (!f && r->st[i].pc == first) f = &r->st[i]; if (!l && r->st[i].pc == (uint32_t)last + 2u) l = &r->st[i]; }
  CHECK(f && l);
  if (f && l) {
    CoreBeam b0, b1; core_ppu_beam_at(r->p, f->start, &b0); core_ppu_beam_at(r->p, l->end, &b1);
    const unsigned vd = core_ppu_vdisp(r->p);
    if (b0.line_start == b1.line_start && b0.v >= 1 && b0.v < vd && f->start - b0.line_start >= 100 && l->end - b0.line_start < 1090) {
      const unsigned rule = X(exec)->ppu_access_rule;
      const int bs = rule == 1, me = rule == 2;   /* rule 1: OAM at byte 0 / $0218, CGRAM at entry 0; rule 2 (MesenCE): the CGRAM read at entry 0 (no layer enabled), the OAM read at the PPU's sprite address (not judged here:
                                                   * ppu_display_reads_compiled_test checks it), writes at the CPU's addresses; rule 0: the CPU's addresses */
      const uint8_t *m = &r->b->wram[0x2000];
      uint8_t want[10] = { bs || me ? 0x11 : 0x0d, bs || me ? 0x22 : 0x0c, bs ? 0x77 : 0x00,
                           bs ? 0x11 : 0x0b, bs ? 0x22 : 0x0a, bs ? 0x00 : 0x11, bs ? 0x00 : 0x22, bs ? 0x00 : 0x33, bs ? (uint8_t)X(exec)->ppu_power_oam_y : 0x44, bs ? 0x44 : 0x00 };
      if (me) { want[0] = 0x0b; want[1] = 0x0a; want[2] = m[2]; }
      const uint8_t got[10] = { m[0], m[1], m[2], m[0x10], m[0x11], m[0x12], m[0x13], m[0x14], m[0x15], m[0x16] };
      static const char *const nm[10] = { "CGRAM read lo", "CGRAM read hi", "OAM read", "CGRAM 0 lo", "CGRAM 0 hi", "CGRAM 6 lo", "CGRAM 6 hi", "OAM $10 lo", "OAM $10 hi", "OAM high $18" };
      unsigned bad = 0;
      for (unsigned i = 0; i < 10; i++) if (got[i] != want[i] && bad++ < 4) fprintf(stderr, "  ppuwin (%s, %s) line %u hc %llu: %s = %02x, want %02x\n", exec, cost, b0.v,
                                                                                (unsigned long long)(f->start - b0.line_start), nm[i], got[i], want[i]);
      g_fail += bad != 0;
      s_ppuwin_judged += bs;
    }
  }
  rig_free(r); free(r);
}

/* ---- vramblk ---- */
/* The leaf asks the host for the beam (g_ppu_beam_hook) before it gates a VRAM write; the new core gives it none today, so this test installs one that answers with the
 * beam the board set for the access (core_ppu set_ctx_beam). The board does not tag an HDMA write either (g_ppu_wlog_src stays kPpuWlogCpu): the test sets the
 * tag around the write, as the old runner's HDMA does. */
extern bool (*g_ppu_beam_hook)(uint16_t adr, uint16_t *h_clock, uint16_t *v);
extern uint8_t g_ppu_wlog_src;
static const Rig *s_vb_rig;
static bool vb_beam(uint16_t adr, uint16_t *h, uint16_t *v) { (void)adr; *h = s_vb_rig->p->ctx->hPos; *v = s_vb_rig->p->ctx->vPos; return true; }
static unsigned s_vramblk_judged;
static void test_vramblk(const char *exec, const char *cost, unsigned line) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  CorePpu *p = r->p; Ppu *pp = p->ppu;
  const unsigned vd = core_ppu_vdisp(p), hd = X(exec)->ppu_hdma_vram_block;
  s_vb_rig = r; g_ppu_beam_hook = vb_beam;
  uint64_t t = line_start(r, 0, line) + 300;
  /* one write of `val` to VRAM word `adr` ($2118) with the display on or off, by the CPU (src 0) or HDMA (src 2); returns whether it landed */
  struct { uint8_t disp, src; } const cs[] = { { 1, kPpuWlogCpu }, { 1, kPpuWlogHdma }, { 0, kPpuWlogCpu }, { 0, kPpuWlogHdma } };
  for (unsigned i = 0; i < 4; i++) {
    const uint16_t word = (uint16_t)(0x10 + i);
    core_ppu_write(p, 0x00, cs[i].disp ? 0x0f : 0x80, t += 8);
    core_ppu_write(p, 0x15, 0x00, t += 8); core_ppu_write(p, 0x16, (uint8_t)word, t += 8); core_ppu_write(p, 0x17, 0x00, t += 8);
    pp->vram[word] = 0;
    g_ppu_wlog_src = cs[i].src; core_ppu_write(p, 0x18, 0xaa, t += 8); g_ppu_wlog_src = kPpuWlogCpu;
    const int landed = (pp->vram[word] & 0xff) == 0xaa;
    const int want = !cs[i].disp || (cs[i].src == kPpuWlogHdma && !hd);   /* blocked while the display is on, the HDMA's exempt only without the model's rule */
    if (landed != want) { fprintf(stderr, "  vramblk (%s, %s) line %u: %s write, display %s: %s, want %s (ppu_hdma_vram_block %u)\n", exec, cost, line, cs[i].src == kPpuWlogHdma ? "HDMA" : "CPU",
                                  cs[i].disp ? "on" : "off", landed ? "landed" : "dropped", want ? "landed" : "dropped", hd); g_fail++; }
  }
  /* the line after the last visible one: both land */
  t = line_start(r, t, vd) + 300;
  core_ppu_write(p, 0x00, 0x0f, t += 8); core_ppu_write(p, 0x16, 0x30, t += 8); core_ppu_write(p, 0x17, 0x00, t += 8); pp->vram[0x30] = 0;
  g_ppu_wlog_src = kPpuWlogHdma; core_ppu_write(p, 0x18, 0xbb, t += 8); g_ppu_wlog_src = kPpuWlogCpu;
  CHECK((pp->vram[0x30] & 0xff) == 0xbb);
  g_ppu_beam_hook = NULL;
  s_vramblk_judged++;
  rig_free(r); free(r);
}

/* ---- field ---- */
static unsigned s_field_judged;
static void test_field(const char *exec, const char *cost) {
  Asm a = { { 0 }, 0 };
  enum { N = 5 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xc2, 0x10);                          /* CLC XCE REP #$10 */
  e3(&a, 0xad, 0x213f); e1(&a, 0x8f); e3(&a, 0x00, 0x7e21);                /* LDA $213F STA $7E2100: a read in the power-on frame */
  e3(&a, 0xa2, 0x0000);                                                    /* LDX #0 */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x10, 0xfb);                                /* wait: LDA $4212 BPL wait (vblank) */
  e3(&a, 0xad, 0x213f); e1(&a, 0x9f); e3(&a, 0x00, 0x7e20);                /* LDA $213F STA $7E2000,X */
  e1(&a, 0xe8);                                                            /* INX */
  e3(&a, 0xad, 0x4212); e2(&a, 0x30, 0xfb);                                /* wait: LDA $4212 BMI wait (out of vblank) */
  e3(&a, 0xe0, N); e2(&a, 0xd0, (uint8_t)(loop - (0x8000 + a.n + 2)));     /* CPX #N BNE loop */
  e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  rig_run(r, (N + 1ull) * 262 * 1364 + 20000);
  const unsigned power = X(exec)->ppu_field_power;
  for (unsigned k = 0; k <= N; k++) {
    const uint8_t v = k == 0 ? r->b->wram[0x2100] : r->b->wram[0x2000 + k - 1];
    const unsigned frame = k ? k - 1 : 0, want = (power ^ frame) & 1;
    if ((v & 0x03) != 0x03 || (unsigned)(v >> 7) != want) { fprintf(stderr, "  field (%s, %s): $213F read %s%u = %02x, want bit 7 = %u (the power-on frame's flag %u)\n", exec, cost,
                                                                  k ? "in frame " : "early in frame ", frame, v, want, power); g_fail++; }
    s_field_judged++;
  }
  rig_free(r); free(r);
}

/* ---- power-on contents and soft reset (SCPU-34 OAM Y, MEM-01 SRAM, SCPU-35 reset keeps VRAM / CGRAM / OAM) ----
 * The model's values (ppu_power_oam_y, sram_power, reset_keeps_memories) are read from it: a never-written OAM object reads back Y = ppu_power_oam_y through
 * $2138 (the other bytes 0), the cartridge RAM holds sram_power before any write, and a participant reset keeps (or clears) the PPU's memories. */
static void test_powerup(const char *exec, const char *cost) {
  Asm a = { { 0 }, 0 };
  const ShapeScpuPoints *x = X(exec);
  e1(&a, 0x18); e1(&a, 0xfb);                                              /* CLC XCE */
  e2(&a, 0xa9, 0x80); e3(&a, 0x8d, 0x2100);                                /* LDA #$80 STA $2100 (forced blank: the CPU owns OAM) */
  e3(&a, 0x9c, 0x2102); e3(&a, 0x9c, 0x2103);                              /* STZ $2102 STZ $2103 */
  for (unsigned i = 0; i < 8; i++) { e3(&a, 0xad, 0x2138); e3(&a, 0x8d, (uint16_t)(0x300 + i)); }
  e2(&a, 0x80, 0xfe);
  s_rig_ram = 0x2000;
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, NULL, NULL);
  s_rig_ram = 0;
  const unsigned y = x->ppu_power_oam_y;
  uint8_t before[0x2000]; memcpy(before, r->b->cart->ram, sizeof before);
  rig_run(r, 4000);
  const uint8_t want[8] = { 0, (uint8_t)y, 0, 0, 0, (uint8_t)y, 0, 0 };
  for (unsigned i = 0; i < 8; i++) if (r->b->wram[0x300 + i] != want[i]) {
    fprintf(stderr, "  power (%s, %s): $2138 read %u = %02x, want %02x (never-written object: x 00, y %02x, 00, 00)\n", exec, cost, i, r->b->wram[0x300 + i], want[i], y); g_fail++; }
  unsigned bad = 0; for (unsigned i = 0; i < sizeof before; i++) bad += before[i] != x->sram_power;
  if (bad) { fprintf(stderr, "  power (%s, %s): %u of %zu cartridge RAM bytes are not the power-on content %02x\n", exec, cost, bad, sizeof before, x->sram_power); g_fail++; }
  /* a reset of the PPU participant keeps the memories (reset_keeps_memories) or clears them */
  Ppu *pp = r->p->ppu;
  pp->vram[7] = 0xabcd; pp->cgram[5] = 0x7fff; pp->oam[3] = 0x1234; pp->highOam[2] = 0x55;
  qm_part_reset(&r->p->part);
  const int keep = x->reset_keeps_memories;
  const int ok = keep ? pp->vram[7] == 0xabcd && pp->cgram[5] == 0x7fff && pp->oam[3] == 0x1234 && pp->highOam[2] == 0x55
                      : pp->vram[7] == 0 && pp->cgram[5] == 0 && pp->oam[3] == 0 && pp->highOam[2] == 0;
  if (!ok) { fprintf(stderr, "  reset (%s, %s): after a reset VRAM / CGRAM / OAM %s (want %s)\n", exec, cost, keep ? "were cleared" : "were kept", keep ? "kept" : "cleared"); g_fail++; }
  if (keep && pp->oam[0] != (uint16_t)(y << 8)) { fprintf(stderr, "  reset (%s, %s): OAM word 0 = %04x, want the power-on %04x\n", exec, cost, pp->oam[0], y << 8); g_fail++; }
  /* PPU-38: CGRAM words are 15 bits: a $FF, $FF write to color 3 leaves $7FFF (ppu_cgram_15bit) or $FFFF */
  core_ppu_write(r->p, 0x21, 3, 0); core_ppu_write(r->p, 0x22, 0xff, 0); core_ppu_write(r->p, 0x22, 0xff, 0);
  if (pp->cgram[3] != (x->ppu_cgram_15bit ? 0x7fff : 0xffff)) { fprintf(stderr, "  cgram (%s, %s): color 3 = %04x after $FF, $FF (ppu_cgram_15bit %u)\n", exec, cost, pp->cgram[3], x->ppu_cgram_15bit); g_fail++; }
  rig_free(r); free(r);
}

int main(int argc, char **argv) {
  const char *only = argc > 1 ? argv[1] : NULL;
  shape_models_register_builtins();
  if (!only || !strcmp(only, "powerup")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) test_powerup(k_models[e], k_models[c]);
    printf("power: 9 pairs\n");
  }
  if (!only || !strcmp(only, "nmi_seen")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned al = 0; al < 16; al++) test_nmi_seen(k_models[e], k_models[c], al);
    if (!s_win_hits) { fprintf(stderr, "  nmi_seen: no case decided by a last start at the point + 0..5\n"); g_fail++; }
    printf("nmi_seen: %u cases decided in the point's window\n", s_win_hits);
  }
  if (!only || !strcmp(only, "autojoy")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) {
      for (int en = 0; en < 2; en++) for (unsigned al = 0; al < 8; al++) test_autojoy(k_models[e], k_models[c], en, al);
      test_autojoy_sample(k_models[e], k_models[c]);
    }
    printf("autojoy: %u $4212 reads judged\n", s_joy_reads);
  }
  if (!only || !strcmp(only, "joyser")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned d = 1; d < 110; d += 3) test_joyser(k_models[e], k_models[c], d);
    printf("joyser: %u cases judged\n", s_joyser_judged);
  }
  if (!only || !strcmp(only, "ports")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned n = 0; n < 4; n++) test_ports(k_models[e], k_models[c], n & 1, n >> 1);
    printf("ports: %u setups judged\n", s_ports_judged);
  }
  if (!only || !strcmp(only, "readpt")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned d = 8266; d < 8296; d++) for (unsigned n = 0; n < 16; n++) test_readpt(k_models[e], k_models[c], d, n);
    if (!s_readpt_win) { fprintf(stderr, "  readpt: no case where the point and +2 differ\n"); g_fail++; }
    printf("readpt: %u cases where the point and +2 differ\n", s_readpt_win);
  }
  if (!only || !strcmp(only, "rdnmi")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned n = 0; n < 16; n++) {
      for (unsigned d = 8267; d < 8275; d++) test_rdnmi(k_models[e], k_models[c], d, n);   /* the reads cross the vblank line start */
      for (unsigned d = 9628; d < 9636; d++) test_rdnmi(k_models[e], k_models[c], d, n);   /* ... and the next field start, no read in between */
    }
    if (!s_rdnmi_keep || !s_rdnmi_set || !s_rdnmi_clear) { fprintf(stderr, "  rdnmi: windows not reached (keep %u, set %u, clear %u)\n", s_rdnmi_keep, s_rdnmi_set, s_rdnmi_clear); g_fail++; }
    printf("rdnmi: reads before the set point on the vblank line %u, in its keep window %u, before the clear point on line 0 %u\n", s_rdnmi_set, s_rdnmi_keep, s_rdnmi_clear);
  }
  if (!only || !strcmp(only, "hnest")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned d = 150; d < 210; d += 7) for (unsigned n = 0; n < 4; n++) test_hnest(k_models[e], k_models[c], d, n);
    if (!s_hnest_judged) { fprintf(stderr, "  hnest: no request inside a DMA\n"); g_fail++; }
    printf("hnest: %u requests judged\n", s_hnest_judged);
  }
  if (!only || !strcmp(only, "power")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) test_power(k_models[e], k_models[c]);
    printf("power: done\n");
  }
  if (!only || !strcmp(only, "mdr")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) test_mdr(k_models[e], k_models[c]);
    printf("mdr: done\n");
  }
  if (!only || !strcmp(only, "timeup")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned n = 0; n < 16; n++) for (unsigned d = 0; d < 40; d += 2) test_timeup(k_models[e], k_models[c], 700 + d, n);
    if (!s_timeup_keep) { fprintf(stderr, "  timeup: no read in a keep window\n"); g_fail++; }
    printf("timeup: %u reads in a keep window\n", s_timeup_keep);
  }
  if (!only || !strcmp(only, "wriolatch")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned n = 0; n < 8; n++) for (unsigned d = 100; d < 3000; d += 731) test_wriolatch(k_models[e], k_models[c], d, n);
    if (!s_wrio_judged) { fprintf(stderr, "  wriolatch: no latching case judged\n"); g_fail++; }
    printf("wriolatch: %u latching cases judged\n", s_wrio_judged);
  }
  if (!only || !strcmp(only, "irqlock")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (int w = 0; w < 2; w++) for (unsigned n = 0; n < 8; n++) test_irqlock(k_models[e], k_models[c], w, n);
    printf("irqlock: done\n");
  }
  if (!only || !strcmp(only, "oamreset")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (int l = 0; l < 2; l++) test_oamreset(k_models[e], k_models[c], l);
    printf("oamreset: done\n");
  }
  if (!only || !strcmp(only, "short339")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) test_short339(k_models[e], k_models[c]);
    if (!s_short_fields) { fprintf(stderr, "  short339: no field with a short line 240\n"); g_fail++; }
    printf("short339: %u fields with the short line\n", s_short_fields);
  }
  if (!only || !strcmp(only, "interlace")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) { test_interlace(k_models[e], k_models[c], 3780); test_interlace(k_models[e], k_models[c], 7560); }
    printf("interlace: done\n");
  }
  if (!only || !strcmp(only, "ppuwin")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned n = 0; n < 4; n++) for (unsigned d = 400; d < 1600; d += 97) test_ppuwin(k_models[e], k_models[c], d, n);
    if (!s_ppuwin_judged) { fprintf(stderr, "  ppuwin: no case inside a line's window\n"); g_fail++; }
    printf("ppuwin: %u rule-1 cases judged\n", s_ppuwin_judged);
  }
  if (!only || !strcmp(only, "vramblk")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned l = 0; l < 3; l++) test_vramblk(k_models[e], k_models[c], l == 0 ? 0 : l == 1 ? 1 : 100);
    if (!s_vramblk_judged) { fprintf(stderr, "  vramblk: none judged\n"); g_fail++; }
    printf("vramblk: %u cases judged\n", s_vramblk_judged);
  }
  if (!only || !strcmp(only, "field")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) test_field(k_models[e], k_models[c]);
    printf("field: %u reads judged\n", s_field_judged);
  }
  if (g_fail) { printf("core bsnes_exec: %d FAILURES\n", g_fail); return 1; }
  printf("core bsnes_exec: ok\n");
  return 0;
}
