/* superfx_behavior_mesence.inc: the Super FX's MesenCE behavior (spec 6.2i), overriding only what differs from the bsnes variant (inherited by including it last).
 * Source: MesenCE Core/SNES/Coprocessors/GSU/{Gsu.cpp,Gsu.h,GsuRamHandler.h,GsuRomHandler.h} (behavior only; paths below are relative to that directory, lines of
 * nesdev-org/MesenCE 7756516). The device is the non-FX3 GSU (_isFx3 false). Numbers (clock counts) are not here: they come from the shape tables (I1).
 * Not overridden, and why: $3030/$3031 reads (GetFlagsLow/High, GsuTypes.h:20-36, equal bits 1-6, 8-12, 15 to bsnes' 0x9f7e mask: ImmLow/ImmHigh are never set), the
 * register reads while running (Gsu.cpp:492 ends in `_isFx3 && ...`, so a non-FX3 GSU always reads normally), MERGE (Gsu.Instructions.cpp:205-209), VCR $04 (Gsu.cpp:519). */
#define SFX_OVERRIDE_gsu_read 1
#define SFX_OVERRIDE_gsu_write 1
#define SFX_OVERRIDE_io_blocked 1
#define SFX_OVERRIDE_io_reg_write 1
#define SFX_OVERRIDE_io_sfr 1
#define SFX_OVERRIDE_io_scmr 1
#define SFX_OVERRIDE_ram_busy_value 1
#define SFX_OVERRIDE_ram_busy_drops 1
#define SFX_OVERRIDE_wait_ok 1
#define SFX_OVERRIDE_sync_loop 1
#define SFX_OVERRIDE_saveload 1

/* The GSU's own bus (Gsu.cpp:96-100, ReadGsu 283-295, WriteGsu 297-309): ROM in banks $00-$3F (both halves) and $40-$5F, RAM in $70-$71 only (mirrored by the RAM size);
 * every other address reads 0 and ignores a write (no handler). bsnes maps all of $60-$7f to RAM (memory.cpp:20-27).
 * The wait for SCMR.RON / RAN (Gsu.cpp:425-441 WaitForRomAccess / WaitForRamAccess, called before a ROM or RAM access): the GSU does NOT stop inside the access; it sets
 * a halt flag and goes on, so the instruction in progress finishes (the access is made), and the run loop (Gsu.cpp:131) starts no further instruction while a flag is
 * set. The flag clears when the S-CPU writes SCMR with the bit set (Gsu.cpp:609-616). bsnes stalls inside the access in steps of 6 (memory.cpp:3-8). The resource is
 * named by the access class: a program fetch or fill from a bank above $5F (ProgramBank > _maxPrgRomBank, :371-377, 311-319) and every RAM data access need RAN, every
 * other ROM access RON. */
static inline void SFX_V(halt_for)(SuperFx *f, uint32_t a, bool ram_class) {
  if (ram_class || (a & 0xff0000u) > 0x5f0000u) { if (!(f->scmr & 0x08)) f->mes.wait_ram = 1; }
  else if (!(f->scmr & 0x10)) f->mes.wait_rom = 1;
}

static uint8_t SFX_V(gsu_read)(SuperFx *f, uint32_t a) {
  SFX_PROBE_MEM(f, a, 0);
  SFX_V(halt_for)(f, a, false);
  const uint32_t bank = (a >> 16) & 0xffu;
  if (bank <= 0x3f) return f->rom[(((a & 0x3f0000u) >> 1) | (a & 0x7fffu)) & f->rom_mask];   /* both halves of $00-$3F: the upper half maps the 32 KiB pages, the lower half mirrors them */
  if (bank <= 0x5f) return f->rom[a & f->rom_mask];
  if (bank == 0x70 || bank == 0x71) return f->ram[a & f->ram_mask];
  return 0;
}

static void SFX_V(gsu_write)(SuperFx *f, uint32_t a, uint8_t v) {
  SFX_PROBE_MEM(f, a, 1);
  SFX_V(halt_for)(f, a, true);
  const uint32_t bank = (a >> 16) & 0xffu;
  if (bank == 0x70 || bank == 0x71) f->ram[a & f->ram_mask] = v;
}

/* The S-CPU's writes (Gsu.cpp:536-621). While the GSU runs only SFR ($3030) and SCMR ($303A) take a write: everything else, the cache RAM included, is dropped (:539-542);
 * bsnes takes every write. fpga timing adds its own rule on top (the superset). */
SFX_BEH bool SFX_V(io_blocked)(const SuperFx *f, uint16_t a) { return (f->sfr & SFR_G) && a != 0x3030 && a != 0x303a; }

/* A register is written through a latch shared by all 16 (:546-561): a low-byte write only stores the byte in the latch (the register keeps its value); a high-byte write
 * sets the register to (value << 8) | latch, whichever low byte was written last. R14's high byte starts the ROM buffer (:556-559), R15's starts the GSU (:560-563).
 * bsnes writes each byte into its register at once. */
SFX_BEH void SFX_V(io_reg_write)(SuperFx *f, uint16_t a, uint8_t v) {
  if (!(a & 1)) { f->mes.latch = v; return; }
  const unsigned n = (a >> 1) & 15;
  f->r[n].data = (uint16_t)(((unsigned)v << 8) | f->mes.latch);
  if (n == 14) { if (f->fpga) f->r[14].modified = false; else update_rom_buffer(f); }
  else if (a == 0x301f) {
    if (f->fpga) sfx_debit(f, SFX_K_START, SFX_L(f, SFX_K_START, f->clsr ? 2 : 3));   /* fpga timing: SFR.G rises 3 clocks (2 at CLSR=1) after the strobe */
    f->ws_last_task = rv(f, 15);
    f->sfr |= SFR_G;
  }
}

/* $3030 sets only Z, CY, S, OV and G from bits 1-5 (:567-580); bit 6 (the ROM buffer pending flag) and the rest of SFR are untouched; G falling clears CBR and the cache
 * (:576-579). $3031 has no write case: ignored (bsnes stores the byte). */
SFX_BEH void SFX_V(io_sfr)(SuperFx *f, uint16_t a, uint8_t v) {
  if (a != 0x3030) return;
  const bool g = f->sfr & SFR_G;
  f->sfr = (uint16_t)((f->sfr & ~0x3eu) | (v & 0x3eu));
  if (g && !(f->sfr & SFR_G)) { f->cbr = 0; flush_cache(f); }
}

/* SCMR (:598-619): the stored bits as bsnes, and a bit that grants RAN / RON releases the halt flag. */
SFX_BEH void SFX_V(io_scmr)(SuperFx *f, uint8_t v) {
  f->scmr = v & 0x3f;
  if (v & 0x08) f->mes.wait_ram = 0;
  if (v & 0x10) f->mes.wait_rom = 0;
}

/* The S-CPU's view of Game Pak RAM while the GSU runs with RAN (GsuRamHandler.h:20-27, 40-46): a read answers 0 (the handler's "TODO: open bus"), a write is dropped.
 * bsnes: the open bus byte, and the write is applied. */
SFX_BEH uint8_t SFX_V(ram_busy_value)(uint8_t open) { (void)open; return 0; }
SFX_BEH bool SFX_V(ram_busy_drops)(const SuperFx *f) { return (f->sfr & SFR_G) && (f->scmr & 0x08); }

/* The signal wait models bsnes' step edges / fpga's six-clock rule; MesenCE's loop has neither, so the hold is not offered (the S-CPU polls normally). */
SFX_BEH bool SFX_V(wait_ok)(const SuperFx *f) { (void)f; return false; }

/* Run granularity (Gsu.cpp:126-138): `while(!_stopped && CycleCount < target) Exec();` then Step(rest). An instruction is run whole, and starts whenever any credit is
 * left (CycleCount < target; bsnes: yields after every step, fpga: needs 6 clocks); the S-CPU never sees the middle of one. A stopped GSU (SFR.G clear, or a halt flag
 * from the RON/RAN rule) starts nothing and spends the credit in one Step, which drains the ROM buffer / RAM unit (Gsu.h:72-92). No idle quantum of 6. The step-resumable
 * path (SuperFxFlight, audit D4) is the bsnes variant's only. */
SFX_BEH void SFX_V(sync_loop)(SuperFx *f) {
  const bool fpga = f->fpga;
  unsigned guard = 0;
  while (f->clock_credit > 0 && guard++ < kSuperFxLoopGuard) {
    if (!(f->sfr & SFR_G) || f->mes.wait_rom || f->mes.wait_ram) {
      while (f->clock_credit > 0) {
        const unsigned n = f->clock_credit > (int64_t)0x7fffffff ? 0x7fffffffu : (unsigned)f->clock_credit;
        if (fpga) step_clocks_fpga_mes(f, SFX_K_IDLE, n); else step_clocks_bsnes_mes(f, SFX_K_IDLE, n);
      }
      break;
    }
    if (s_sfx_trace > 0) { if (fpga) run_one_traced_fpga_mes(f); else run_one_traced_bsnes_mes(f); }
    else if (f->pc_hook_count) { if (fpga) run_one_fpga_mes(f); else run_one_bsnes_mes(f); }
    else { if (fpga) run_one_plain_fpga_mes(f); else run_one_plain_bsnes_mes(f); }
    if (f->presentation && f->presentation->pending) finish_presentation_replay(f);
    if (f->ws_replay_pending) finish_widescreen_replay(f);
  }
  f->replay_due = 0;
}

/* The latch and the two halt flags are guest-visible (the latch decides what a high-byte write stores; a flag holds the GSU until SCMR is written): saved after the
 * instruction-in-progress block, by this variant only (the bsnes stream is unchanged). A file without that block (RTL < 17) leaves them clear. */
SFX_BEH void SFX_V(saveload)(SuperFx *f, struct SaveLoadInfo *sli, bool present) {
  if (present) sli->func(sli, &f->mes, sizeof f->mes);
  else if (sli->loading) memset(&f->mes, 0, sizeof f->mes);
}

#include "superfx_behavior_bsnes.inc"
