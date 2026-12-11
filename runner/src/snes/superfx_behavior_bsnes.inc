/* superfx_behavior_bsnes.inc: the Super FX's bsnes behavior (spec 6.2i), today's code moved out of superfx.c unchanged. The base variant: a function guarded by
 * SFX_OVERRIDE_<name> is replaced by a variant that defines the macro before including this file (superfx_behavior_mesence.inc does); every other function
 * is inherited from here. SFX_V(name) names the function for the variant being compiled (name_bsnes / name_mesence). The functions are the entries of the
 * SuperFxOps table (superfx.c) except gsu_read and gsu_write, which the core (superfx_core.inc) calls directly and which are therefore compiled per variant.
 * Source of the behavior: bsnes sfc/coprocessor/superfx/{memory,io,bus,timing,superfx}.cpp (behavior only). */

/* ---- the GSU's own bus (core.inc calls these) ---- */
#ifndef SFX_OVERRIDE_gsu_read
static uint8_t SFX_V(gsu_read)(SuperFx *f, uint32_t a) {
  SFX_PROBE_MEM(f, a, 0);
  if ((a & 0xc00000u) == 0) {
    if (!(f->scmr & 0x10)) sfx_gsu_wait(f, 0x10);
    uint32_t p = (((a & 0x3f0000u) >> 1) | (a & 0x7fffu)) & f->rom_mask;
    return f->rom[p];
  }
  if ((a & 0xe00000u) == 0x400000u) {
    if (!(f->scmr & 0x10)) sfx_gsu_wait(f, 0x10);
    return f->rom[a & f->rom_mask];
  }
  if ((a & 0xe00000u) == 0x600000u) {   /* $60-$7f:0000-ffff: all RAM, mirrored by the RAM size (bsnes memory.cpp:20-27) */
    if (!(f->scmr & 0x08)) sfx_gsu_wait(f, 0x08);
    return f->ram[a & f->ram_mask];
  }
  return 0;
}
#endif

#ifndef SFX_OVERRIDE_gsu_write
static void SFX_V(gsu_write)(SuperFx *f, uint32_t a, uint8_t v) {
  SFX_PROBE_MEM(f, a, 1);
  if ((a & 0xe00000u) == 0x600000u) {   /* bsnes memory.cpp:32-41 */
    if (!(f->scmr & 0x08)) sfx_gsu_wait(f, 0x08);
    sfx_ram_journal(f, a & f->ram_mask);
    f->ram[a & f->ram_mask] = v;
  }
}
#endif

/* ---- the S-CPU's writes to the GSU's registers (io_write_state, superfx.c, calls these) ---- */
#ifndef SFX_OVERRIDE_io_blocked
/* A write the GSU does not take. bsnes takes every write; fpga: the registers the core latches only while stopped (EN=0): R0-R15, BRAMR, PBR, CFGR, CLSR
 * (SFR, SCBR, SCMR and the cache RAM take writes at any time). */
SFX_BEH bool SFX_V(io_blocked)(const SuperFx *f, uint16_t a) {
  return a < 0x3100 && f->fpga && (f->sfr & SFR_G) && (a <= 0x301f || a == 0x3033 || a == 0x3034 || a == 0x3037 || a == 0x3039);
}
#endif

#ifndef SFX_OVERRIDE_io_reg_write
/* $3000-$301f: a byte of a register, at once (bsnes io.cpp:61-70); an R14 write starts the ROM buffer; the R15 high byte starts the GSU. */
SFX_BEH void SFX_V(io_reg_write)(SuperFx *f, uint16_t a, uint8_t v) {
  unsigned n = (a >> 1) & 15; uint16_t q = rv(f, n); wr(f, n, (a & 1) ? ((q & 255) | (v << 8)) : ((q & 0xff00) | v));
  /* fpga: a write of R14 by the S-CPU starts no ROM load. */
  if (n == 14) { if (f->fpga) f->r[14].modified = false; else update_rom_buffer(f); }
  if (a == 0x301f) {
    /* fpga: SFR.G rises 3 clocks (2 at CLSR=1) after the strobe. */
    if (f->fpga) sfx_debit(f, SFX_K_START, SFX_L(f, SFX_K_START, f->clsr ? 2 : 3));
    f->ws_last_task = rv(f, 15);
    f->sfr |= SFR_G;
  }
}
#endif

#ifndef SFX_OVERRIDE_io_sfr
/* $3030 / $3031: the low and high byte of SFR as written (bsnes io.cpp:74-86); G falling clears CBR and the cache. */
SFX_BEH void SFX_V(io_sfr)(SuperFx *f, uint16_t a, uint8_t v) {
  if (a == 0x3030) { bool g = f->sfr & SFR_G; f->sfr = (f->sfr & 0xff00) | v; if (g && !(f->sfr & SFR_G)) { f->cbr = 0; flush_cache(f); } }
  else f->sfr = (f->sfr & 0x00ff) | ((uint16_t)v << 8);
}
#endif

#ifndef SFX_OVERRIDE_io_scmr
SFX_BEH void SFX_V(io_scmr)(SuperFx *f, uint8_t v) { f->scmr = v & 0x3f; }
#endif

/* ---- the S-CPU's view of Game Pak RAM while the GSU owns it (superfx_cpu_read_ram / superfx_cpu_write_ram call these) ---- */
#ifndef SFX_OVERRIDE_ram_busy_value
/* the byte the S-CPU reads while SFR.G and SCMR.RAN: the open bus (bsnes bus.cpp:34-37) */
SFX_BEH uint8_t SFX_V(ram_busy_value)(uint8_t open) { return open; }
#endif
#ifndef SFX_OVERRIDE_ram_busy_drops
/* fpga: the GSU's RAM bus belongs to it while it runs with RAN set; the S-CPU's write is dropped (bsnes applies it). */
SFX_BEH bool SFX_V(ram_busy_drops)(const SuperFx *f) { return f->fpga && (f->sfr & SFR_G) && (f->scmr & 0x08); }
#endif

/* ---- the signal wait (chip_wait.h) ---- */
#ifndef SFX_OVERRIDE_wait_ok
/* bsnes: the hold models the step edges and needs both resources owned (the credit is spent whole); fpga: whole instructions. */
SFX_BEH bool SFX_V(wait_ok)(const SuperFx *f) { return f->fpga || (f->scmr & 0x18) == 0x18; }
#endif

/* ---- the instruction loop of one sync call (superfx_sync) ---- */
#ifndef SFX_OVERRIDE_sync_loop
/* The instruction loop of one sync call, with the timing reference a constant: the variant is chosen once per call.
 *
 * Per instruction the loop makes one compare, the credit against its floor (rule 6). Everything else is handled where
 * it changes: a core with PC hooks runs the hooked variant of the step and one without runs the plain one (chosen
 * here, and again after anything that may run host callbacks); a STOP that raises a presentation or widescreen
 * replay sets replay_due, which pushes the compare below the floor so the loop leaves at the clock the replay was
 * raised, runs it, and goes on; the iteration guard of old (2,000,000, only a runaway stop) cannot bind unless the
 * credit exceeds it, since every iteration spends at least one clock, so the counter exists only in the loop for such
 * a credit. */
/* the credit above which the guard could bind: iterations <= credit - 5, as the loop needs 6 to start one */
enum { kSuperFxGuardCredit = kSuperFxLoopGuard + 5 };

SFX_INLINE void SFX_V(sync_loop_guarded)(SuperFx *f, const bool fpga) {
  /* fpga: six clocks is the longest idle quantum and the normal uncached access, an instruction starts with that much credit. bsnes: the GSU
   * thread runs while it is behind the S-CPU (any credit left) and stops at the step that reaches it (sfx_run_bsnes). */
  const int64_t floor_ = fpga ? 6 : 1;
  unsigned guard=0; while(f->clock_credit>=floor_ && guard++<kSuperFxLoopGuard) {
#if SNESRECOMP_SUPERFX_IDLE_NATIVE
    /* A stopped GSU has no observers between idle quanta. Retire buffered
     * accesses and pending replay callbacks through the scalar path first;
     * once empty, only clock credit changes. Count skipped quanta against
     * the same guard and retain the sub-six-clock remainder. */
    if (!f->time && !(f->sfr & SFR_G) && !f->romcl && !f->ramcl && !f->flight.st.active &&
        !(f->presentation && f->presentation->pending) &&
        !f->ws_replay_pending) {
      int64_t quanta = fpga ? f->clock_credit / 6 : (f->clock_credit + 5) / 6;
      unsigned budget = 2000001u - guard;
      if (quanta > budget) quanta = budget;
      f->clock_credit -= quanta * 6;
      guard += (unsigned)quanta - 1u;
      continue;
    }
#endif
    if (!fpga) sfx_run_bsnes(f, true, s_sfx_trace > 0);
    else if (s_sfx_trace > 0) run_one_traced_fpga(f);
    else run_one_fpga(f);
    if (f->presentation && f->presentation->pending)
      finish_presentation_replay(f);
    if (f->ws_replay_pending)
      finish_widescreen_replay(f);
  }
  f->replay_due = 0;
}

SFX_INLINE void SFX_V(sync_loop_fast)(SuperFx *f, const bool fpga, const bool hooked, const bool traced) {
  /* replay_due is 0 or 1: shifted past any credit, it turns the compare false. */
  const int64_t floor_ = fpga ? 6 : 1;
  while (f->clock_credit - ((int64_t)f->replay_due << 62) >= floor_) {
    if (!fpga) sfx_run_bsnes(f, hooked, traced);
    else if (traced) run_one_traced_fpga(f);
    else if (hooked) run_one_fpga(f);
    else run_one_plain_fpga(f);
  }
}

SFX_INLINE void SFX_V(sync_loop_t)(SuperFx *f, const bool fpga) {
#if SNESRECOMP_SUPERFX_IDLE_NATIVE
  SFX_V(sync_loop_guarded)(f, fpga);
#else
  for (;;) {
    if (f->clock_credit > kSuperFxGuardCredit) { SFX_V(sync_loop_guarded)(f, fpga); return; }
    if (s_sfx_trace > 0) SFX_V(sync_loop_fast)(f, fpga, true, true);
    else if (f->pc_hook_count) SFX_V(sync_loop_fast)(f, fpga, true, false);
    else SFX_V(sync_loop_fast)(f, fpga, false, false);
    if (!f->replay_due) return;      /* the credit ran out */
    run_due_replays(f);              /* host callbacks may have changed the hooks or the credit: choose again */
  }
#endif
}

SFX_BEH void SFX_V(sync_loop)(SuperFx *f) {
  if (f->fpga) SFX_V(sync_loop_t)(f, true); else SFX_V(sync_loop_t)(f, false);
}
#endif

/* ---- the state the variant keeps beyond the common stream (RTL v17+: after the instruction in progress) ---- */
#ifndef SFX_OVERRIDE_saveload
SFX_BEH void SFX_V(saveload)(SuperFx *f, struct SaveLoadInfo *sli, bool present) { (void)f; (void)sli; (void)present; }
#endif
