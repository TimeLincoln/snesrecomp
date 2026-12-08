/* Beam-aligned frame driver. See beam_frame_driver.h.
 *
 * Brought up on Doom (SuperFX 2), whose frame is a raster IRQ chain: a split
 * at line 23 ends the top forced-blank border, one at line 199 starts the
 * bottom one and DMAs the GSU's frame to VRAM through vblank, and each GSU
 * STOP raises an IRQ that starts the next GSU task. Measured against Mesen2
 * (tools/mesen_scene, irq_log=1): 2-4 IRQs per field at those lines. Each
 * rule below is a way the scaffold's earlier driver broke that chain. */
#include "beam_frame_driver.h"
#include "snes/cpu_log.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "common_cpu_infra.h"
#include "common_rtl.h"
#include "cpu_state.h"
#include "snes/cart.h"
#include "snes/cx4.h"
#include "snes/dma.h"
#include "snes/interp_bridge.h"
#include "snes/last_cycle.h"
#include "snes/ppu.h"
#include "snes/sa1.h"
#include "snes/snes.h"
#include "snes/superfx.h"

extern CpuState g_cpu;
extern Ppu *g_ppu;

/* One NTSC scanline: 1364 master clocks, except the short line 240
 * (snes_line_clocks). */
#define BFD_MASTER_CYCLES_PER_LINE 1364u
#define BFD_VBLANK_LINE 225u
/* With SETINI overscan latched at line 225 the field's vblank starts at line
 * 240 instead; its host frame is extended by those 15 lines
 * (extend_for_overscan). */
#define BFD_OVERSCAN_EXTRA_CLOCKS (15u * 1364u)

/* The 65816's reset sequence: the first instruction starts at master clock
 * 186 while the beam starts at 0 (MesenCE, from power-on). SNESRECOMP_RESET_CLOCK;
 * default: on with the master-clock APU timeline (RtlApuUseMasterClock). */
#define BFD_RESET_CLOCKS 186u
/* The event timeline (event_timeline.h): recorded where each event is decided; absent in test builds that do not link it. */
#include "event_timeline.h"
void snes_event_log(uint64_t master, SnesEventKind kind, uint64_t a, uint64_t b) __attribute__((weak));
int snes_event_timeline_on(void) __attribute__((weak));
#define EVLOG(m, k, a, b) do { if (snes_event_log && snes_event_timeline_on()) snes_event_log((m), (k), (a), (b)); } while (0)

static bool reset_clock_rule(void) {
  static int env = -2;
  if (env == -2) {
    const char *e = getenv("SNESRECOMP_RESET_CLOCK");
    env = e ? e[0] != '0' : -1;
  }
  return env >= 0 ? env : rtl_apu_master_clock();
}

/* Bounds the run/park loop: a field holds 262 one-line park steps plus the
 * slices and interrupts between them. Only a pathological guest reaches it. */
#define BFD_MAX_SLICES_PER_FIELD 1024

/* 0 until the first frame has booted from the reset vector. */
static uint32_t s_resume_pc;

/* The CPU executed WAI and is halted until an interrupt line asserts. */
static bool s_wai_halted;

static uint32_t read_vector(uint32_t addr) {
  /* Through the guest bus, so a mapper or coprocessor window resolves the
   * vector the way the CPU sees it. */
  uint32_t lo = snes_read(g_snes, addr);
  uint32_t hi = snes_read(g_snes, addr + 1u);
  return (hi << 8) | lo;
}

static uint32_t reset_vector(void) { return read_vector(0x00FFFCu); }
static uint32_t nmi_vector(void) { return read_vector(cpu_interrupt_vector_address(&g_cpu, 1)); }
static uint32_t irq_vector(void) { return read_vector(cpu_interrupt_vector_address(&g_cpu, 0)); }

static void update_resume_pc(void) {
  uint32_t resume = interp_bridge_lle_resume_pc();
  if (resume)
    s_resume_pc = resume;
}

/* A cartridge coprocessor holding the CPU IRQ line. The bridge yields to this
 * scheduler the moment one is pending with I clear, so the CPU half has to
 * deliver it -- Doom chains its GSU tasks off exactly this interrupt. */
static bool cart_irq_pending(void) {
  const Cart *cart = g_snes->cart;
  if (!cart)
    return false;
  /* SuperFX / Cx4: run to the recorded clock if they could assert; the SA-1's line. The chip's announced line entries due at this
   * boundary are consumed here (the two-way queue); the polled answer decides unless SNESRECOMP_TWO_WAY=2. */
  const int polled = cart_coproc_irq_pending((Cart *)cart) || (cart->sa1 && sa1_cpu_irq_pending(cart->sa1));
  return cart_link_decide((Cart *)cart, g_cpu.master_cycles, polled) != 0;
}

static bool irq_line_asserted(void) {
  return g_snes->inIrq || cart_irq_pending();
}

/* The IRQ is taken at this boundary: the line is asserted and the last
 * instruction's poll saw I clear (after CLI one instruction later, after SEI
 * still; interp_bridge_irq_poll_i). */
static bool irq_wanted(void) {
  return !interp_bridge_irq_poll_i(&g_cpu) && irq_line_asserted();
}

/* Master clocks the CPU has spent that the beam has not walked yet: the walk
 * stops one clock past an IRQ latch and owes the rest. */
static uint64_t beam_debt(void) {
  return g_cpu.master_cycles > g_snes->beamMasterLast
             ? g_cpu.master_cycles - g_snes->beamMasterLast
             : 0;
}

/* The master clock at which the beam walk latches the next H/V match, 0 when
 * none is ahead: +1 because the walk stops one clock past the match, the
 * park step's rule below. The interpreter sees the latch at the first
 * boundary at or after this clock; region-paced compiled code yields there
 * too (interp_bridge_set_irq_deadline). A beam synced to the match clock
 * itself has not latched it yet, so that match is still ahead, one clock
 * away. Polled at every compiled boundary: O(1). */
static uint64_t next_irq_latch(void) {
  if (snes_irq_match_at_beam(g_snes)) return g_snes->beamMasterLast + 1u;
  uint32_t to_irq = snes_master_clocks_until_irq(g_snes);
  return to_irq ? g_snes->beamMasterLast + to_irq + 1u : 0;
}

static uint32_t s_last_pc;

/* Parked time: the beam, APU and coprocessors advance; the CPU does not. */
static void advance_parked(uint64_t until) {
  s_last_pc = 0; /* no instruction ran: nothing to finish before an interrupt */
  cpu_clock_set(&g_cpu, until);
  snes_refresh_exempt();
  snes_sync_master_clock_parked(g_snes, g_cpu.master_cycles);
  cart_sync_coprocessors(g_snes->cart, g_cpu.master_cycles);
}

/* ── WAI wake clock ──────────────────────────────────────────────────────────
 * The 65816 idles in whole 6-clock cycles after WAI's opcode fetch and tests
 * the interrupt transition at the start of each one. A line that rises inside
 * idle cycle k is therefore seen by the start of cycle k+1, which still
 * completes; one more idle cycle follows the loop, and then the next
 * instruction or the interrupt sequence begins. WAI itself is the fetch plus
 * two idle cycles, so with the line already up it ends at BFD_WAI_TAIL_CLOCKS
 * after the fetch, which is what the CPU clock holds when it halts here.
 *
 * Waking at the rise clock itself (or one clock past it, as the IRQ park step
 * does) loses the 0..5 clocks to the end of the idle cycle and the 12 of the
 * two cycles after it: every interrupt out of WAI entered early by that much,
 * by a different amount for every phase of the rise against the cycle grid. */
#define BFD_WAI_IDLE_CLOCKS 6u
#define BFD_WAI_TAIL_CLOCKS (2u * BFD_WAI_IDLE_CLOCKS)

/* Master clock the CPU halted at (WAI complete), 0 when not known (a state
 * loaded while halted): such a wake is not quantized. */
static uint64_t s_wai_done;
/* Clock the IRQ comparator matched while parked in WAI, 0 when none. */
static uint64_t s_wai_rise;

/* The SA-1 is told where the S-CPU waits (one note when the wait starts, one at its wake): it idles in
 * 6-clock cycles on the address of its last cycle from the end of WAI's own cycles. */
static void wai_note_idle(uint64_t at, bool begin) {
  if (!g_snes || !g_snes->cart || !g_snes->cart->noteCpuCycle) return;
  cpu_log_append(g_snes->cart, at, begin ? BFD_WAI_IDLE_CLOCKS : 0, 0,
                             begin ? SA1_CPU_CYCLE_IDLE : SA1_CPU_CYCLE_IDLE_END);
}

/* The halt ends with the CPU at clock `at`. */
static void wai_unhalt(uint64_t at) {
  if (s_wai_halted && s_wai_done) wai_note_idle(at, false);
  s_wai_halted = false;
}

static void wai_halt(void) {
  s_wai_halted = true;
  EVLOG(g_cpu.master_cycles, SNES_EV_WAI_HALT, 0, 0);
  wai_note_idle(g_cpu.master_cycles, true);
  s_wai_done = g_cpu.master_cycles;
  s_wai_rise = 0;
}

/* DRAM refresh inside a halted WAI: the refresh point stretches the idle
 * cycle it falls in by the 40-clock stall, so every later cycle of the grid
 * moves by 40 (4 clocks against the 6-clock cycle). */
static bool wai_refresh_in(uint64_t b, uint64_t e) {
  return snes_refresh_at_beam() && snes_next_refresh(g_snes, b) <= e;
}

/* One idle cycle from the boundary `b`: where it ends. */
static uint64_t wai_idle_cycle(uint64_t b) {
  const uint64_t e = b + BFD_WAI_IDLE_CLOCKS;
  return wai_refresh_in(b, e) ? e + 40u : e;
}

/* The end of the first idle cycle from the boundary `b` that ends at or after
 * `at`, stepping from refresh point to refresh point. */
static uint64_t wai_idle_until(uint64_t b, uint64_t at) {
  while (b < at) {
    const uint64_t p = snes_refresh_at_beam() ? snes_next_refresh(g_snes, b) : UINT64_MAX;
    const uint64_t to = p < at ? p : at;
    b += ((to - b + BFD_WAI_IDLE_CLOCKS - 1u) / BFD_WAI_IDLE_CLOCKS) * BFD_WAI_IDLE_CLOCKS;
    if (p <= b) b += 40u;
  }
  return b;
}

/* The clock a halted CPU resumes at for a line that rose at `rise` (0: up
 * before the WAI ran): the cycle that sees it and one more. */
static uint64_t wai_resume_clock(uint64_t done, uint64_t rise) {
  const uint64_t start = done - BFD_WAI_TAIL_CLOCKS; /* end of the fetch */
  const uint64_t seen = rise > start ? wai_idle_until(start, rise) : start;
  return wai_idle_cycle(wai_idle_cycle(seen));
}

/* End the halt for a line that rose at `rise`, moving the CPU clock on to
 * where hardware resumes; the beam and coprocessors run on with it. */
static void wai_wake(uint64_t rise) {
  if (!s_wai_done) { s_wai_halted = false; return; }
  const uint64_t at = wai_resume_clock(s_wai_done, rise);
  EVLOG(at, SNES_EV_WAI_WAKE, rise, 0);
  wai_unhalt(at > g_cpu.master_cycles ? at : g_cpu.master_cycles);
  if (at > g_cpu.master_cycles) advance_parked(at);
}

/* The rise clock of the line that just asserted under a halted CPU. */
static uint64_t wai_irq_rise(void) {
  if (s_wai_rise) return s_wai_rise;
  /* No park step ran: it was up already. Otherwise a coprocessor line seen at
   * the park stop. */
  return g_cpu.master_cycles > s_wai_done ? g_cpu.master_cycles : 0;
}

/* Clocks from a comparator match to the CPU's interrupt logic seeing the line:
 * where the beam models bsnes's late compare and 4-clock poll (snes.h), that
 * delay; the line is seen at the match otherwise. */
#ifdef SNES_IRQ_SEEN_DELAY
#define BFD_WAI_IRQ_SEEN_CLOCKS SNES_IRQ_SEEN_DELAY
#else
#define BFD_WAI_IRQ_SEEN_CLOCKS 0u
#endif

/* A park step from `from` to `next` passes the comparator match `to_match`
 * clocks ahead of `from` (0: none); the CPU sees the line that much later. */
static void wai_note_rise(uint32_t to_match, uint64_t from, uint64_t next) {
  if (s_wai_halted && to_match && from + to_match < next)
    s_wai_rise = from + to_match + BFD_WAI_IRQ_SEEN_CLOCKS;
}

static void run_interrupt(uint32_t vector, uint64_t deadline) {
  /* The beam keeps running through the handler, as on hardware. A held beam
   * cannot satisfy a handler that polls it -- Doom's reads OPVCT to choose its
   * split, then waits for H-blank -- and the handler spins to the step cap.
   * The bridge yields at the instruction that latched the IRQ, so the handler
   * already starts where the real CPU would take it. */
  interp_bridge_irq_poll_reset();
  cpu_push_interrupt_frame_at(&g_cpu, s_resume_pc);
  interp_bridge_set_master_deadline(deadline);
  (void)interp_bridge_run_interrupt(&g_cpu, vector);
  /* A deadline left armed stays true for every AOT block prologue afterwards
   * and turns each compiled body into an immediate yield. */
  interp_bridge_set_master_deadline(0);
  update_resume_pc();
}

/* ── MesenCE's interrupt and field rules (beam_frame_driver.h) ───────────── */

bool snes_beam_frame_driver_exact(void) {
  static int env = -2;
  if (env == -2) {
    const char *e = getenv("SNESRECOMP_BEAM_EXACT");
    env = e ? e[0] != '0' : -1;
  }
  return env >= 0 ? env : rtl_apu_master_clock();
}

static const SnesBeamFrameHooks *s_hooks;
void snes_beam_frame_driver_set_hooks(const SnesBeamFrameHooks *hooks) { s_hooks = hooks; }

/* The interrupt sequence (cpu_interrupt_entry_clocks): a read at the resume
 * PC, one internal cycle, PB (native mode only), PCH, PCL and P pushed and the
 * vector read, each access priced by its region. Native mode from slow ROM or
 * WRAM with the stack in WRAM: 62 clocks; from FastROM: 60. */

/* The NMI line rises at H=6 of line 225 and the CPU sees it at the start of
 * its next cycle: the NMI follows the first instruction with a cycle starting
 * there or later. The CPU half runs on to H=12 (a 6-clock last cycle starting
 * at 6), and one instruction more when the last one's last cycle started
 * before 6. */
#define BFD_NMI_LINE_CLOCKS 6u
#define BFD_NMI_SEEN_CLOCKS 12u
/* Single-instruction slices while a late NMI enable is possible: a vblank
 * holds ~37 lines of them. */
#define BFD_MAX_LATE_NMI_STEPS 200000

static uint64_t s_deadline, s_hard_deadline;
static void set_slice_deadline(uint64_t clock, uint64_t hard) {
  s_deadline = clock;
  s_hard_deadline = hard;
  interp_bridge_set_master_deadline(clock);
}
void snes_beam_frame_driver_deadlines(uint64_t *deadline, uint64_t *hard) {
  if (deadline) *deadline = s_deadline;
  if (hard) *hard = s_hard_deadline;
}

/* Late NMI watch (rule 4/6). While NMI is off and RDNMI is set, an NMI enable ($4200 bit 7) is taken after the next instruction.
 * The slice used to be one instruction long for this, a hard stop at every edge. It is now an ordinary refresh slice, armed:
 * the $4200 write is the event (g_snes_nmi_enable_hook) and pulls the stop to now, so the running tier ends the slice at the
 * instruction edge after the writing instruction, exactly where the one-instruction slice ended. Armed only for a slice the
 * field loop runs itself (not inside an interrupt handler: the hook is disarmed while one runs). */
static bool s_nmi_armed, s_nmi_hit;
static void nmi_enable_event(void) {
  if (!s_nmi_armed || s_nmi_hit) return;
  s_nmi_hit = true;
  const uint64_t now = g_cpu.master_cycles ? g_cpu.master_cycles : 1u;
  s_deadline = s_hard_deadline = now;
  interp_bridge_set_master_deadline(now);
}
static void nmi_watch_arm(bool on) {
  s_nmi_armed = on;
  s_nmi_hit = false;
  g_snes_nmi_enable_hook = on ? nmi_enable_event : NULL;
}

/* The instructions a slice starts: the last one decides the field's NMI. */
static void (*s_prev_pc_hook)(uint32_t pc24, int m_flag, int x_flag);
static uint64_t s_last_dma; /* g_snes_dma_charged as the last instruction started */
uint32_t snes_beam_frame_driver_last_pc(void) { return s_last_pc; }
static void record_pc(uint32_t pc24, int m_flag, int x_flag) {
  if (s_prev_pc_hook) s_prev_pc_hook(pc24, m_flag, x_flag);
  s_last_pc = pc24;
  s_last_dma = g_snes_dma_charged;
}

/* Refresh stops taken inside compiled code (SNESRECOMP_REFRESH_STOP_INPLACE, default on, =0 turns it off): what the field loop does
 * between two slices that only a DRAM refresh point ended, done in place, so compiled code is not unwound for it.
 * The bridge asks (interp_bridge_set_refresh_inplace_hook) when its deadline is reached; this answers true with the
 * next deadline only when the field loop would have done nothing but run the next slice:
 *   - the slice is a refresh slice (deadline before its hard stop: single-instruction and handler slices are not);
 *   - no host slice-end hook (its time-back answer decides what happens next) and no halted WAI;
 *   - after the stall is charged and the beam walked to the clock, no interrupt is due and no beam debt remains.
 * The slice's own stall charge and beam sync are exactly the two calls run_slice_at makes after a slice. What stays
 * different from an unwind: the SLICE/SLICE_END event lines are not written for the in-place stops (REFRESH_STOP is). */
static uint64_t s_slice_cpu_end;
static int refresh_inplace_enabled(void) {
  static int on = -1;
  if (on < 0) { const char *e = getenv("SNESRECOMP_REFRESH_STOP_INPLACE"); on = !(e && e[0] == '0'); }
  return on;
}
static uint64_t next_refresh_stop(uint64_t now);
static int edge_irq_enabled(void);
static int edge_irq_inplace(uint32_t edge_pc24, uint64_t *next_deadline, uint32_t *redirect_pc24);
static bool irq_seen_by_last_instruction(void);
static bool refresh_stop_inplace(uint64_t *next_deadline) {
  if (s_wai_halted || !s_deadline || s_deadline >= s_hard_deadline || (s_hooks && s_hooks->slice_end)) return false;
  if (g_cpu.master_cycles >= s_hard_deadline) return false;
  snes_refresh_charge();
  snes_sync_master_clock(g_snes, g_cpu.master_cycles);
  if (g_cpu.master_cycles >= s_hard_deadline || irq_wanted() || beam_debt()) return false;
  uint64_t d = next_refresh_stop(g_cpu.master_cycles);
  if (s_slice_cpu_end && d > s_slice_cpu_end) d = s_slice_cpu_end;
  if (d <= g_cpu.master_cycles) return false;
  s_deadline = d;
  if (d >= s_hard_deadline) s_hard_deadline = d;   /* the next stop is the field end's: hard, as run_frame_exact makes it */
  *next_deadline = d;
  return true;
}

/* Side-effect-free: would the next soft-deadline stop be handled in place by refresh_stop_inplace? Then a skipped run of
 * instructions may cross it (the stalls inside it are charged as the spinning path charges them, and the stale deadline is
 * handled by the next watchdog call): *soft is the deadline the bridge holds, *limit the first clock that is not a refresh
 * stop (the hard deadline or the field's CPU end). False when the stop would unwind or is not a refresh stop. */
bool snes_beam_frame_driver_refresh_crossable(uint64_t *soft, uint64_t *limit) {
  if (!refresh_inplace_enabled() || s_wai_halted || !s_deadline || s_deadline >= s_hard_deadline ||
      (s_hooks && s_hooks->slice_end))
    return false;
  if (g_cpu.master_cycles >= s_hard_deadline || irq_wanted() || beam_debt()) return false;
  uint64_t l = s_hard_deadline;
  if (s_slice_cpu_end && s_slice_cpu_end > g_cpu.master_cycles && s_slice_cpu_end < l) l = s_slice_cpu_end;
  *soft = s_deadline;
  *limit = l;
  return true;
}

/* One CPU slice to `deadline`; `hard` is the first stop that is not a DRAM
 * refresh. True when the host's slice_end hook took its time back. */
static bool run_slice_at(uint32_t entry, uint64_t deadline, uint64_t hard) {
  s_prev_pc_hook = g_interp_bridge_pc_hook;
  g_interp_bridge_pc_hook = record_pc;
  s_last_pc = 0;
  EVLOG(g_cpu.master_cycles, SNES_EV_SLICE, deadline, hard);
  set_slice_deadline(deadline, hard);
  interp_bridge_set_irq_deadline(next_irq_latch);
  interp_bridge_set_refresh_inplace_hook(refresh_inplace_enabled() ? refresh_stop_inplace : NULL);
  interp_bridge_set_edge_irq_hook(edge_irq_enabled() ? edge_irq_inplace : NULL);
  (void)interp_bridge_run_until_quiescent(&g_cpu, entry);
  interp_bridge_set_refresh_inplace_hook(NULL);
  interp_bridge_set_edge_irq_hook(NULL);
  interp_bridge_set_irq_deadline(NULL);
  set_slice_deadline(0, 0);
  g_interp_bridge_pc_hook = s_prev_pc_hook;
  snes_refresh_charge();
  const bool taken_back = s_hooks && s_hooks->slice_end && s_hooks->slice_end();
  EVLOG(g_cpu.master_cycles, SNES_EV_SLICE_END, entry, taken_back);
  update_resume_pc();
  if (interp_bridge_lle_took_wai())
    wai_halt();
  /* The beam where the CPU is: RDNMI and $4212 for the next decision. */
  snes_sync_master_clock(g_snes, g_cpu.master_cycles);
  return taken_back;
}

static bool run_slice(uint64_t deadline, uint64_t hard) {
  return run_slice_at(s_resume_pc, deadline, hard);
}

static uint64_t next_refresh_stop(uint64_t now) {
  const uint64_t stop = snes_refresh_at_beam() ? snes_next_refresh(g_snes, now) + 1u : UINT64_MAX;
  if (stop != UINT64_MAX) EVLOG(stop - 1u, SNES_EV_REFRESH_STOP, 40, now);
  return stop;
}

/* SNESRECOMP_NMI_LOG=FILE: one line per NMI entry, "N g<game frame being played> pc=<resume PC> m=<master clock at the
 * handler's first instruction>", for tools/tas/nmicheck.sh (compared with BizHawk's exec hook on the NMI vector). */
extern uint32_t HeadlessCapture_GameFramesDone(void) __attribute__((weak));
static void log_nmi_entry(uint32_t resume_pc, uint64_t master) {
  static FILE *f;
  static int init;
  if (!init) {
    const char *p = getenv("SNESRECOMP_NMI_LOG");
    init = 1;
    if (p && p[0]) f = fopen(p, "w");
  }
  if (!f) return;
  fprintf(f, "N g%u pc=%04X m=%llu\n", HeadlessCapture_GameFramesDone ? HeadlessCapture_GameFramesDone() + 1u : 0u,
          (unsigned)(resume_pc & 0xFFFFu), (unsigned long long)master);
  fflush(f);
}

/* The interrupt sequence's bus cycles for the cartridge's cycle log (the SA-1 sees the S-CPU's bus): the read at the resume
 * PC (the opcode that is not executed; it repeats the fetch the interrupted instruction predicted), one internal cycle, the
 * pushes and the two vector bytes, each as long as cpu_interrupt_entry_clocks prices it. `clocks` is that price plus what
 * the interrupted instruction's last cycle took beyond its 6; the sum of the lengths is `clocks`. Taken before the frame is
 * pushed (S is the interrupted stream's). Returns the number of cycles. */
static unsigned interrupt_sequence_cycles(uint32_t pc24, uint32_t vector_address, uint32_t clocks, uint32_t *adr, uint32_t *len) {
  if (!g_snes || !g_snes->cart || !g_snes->cart->noteCpuCycle) return 0;
  unsigned n = 0;
  adr[n] = pc24 & 0xFFFFFFu; len[n++] = cpu_region_speed(pc24 & 0xFFFFFFu);
  adr[n] = pc24 & 0xFFFFFFu; len[n++] = 6u;   /* internal: the bus keeps the read's address */
  uint16_t s = g_cpu.S;
  for (unsigned k = g_cpu.emulation ? 3u : 4u; k; k--) {
    adr[n] = s; len[n++] = cpu_region_speed(s);
    s = g_cpu.emulation ? (uint16_t)(0x0100u | (uint8_t)(s - 1u)) : (uint16_t)(s - 1u);
  }
  adr[n] = vector_address & 0xFFFFFFu; len[n++] = cpu_region_speed(vector_address & 0xFFFFFFu);
  const uint32_t hi = (vector_address & 0xFF0000u) | (uint16_t)(vector_address + 1u);
  adr[n] = hi; len[n++] = cpu_region_speed(hi);
  uint32_t sum = 0;
  for (unsigned i = 0; i < n; i++) sum += len[i];
  if (clocks > sum) len[0] += clocks - sum;   /* the interrupted instruction's last cycle read the opcode: its speed */
  return n;
}
/* Log them from `start`; a refresh the charge added (the clock is past the cycles' end) goes after the cycle the point
 * fell in, as the interpreter's bridge places one, and the later cycles lie after it. */
static void interrupt_log_sequence(uint64_t start, uint64_t refresh_mark, unsigned n, const uint32_t *adr, const uint32_t *len) {
  if (!n) return;
  uint32_t sum = 0;
  for (unsigned i = 0; i < n; i++) sum += len[i];
  const uint64_t extra = g_cpu.master_cycles - (start + sum);
  uint64_t point = UINT64_MAX;
  if (extra && snes_refresh_at_beam()) point = snes_next_refresh(g_snes, refresh_mark);
  uint64_t t = start;
  bool placed = !extra;
  /* The first cycle repeats the fetch the interrupted instruction predicted. A halt (HDMA, a general DMA) between that fetch
   * and the interrupt put it before the halt in the log and the clock charges it after: the cycle is that entry, confirmed
   * where it is, and the sequence goes on from the clock. */
  const Cart *const cart = g_snes->cart;
  uint64_t first = start;
  if (cart->logPred && cart->logPredStart < start && cart->logPredLength == len[0] && cart->logPredAddress == (adr[0] & 0xFFFFFFu) &&
      cart->logEnd == start + len[0])
    first = cart->logPredStart;
  for (unsigned i = 0; i < n; i++) {
    cpu_log_append(g_snes->cart, i ? t : first, len[i], adr[i], SA1_CPU_CYCLE_BUS);
    t += len[i];
    if (!placed && (point <= t || i + 1 == n)) {
      cpu_log_append(g_snes->cart, t, extra > 0xffffffffu ? 0xffffffffu : (uint32_t)extra, adr[i], SA1_CPU_CYCLE_REFRESH);
      t += extra;
      placed = true;
    }
  }
}

/* The interrupt sequence up to the handler's first instruction, from the instruction the CPU stopped before
 * (s_resume_pc): the same cycle charges, frame push and event lines for the field loop's entry and for an entry at an
 * edge inside compiled code (edge_irq_inplace). Returns the vector. */
static uint32_t interrupt_enter(bool nmi) {
  if (s_hooks && s_hooks->interrupt_entry) s_hooks->interrupt_entry(nmi);
  const uint32_t vector_address = cpu_interrupt_vector_address(&g_cpu, nmi);
  const uint32_t vector = read_vector(vector_address);
  const unsigned cycles = cpu_interrupt_entry_cycles(&g_cpu);
  uint32_t clocks = cpu_interrupt_entry_clocks(&g_cpu, s_resume_pc, vector_address);
  /* The interrupted instruction's last (internal) cycle read the next opcode instead: its region's speed, not 6. */
  if (s_last_pc && snes_idle_cycle_reads_for_interrupt(s_last_pc)) {
    const uint32_t read = cpu_region_speed(s_resume_pc);
    if (read > 6u) clocks += read - 6u;
  }
  interp_bridge_irq_poll_reset();
  const uint64_t seq_start = g_cpu.master_cycles;
  const uint64_t refresh_mark = seq_start - 1u;
  uint32_t seq_adr[8], seq_len[8];
  const unsigned seq_n = interrupt_sequence_cycles(s_resume_pc, vector_address, clocks, seq_adr, seq_len);
  cpu_push_interrupt_frame_at(&g_cpu, s_resume_pc);
  g_cpu.cycles += cycles;
  cpu_clock_charge(&g_cpu, clocks);
  snes_refresh_charge(); /* a refresh point inside the sequence stalls it */
  interrupt_log_sequence(seq_start, refresh_mark, seq_n, seq_adr, seq_len);
  if (nmi) log_nmi_entry(s_resume_pc, g_cpu.master_cycles);
  EVLOG(g_cpu.master_cycles, nmi ? SNES_EV_NMI_ENTRY : SNES_EV_IRQ_ENTRY, s_resume_pc, vector);
  if (nmi && s_hooks && s_hooks->nmi_taken) s_hooks->nmi_taken();
  return vector;
}

static void take_interrupt(uint64_t frame_end, bool nmi) {
  const uint32_t vector = interrupt_enter(nmi);
  if (nmi) {
    /* The NMI handler is an ordinary slice from its vector: it stops at the
     * next refresh point like every other one and goes on in the field's
     * slices, rather than running whole to its RTI with its refresh charged
     * afterwards. */
    const uint64_t refresh = next_refresh_stop(g_cpu.master_cycles);
    const uint64_t stop = refresh < frame_end ? refresh : frame_end;
    /* RTI may continue into the main-line code in this same slice. It needs
     * the same mutable IRQ deadline and last-instruction observer as a slice
     * entered at the saved cursor. */
    (void)run_slice_at(vector, stop, stop);
    return;
  } else {
    set_slice_deadline(frame_end, frame_end);
    (void)interp_bridge_run_interrupt(&g_cpu, vector);
  }
  set_slice_deadline(0, 0);
  snes_refresh_charge();
  update_resume_pc();
}

/* An H/V (or coprocessor) IRQ taken at an instruction edge inside compiled code (SNESRECOMP_EDGE_IRQ, default on, =0 turns it off;
 * interp_bridge.h EDGE_IRQ_*). It does what the field loop does between the slice that stopped at the IRQ latch and the
 * next slice, with the same functions: sync the beam to the clock, the approach rule (finish_irq_approach: the
 * instruction before the IRQ must have its last cycle after the line is seen, else one more instruction runs, here:
 * EDGE_IRQ_WAIT), the entry (interrupt_enter) and the handler run to its RTI (take_interrupt's IRQ branch, nested in the
 * compiled frame). Taken only from a refresh slice (a slice with a hard stop beyond its deadline), with no host
 * slice-end hook and no halted WAI, as the in-place refresh stop (refresh_stop_inplace). NMI is not taken here: it is
 * decided at the field end, a hard slice stop where the host's frame hooks run (take_nmi). */
static uint64_t s_slice_frame_end;
static int edge_irq_enabled(void) {
  static int on = -1;
  if (on < 0) { const char *e = getenv("SNESRECOMP_EDGE_IRQ"); on = !(e && e[0] == '0'); }
  return on;
}
static int edge_irq_inplace(uint32_t edge_pc24, uint64_t *next_deadline, uint32_t *redirect_pc24) {
  if (s_wai_halted || !s_deadline || s_deadline >= s_hard_deadline || (s_hooks && s_hooks->slice_end))
    return EDGE_IRQ_UNWIND;
  if (g_cpu.master_cycles >= s_hard_deadline) return EDGE_IRQ_UNWIND;
  snes_refresh_charge();
  snes_sync_master_clock(g_snes, g_cpu.master_cycles);
  if (g_cpu.master_cycles >= s_hard_deadline || !irq_wanted() || beam_debt()) return EDGE_IRQ_UNWIND;
  s_resume_pc = edge_pc24;
  if (!irq_seen_by_last_instruction()) return EDGE_IRQ_WAIT;
  const uint16_t s0 = g_cpu.S;
  const uint8_t m0 = g_cpu.m_flag, x0 = g_cpu.x_flag, e0 = g_cpu.emulation;
  const uint64_t hard = s_hard_deadline;
  const uint32_t vector = interrupt_enter(false);
  const bool was_armed = s_nmi_armed;   /* a handler run is not watched (take_interrupt's runs are not either) */
  if (was_armed) nmi_watch_arm(false);
  set_slice_deadline(s_slice_frame_end, s_slice_frame_end);
  (void)interp_bridge_run_interrupt_nested(&g_cpu, vector);
  if (was_armed) nmi_watch_arm(true);
  snes_refresh_charge();
  /* The handler ran inside a running frame: the owner's stop PC (update_resume_pc) is that frame's entry, not the
   * handler's return address. The RTI says where the handler returned to. */
  s_resume_pc = interp_bridge_last_rti_pc24();
  /* The field loop runs no further slice once the clock is at the end of the CPU half (its `while` ends): the owner
   * yields at this edge instead of running the instruction there, which would end the field one instruction later
   * than the unwind does (the field-end clock feeds the APU guest clock, RtlApuFrameClock). Yielding to the handler's
   * return address is the same unwind as for a handler that returned elsewhere. */
  const bool field_over = s_slice_cpu_end && g_cpu.master_cycles >= s_slice_cpu_end;
  const bool normal = s_resume_pc == edge_pc24 && g_cpu.S == s0 && g_cpu.m_flag == m0 && g_cpu.x_flag == x0 &&
                      g_cpu.emulation == e0 && !field_over;
  /* Back in the refresh slice: its next stop, as run_frame_exact would set it. */
  uint64_t d = next_refresh_stop(g_cpu.master_cycles);
  if (s_slice_cpu_end && d > s_slice_cpu_end) d = s_slice_cpu_end;
  s_hard_deadline = hard;
  if (d >= hard) s_hard_deadline = d;
  s_deadline = d;
  interp_bridge_set_master_deadline(d);
  *next_deadline = d;
  if (normal) return EDGE_IRQ_TAKEN;
  *redirect_pc24 = s_resume_pc;
  return EDGE_IRQ_DIVERTED;
}

static void take_nmi(uint64_t frame_end) {
  g_snes->inNmi = true;
  wai_unhalt(g_cpu.master_cycles);
  take_interrupt(frame_end, true);
  g_snes->inNmi = false;
}

/* After the slice that reached V=225 H=12: one instruction more when the last
 * one's last cycle started before H=6. A DMA that instruction started ($420B)
 * runs in the next instruction's first cycle on hardware: its clocks, charged
 * to the write here, are not a cycle of this instruction. */
static void finish_nmi_approach(uint64_t frame_end) {
  if (!s_last_pc || g_cpu.master_cycles < frame_end + BFD_NMI_SEEN_CLOCKS) return;
  const uint64_t dma = g_snes_dma_charged - s_last_dma;
  const unsigned last = snes_last_cycle_clocks(s_last_pc, s_resume_pc);
  if (g_cpu.master_cycles - dma - last >= frame_end + BFD_NMI_LINE_CLOCKS) return;
  (void)run_slice(g_cpu.master_cycles + 1u, g_cpu.master_cycles + 1u);
}

/* The H/V IRQ is taken after the instruction whose last bus cycle starts at or
 * after the CPU sees the line (snes.h, SNES_IRQ_SEEN_DELAY after the match), as
 * the NMI is (finish_nmi_approach); the bridge yields at the first boundary past
 * the match, so the instruction it stopped after may still run ahead of the
 * handler, and with a short instruction one more. A coprocessor's IRQ line keeps
 * its own rule, as does a CPU that ran no instruction (parked, WAI). */
bool interp_bridge_last_cycle_start(uint64_t *start) __attribute__((weak));
static bool irq_seen_by_last_instruction(void) {
  if (cart_irq_pending() || !g_snes->inIrq || !g_snes->irqMatchMaster || !s_last_pc) return true;
  const uint64_t seen = g_snes->irqMatchMaster + SNES_IRQ_SEEN_DELAY;
  /* Where the last bus cycle really started, from the instruction's own cycles and the halts before it. */
  uint64_t last_start;
  if (interp_bridge_last_cycle_start && interp_bridge_last_cycle_start(&last_start)) return last_start >= seen;
  /* A compiled instruction (no cycles kept): the end less the general DMA and the last cycle's length. */
  const uint64_t dma = g_snes_dma_charged - s_last_dma;
  const unsigned last = snes_last_cycle_clocks(s_last_pc, s_resume_pc);
  return g_cpu.master_cycles - dma - last >= seen;
}

static void finish_irq_approach(void) {
  for (int ran = 0, tries = 0; ran < 4 && tries < 8 && irq_wanted() && !irq_seen_by_last_instruction(); tries++) {
    /* A slice can end with no instruction run: the bridge stopped at the
     * pending IRQ with the instruction still to execute (a compiled routine
     * that handed its first instruction back to the interpreter). The
     * instruction that ran before it is still the last one, and the next slice
     * runs it. Without this, no last instruction reads as "parked" and the IRQ
     * is taken one instruction early. */
    const uint64_t before = g_cpu.master_cycles, dma = s_last_dma;
    const uint32_t last_pc = s_last_pc;
    (void)run_slice(before + 1u, before + 1u);
    if (g_cpu.master_cycles == before && !s_last_pc) {
      s_last_pc = last_pc;
      s_last_dma = dma;
    } else {
      ran++;
    }
  }
}

/* NMI can still fire late in this field: it is off and RDNMI is still set. */
static bool late_nmi_possible(void) { return !g_snes->nmiEnabled && g_snes->rdnmiPending; }

/* The field's NMI line rises at H=BFD_NMI_LINE_CLOCKS of V=225. */
static void wai_wake_for_nmi(void) {
  if (!s_wai_halted) return;
  const bool at_field_start = g_snes->vPos == snes_vblank_line(g_snes) && g_snes->hPos == 0;
  wai_wake(at_field_start ? g_snes->beamMasterLast + BFD_NMI_LINE_CLOCKS
                          : g_cpu.master_cycles);
}

/* Clocks from the beam to its next V=225. On V=225 H=0 itself that is a whole
 * field, which is not always 357,368 clocks: with the short line
 * (SNESRECOMP_SHORT_LINE) every other field is 4 shorter, and a fixed field
 * left the beam 4 clocks into line 225 and the NMI that much late. Line 224
 * always lasts 1364. */
static uint64_t clocks_to_field_end(void) {
  const uint32_t to_vblank = snes_master_clocks_until_line(g_snes, BFD_VBLANK_LINE);
  if (to_vblank) return to_vblank;
  return (uint64_t)snes_master_clocks_until_line(g_snes, BFD_VBLANK_LINE - 1u) +
         BFD_MASTER_CYCLES_PER_LINE;
}

/* The beam is on the field end (V=225): when this field latched overscan its
 * vblank is 15 lines on. True once per field, moving `frame_end`. */
static bool extend_for_overscan(uint64_t *frame_end, bool *extended) {
  if (*extended || !g_ppu || !g_ppu->frameOverscan || g_snes->vPos < BFD_VBLANK_LINE ||
      g_snes->vPos >= snes_vblank_line(g_snes))
    return false;
  *extended = true;
  *frame_end += BFD_OVERSCAN_EXTRA_CLOCKS;
  return true;
}

static void run_frame_exact(void) {
  const bool booting = s_resume_pc == 0;
  int slices = 0, late_steps = 0;
  uint64_t frame_end = g_snes->beamMasterLast + clocks_to_field_end();
  EVLOG(g_snes->beamMasterLast, SNES_EV_FIELD_START, g_snes->beamMasterLast, frame_end);
  if (s_hooks && s_hooks->frame_start) s_hooks->frame_start(frame_end, booting);
  if (booting) {
    s_resume_pc = reset_vector();
    if (reset_clock_rule() && g_cpu.master_cycles < BFD_RESET_CLOCKS)
      advance_parked(BFD_RESET_CLOCKS);
  }
  snes_set_hdma_beam_enabled(g_snes, true);
  snes_set_ppu_beam_enabled(g_snes, true);
  snes_set_raster_irq_beam_enabled(true);
  ppu_rasterBeginPicture(g_ppu);
  if (booting) ppu_runLineState(g_ppu, 0);
  if (!booting && g_snes->nmiEnabled)
    wai_wake_for_nmi();
  if (!booting && g_snes->nmiEnabled &&
      !(s_hooks && s_hooks->field_nmi && s_hooks->field_nmi(frame_end)))
    take_nmi(frame_end);

  uint64_t cpu_end = frame_end + BFD_NMI_SEEN_CLOCKS;
  s_slice_cpu_end = cpu_end;
  s_slice_frame_end = frame_end;
  bool extended = false;
  for (;;) {
  while (g_cpu.master_cycles < cpu_end && slices++ < BFD_MAX_SLICES_PER_FIELD) {
    if (s_wai_halted && irq_line_asserted())
      wai_wake(wai_irq_rise());
    if (!s_wai_halted && !irq_wanted()) {
      /* While a late NMI is possible, one instruction per slice. */
      const bool watch = !booting && late_nmi_possible() && late_steps < BFD_MAX_LATE_NMI_STEPS;
      /* A host that reads the clock after every slice (slice_end) still gets one-instruction slices; otherwise the watch is an
       * event on a refresh slice (s_nmi_armed). */
      const bool step = watch && s_hooks && s_hooks->slice_end;
      const uint64_t before = g_cpu.master_cycles;
      uint64_t deadline = step ? before + 1u : next_refresh_stop(before);
      if (deadline > cpu_end) deadline = cpu_end;
      /* A refresh stop before the field end: only the field end is hard. */
      nmi_watch_arm(watch && !step);
      if (run_slice(deadline, step || deadline >= frame_end ? deadline : frame_end))
        slices--;
      const bool hit = s_nmi_hit;
      nmi_watch_arm(false);
      if (!s_wai_halted) finish_nmi_approach(frame_end);
      if ((step || hit) && g_cpu.master_cycles > before && g_cpu.master_cycles < frame_end) {
        late_steps++;
        slices--;
        if (g_snes->nmiEnabled && g_snes->rdnmiPending) {
          /* MesenCE ($4200 write, SnesCpu::DetectNmiSignalEdge): the NMI comes
           * after the next instruction. */
          (void)run_slice(g_cpu.master_cycles + 1u, g_cpu.master_cycles + 1u);
          take_nmi(frame_end);
        }
        continue;
      }
      if (!step && deadline < cpu_end && g_cpu.master_cycles > before && g_cpu.master_cycles < cpu_end) {
        slices--; /* a refresh stop, not a park */
        continue;
      }
    }
    /* A WAI that began with its line already up wakes now, not after a park
     * step. */
    if (s_wai_halted && irq_line_asserted())
      continue;
    if (g_cpu.master_cycles >= frame_end)
      break;
    if (!s_wai_halted) finish_irq_approach();
    if (g_cpu.master_cycles >= frame_end)
      break;
    if (irq_wanted()) {
      wai_unhalt(g_cpu.master_cycles);
      take_interrupt(frame_end, false);
      continue;
    }
    if (beam_debt()) {
      snes_sync_master_clock(g_snes, g_cpu.master_cycles);
      cart_sync_coprocessors(g_snes->cart, g_cpu.master_cycles);
      continue;
    }
    /* A parked CPU wakes where it sees the line. */
    const uint32_t match = snes_master_clocks_until_irq(g_snes);
    uint32_t to_irq = match;
    if (to_irq)
      to_irq += SNES_IRQ_SEEN_DELAY;
    if (to_irq == 0 || to_irq > BFD_MASTER_CYCLES_PER_LINE)
      to_irq = BFD_MASTER_CYCLES_PER_LINE;
    uint64_t next = g_cpu.master_cycles + to_irq;
    if (next > frame_end)
      next = frame_end;
    wai_note_rise(match, g_cpu.master_cycles, next);
    advance_parked(next);
  }

  {
    int walk = 0;
    if (g_cpu.master_cycles < frame_end)
      advance_parked(frame_end);
    while (g_snes->beamMasterLast < frame_end && walk++ < 1200) {
      uint64_t before = g_snes->beamMasterLast;
      uint64_t want = frame_end - before;
      snes_advance_master_cycles(g_snes, want > UINT32_MAX ? UINT32_MAX : (uint32_t)want);
      if (g_snes->beamMasterLast == before)
        break;
    }
    cart_sync_coprocessors(g_snes->cart, g_cpu.master_cycles);
    cart_catch_up_coprocessors(g_snes->cart);
  }
  EVLOG(frame_end, SNES_EV_FIELD_END, g_cpu.master_cycles, 0);
  if (extend_for_overscan(&frame_end, &extended)) {
    cpu_end = frame_end + BFD_NMI_SEEN_CLOCKS;
    s_slice_cpu_end = cpu_end;
    s_slice_frame_end = frame_end;
    continue;
  }
  break;
  }
}

void snes_beam_frame_driver_run_frame(void) {
  if (snes_beam_frame_driver_exact()) {
    run_frame_exact();
    return;
  }
  const bool booting = s_resume_pc == 0;
  int slices = 0;
  uint64_t frame_end;

  /* The field ends at the beam's next V=225, measured from the BEAM: the
   * walk below leaves it exactly there, and the CPU clock may already be past
   * it (a long instruction, or clocks owed after a latch). A boundary kept on
   * a CPU-time grid drifted from the field, so NMI arrived wherever the
   * previous frame happened to stop: Doom brackets each VRAM upload with
   * INIDISP=$80 ... $0F in vblank, the $80 landed before a raster walk and the
   * $0F after it, and two of every seven gameplay frames drew black. */
  frame_end = g_snes->beamMasterLast + clocks_to_field_end();

  if (booting) {
    s_resume_pc = reset_vector();
    if (reset_clock_rule() && g_cpu.master_cycles < BFD_RESET_CLOCKS)
      advance_parked(BFD_RESET_CLOCKS);
  }
  /* Actual HDMA and live PPU status belong to this CPU/beam timeline. The
   * later renderer only replays its complete picture history. */
  snes_set_hdma_beam_enabled(g_snes, true);
  snes_set_ppu_beam_enabled(g_snes, true);
  snes_set_raster_irq_beam_enabled(true);
  ppu_rasterBeginPicture(g_ppu);
  if (booting) ppu_runLineState(g_ppu, 0);

  /* NMITIMEN gates NMI; nothing is delivered before reset has run, since
   * there is no instruction stream to interrupt yet. */
  if (!booting && g_snes->nmiEnabled) {
    wai_wake_for_nmi();
    g_snes->inNmi = true;
    wai_unhalt(g_cpu.master_cycles);
    run_interrupt(nmi_vector(), frame_end);
    g_snes->inNmi = false;
  }

  /* Run out the field, taking each interrupt at the beam position it latches
   * at -- not from the render walk afterwards, where the beam is parked at
   * V=225 and a handler that reads OPVCT sees the wrong line. */
  bool extended = false;
  for (;;) {
  while (g_cpu.master_cycles < frame_end && slices++ < BFD_MAX_SLICES_PER_FIELD) {
    uint64_t next;
    uint32_t to_irq;

    /* WAI halts the CPU until an interrupt line asserts -- NMI (next field),
     * a raster match or a coprocessor IRQ. With I set the IRQ wakes it
     * without taking the vector. Resuming it after a park step instead made
     * every WAI last one scanline: Doom times its title hold as a countdown
     * of WAIs (`WAI / DEX / BPL`), which then ran out within the first field
     * and skipped the title. */
    if (s_wai_halted && irq_line_asserted())
      wai_wake(wai_irq_rise());
    if (!s_wai_halted && !irq_wanted()) {
      interp_bridge_set_master_deadline(frame_end);
      interp_bridge_set_irq_deadline(next_irq_latch);
      (void)interp_bridge_run_until_quiescent(&g_cpu, s_resume_pc);
      interp_bridge_set_irq_deadline(NULL);
      interp_bridge_set_master_deadline(0);
      update_resume_pc();
      if (interp_bridge_lle_took_wai())
        wai_halt();
    }
    /* Past the boundary, an interrupt belongs to the next frame. Delivering
     * one with the deadline already spent made the handler yield on its first
     * instruction, and the next delivery stacked a second interrupt frame on
     * top: Doom's bottom split DMAs from line 199 across V=225 (the forced-
     * blank borders exist to give it that time), so this was every field. */
    if (s_wai_halted && irq_line_asserted())
      continue;
    if (g_cpu.master_cycles >= frame_end)
      break;
    if (irq_wanted()) {
      wai_unhalt(g_cpu.master_cycles);
      run_interrupt(irq_vector(), frame_end);
      continue;
    }
    /* Pay the beam what it owes first: those clocks can latch the next
     * split. */
    if (beam_debt()) {
      snes_sync_master_clock(g_snes, g_cpu.master_cycles);
      cart_sync_coprocessors(g_snes->cart, g_cpu.master_cycles);
      continue;
    }
    /* Parked on a poll or halted on WAI with field time left: hardware time
     * still passes.
     * Ending the CPU half here instead also took that time from the
     * coprocessors, which run on the same master clock. Step to the next H/V
     * match when it is nearer than a line (+1: the comparator window excludes
     * its end), a line otherwise, so a raster IRQ or a GSU STOP is seen
     * within a line of hardware raising it. */
    const uint32_t match = snes_master_clocks_until_irq(g_snes);
    to_irq = match;
    if (to_irq)
      to_irq += 1;
    if (to_irq == 0 || to_irq > BFD_MASTER_CYCLES_PER_LINE)
      to_irq = BFD_MASTER_CYCLES_PER_LINE;
    next = g_cpu.master_cycles + to_irq;
    if (next > frame_end)
      next = frame_end;
    wai_note_rise(match, g_cpu.master_cycles, next);
    advance_parked(next);
  }

  /* Walk the beam to the boundary -- not past it: clocks the CPU spent
   * beyond it belong to the next field. Reaching V=225 closes this field's
   * raster journal (ppu_rasterFieldBoundary). */
  {
    int walk = 0;
    if (g_cpu.master_cycles < frame_end) /* slices exhausted */
      advance_parked(frame_end);
    while (g_snes->beamMasterLast < frame_end && walk++ < 1200) {
      uint64_t before = g_snes->beamMasterLast;
      snes_sync_master_clock_boundary(g_snes, frame_end);
      if (g_snes->beamMasterLast == before)
        break;
    }
    cart_sync_coprocessors(g_snes->cart, g_cpu.master_cycles);
    cart_catch_up_coprocessors(g_snes->cart);
  }
  if (extend_for_overscan(&frame_end, &extended))
    continue;
  break;
  }
}

void snes_beam_frame_driver_draw_ppu_frame(void) {
  snes_beam_frame_driver_draw_ppu_frame_observed(NULL, NULL);
}

void snes_beam_frame_driver_draw_ppu_frame_observed(
    SnesBeamRasterObserver *observer, void *context) {
  int line;

  if (!PpuPixelsRequested()) return;

  if (!ppu_rasterReplayReady()) {
    fprintf(stderr, "[snes] incomplete beam picture history; refusing a stale field\n");
    g_fail = true;
    return;
  }
  /* DMA channels, guest ports and memory already hold the CPU's final state.
   * Replay their observed PPU effects, never execute another real transfer. */
  ppu_rasterRenderBegin(g_ppu);
  for (line = 1; line <= 224; line++) {
    /* A split is written in H-blank after its line is drawn, so the previous
     * line's entries take effect on this one. */
    ppu_rasterApplyLine(g_ppu, line - 1);
    ppu_renderRasterLine(g_ppu, line);
    if (observer)
      observer(g_ppu, (unsigned)line, context);
  }
  ppu_rasterRenderEnd(g_ppu);
}

void snes_beam_frame_driver_reset(void) {
  s_resume_pc = 0;
  s_wai_halted = false;
}

const RtlGameInfo *snes_beam_frame_driver_game_info(
    const char *title, const char *save_name_prefix) {
  static RtlGameInfo info;
  info = (RtlGameInfo){
      .title = title, .save_name_prefix = save_name_prefix,
      .initialize = snes_beam_frame_driver_reset,
      .session_reset = snes_beam_frame_driver_reset,
      .run_frame = snes_beam_frame_driver_run_frame,
      .draw_ppu_frame = snes_beam_frame_driver_draw_ppu_frame,
      .state_save_extra = snes_beam_frame_driver_state_save,
      .state_load_extra = snes_beam_frame_driver_state_load,
      .on_state_loaded = snes_beam_frame_driver_state_loaded,
      .snapshot_guard_identity = snes_beam_frame_driver_state_identity,
      .snapshot_preflight = snes_beam_frame_driver_state_preflight,
  };
  return &info;
}

void snes_beam_frame_driver_get_position(uint32_t *pc, bool *wai) {
  *pc = s_resume_pc;
  *wai = s_wai_halted;
}

void snes_beam_frame_driver_get_wai_clocks(uint64_t *done, uint64_t *rise) {
  *done = s_wai_halted ? s_wai_done : 0;
  *rise = s_wai_halted ? s_wai_rise : 0;
}

void snes_beam_frame_driver_set_wai_clocks(uint64_t done, uint64_t rise) {
  s_wai_done = s_wai_halted ? done : 0;
  s_wai_rise = s_wai_halted ? rise : 0;
}

void snes_beam_frame_driver_set_position(uint32_t pc, bool wai) {
  s_resume_pc = pc;
  s_wai_halted = wai;
  s_wai_done = 0; /* the halt clocks follow in set_wai_clocks */
  s_wai_rise = 0;
}
