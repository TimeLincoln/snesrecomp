#include "sa1_timing.h"
#include "device_shapes.h"
#include <string.h>

#define E(i, nm, anc, un, fl, due_, len_, vis_, per_, ph_, cnt_, src) \
  [i] = { (i), (anc), (un), 0, (fl), 0, (due_), (len_), (vis_), (per_), (ph_), (cnt_), 0, 0, (nm), (src) }
#define NM DEV_F_NOT_MODELED
static const DevEntry s_events[SA1_E_COUNT] = {
  E(SA1_E_CYCLE, "sa1_cycle", DEV_A_NONE, DEV_U_MASTER, 0, 0, 2, 0, 0, 0, 0,
    "constant: sa1.c:SA1_MASTER_CLOCKS_PER_CPU_CYCLE:48"),
  E(SA1_E_ARITH_MUL, "arith_mul", DEV_A_WRITE, DEV_U_SA1_CYCLE, NM, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test (result readable with no clock between $2254 and $2306); sa1.c:io_write_sa1:2464 -> arithmetic_execute:2340. Hardware takes cycles (gap list)"),
  E(SA1_E_ARITH_DIV, "arith_div", DEV_A_WRITE, DEV_U_SA1_CYCLE, NM, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:arithmetic_execute:2340 (divisor 0: result 0)"),
  E(SA1_E_ARITH_MAC, "arith_mac", DEV_A_WRITE, DEV_U_SA1_CYCLE, NM, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test (sum and overflow bit at once); sa1.c:arithmetic_execute:2363"),
  E(SA1_E_VBIT_ADVANCE, "vbit_advance", DEV_A_WRITE, DEV_U_SA1_CYCLE, NM, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:io_write_sa1 case 0x2258:2469"),
  E(SA1_E_VBIT_READ_ADVANCE, "vbit_read_advance", DEV_A_ACCESS, DEV_U_SA1_CYCLE, NM, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test (read of $230D moves the pointer by the length); sa1.c:variable_port:1728"),
  E(SA1_E_TIMER_RESET, "timer_reset", DEV_A_WRITE, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:io_write_sa1 case 0x2211:2411"),
  E(SA1_E_TIMER_LINE, "timer_line", DEV_A_NONE, DEV_U_MASTER, 0, 0, 1364, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:timer_advance_reference:1802 (and timer_advance_native:1908, equal by tests/sa1/timer_span_test.c)"),
  E(SA1_E_TIMER_LINE_LINEAR, "timer_line_linear", DEV_A_NONE, DEV_U_MASTER, 0, 0, 2048, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:timer_advance_reference:1810"),
  E(SA1_E_TIMER_FIELD, "timer_field", DEV_A_NONE, DEV_U_COUNT, 0, 0, 262, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:timer_advance_reference:1806"),
  E(SA1_E_TIMER_FIELD_LINEAR, "timer_field_linear", DEV_A_NONE, DEV_U_COUNT, 0, 0, 512, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:timer_advance_reference:1812 (v & 0x1ff)"),
  E(SA1_E_TIMER_MATCH_H, "timer_match_h", DEV_A_NONE, DEV_U_MASTER, 0, 0, 0, 0, 4, 0, 0,
    "measured: sa1_timing_test; sa1.c:timer_advance_reference:1816 (h_counter == target << 2, compared after the increment)"),
  E(SA1_E_TIMER_MATCH_V, "timer_match_v", DEV_A_NONE, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:timer_advance_reference:1821 (h == 0 and v == target)"),
  E(SA1_E_TIMER_FLAG, "timer_flag", DEV_A_NONE, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test (flag set at the matching tick, no further delay); sa1.c:timer_advance_reference:1824; taken at the next instruction boundary (sa1.c:2898)"),
  E(SA1_E_TIMER_READ_LATCH, "timer_read_latch", DEV_A_ACCESS, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:io_read_sa1 case 0x2302:1777"),
  E(SA1_E_MSG_SCPU_TO_SA1_IRQ, "msg_scpu_to_sa1_irq", DEV_A_WRITE, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test (flag set by the write itself); sa1.c:io_write_cpu case 0x2200:2289; the SA-1 sees it at its next catch-up"),
  E(SA1_E_MSG_SCPU_TO_SA1_NMI, "msg_scpu_to_sa1_nmi", DEV_A_WRITE, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:io_write_cpu:2290"),
  E(SA1_E_MSG_SA1_TO_SCPU_IRQ, "msg_sa1_to_scpu_irq", DEV_A_SA1_CLOCK, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test (flag and line level at the write); sa1.c:io_write_sa1 case 0x2209:2374, update_snes_irq:1750 (announced at sa1_now)"),
  E(SA1_E_MSG_FLAG_CLEAR, "msg_flag_clear", DEV_A_WRITE, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0,
    "measured: sa1_timing_test; sa1.c:io_write_cpu:2298, io_write_sa1:2388"),
  E(SA1_E_SYNC_MARGIN, "sync_margin", DEV_A_NONE, DEV_U_MASTER, 0, 0, 4, 0, 0, 0, 0,
    "constant: sa1.c:SA1_LAZY_MARGIN:4145 (host scheduling margin, not hardware)"),
  E(SA1_E_BWRAM_BITMAP, "bwram_bitmap", DEV_A_ACCESS, DEV_U_SA1_CYCLE, 0, 0, 0, 0, 0, 0, 0,
    "constant: sa1.c:bwram_read_bitmap:1595, core_read:2700 (a bitmap access is a BW-RAM access: cost from access_cycles_with:1441, bus-region data, not here)"),
};

/* mesence: the same rows as bsnes/fpga where MesenCE does the same, the arithmetic latency (Sa1.cpp:720-760) and the H/V timers recorded as gaps. MesenCE: $2254 stores the SA-1 cycle count (269) and the
 * result registers update at the next math access or read once 5 SA-1 cycles (multiply, divide) or 6 (cumulative sum) have passed (726-728); nothing happens clock by clock (the TODO at 729). The SA-1 timer
 * registers are stored (125-163) but no timer runs: the IRQ flag is a TODO (427) and $2302/$2303 read nothing (426-427, 441-442). */
static DevEntry s_mesence_events[SA1_E_COUNT];
static void sa1_build_mesence(void) {
  memcpy(s_mesence_events, s_events, sizeof s_events);
  struct { unsigned id; const char *src; } cite[] = {
    { SA1_E_CYCLE, "constant: Sa1.cpp:578 (targetCycle = master clock / 2): 2 master clocks per SA-1 clock" },
    { SA1_E_VBIT_ADVANCE, "Sa1.cpp:256-261 ($2258 write with auto-increment off advances the bit position at once, IncVarLenPosition 713); same as the bsnes row" },
    { SA1_E_VBIT_READ_ADVANCE, "Sa1.cpp:465-472 ($230D read with auto-increment on advances after the read); same as the bsnes row" },
    { SA1_E_MSG_SCPU_TO_SA1_IRQ, "Sa1.cpp:295-320 (CCNT write sets the flag and ProcessInterrupts at once); same as the bsnes row" },
    { SA1_E_MSG_SCPU_TO_SA1_NMI, "Sa1.cpp:295-320 (CCNT bit 4); same as the bsnes row" },
    { SA1_E_MSG_SA1_TO_SCPU_IRQ, "Sa1.cpp:84-92 (SCNT write sets CpuIrqRequested and ProcessInterrupts); same as the bsnes row" },
    { SA1_E_MSG_FLAG_CLEAR, "Sa1.cpp:104-117 (CIC) and 321-330 (CIE/clear); same as the bsnes row" },
    { SA1_E_SYNC_MARGIN, "same as the bsnes row (host scheduling margin, not a MesenCE rule)" },
    { SA1_E_BWRAM_BITMAP, "same as the bsnes row (a bitmap-window access is a plain BW-RAM access)" },
  };
  for (unsigned i = 0; i < sizeof cite / sizeof *cite; i++) s_mesence_events[cite[i].id].source = cite[i].src;
  DevEntry *mu = &s_mesence_events[SA1_E_ARITH_MUL], *dv = &s_mesence_events[SA1_E_ARITH_DIV], *mc = &s_mesence_events[SA1_E_ARITH_MAC];
  mu->flags = dv->flags = mc->flags = 0;
  mu->length = 5; dv->length = 5; mc->length = 6;
  mu->source = "MesenCE Sa1.cpp:720-760 ProcessMathOp: result visible once 5 SA-1 cycles have passed since the $2254 write (269); divide the same";
  dv->source = "MesenCE Sa1.cpp:720-760 ProcessMathOp: 5 SA-1 cycles (726); divide by 0 gives result 0 (751)";
  mc->source = "MesenCE Sa1.cpp:726 (6 SA-1 cycles in sum mode, MathOp & Sum) and 736-740 (the overflow bit is set with the sum)";
  for (unsigned id = SA1_E_TIMER_RESET; id <= SA1_E_TIMER_READ_LATCH; id++) {
    DevEntry *e = &s_mesence_events[id];
    e->flags = DEV_F_NOT_MODELED; e->length = 0; e->due = 0; e->visible = 0; e->period = 0; e->phase = 0; e->count = 0; e->qm_kind = 0;
    e->source = "MODEL GAP: MesenCE has no SA-1 H/V timer: the registers are stored (Sa1.cpp:125-163), no counter runs, the CFR timer flag is a TODO (427), $2302/$2303 read nothing (426-427); not invented";
  }
}
static DevTable s_t[DEV_REFS];
static int s_ready;
static void sa1_init(void) {
  if (s_ready) return;
  sa1_build_mesence();
  dev_table_init(&s_t[DEV_REF_MESENCE], "sa1-events/mesence", DEV_REF_MESENCE, QM_SHAPE_EVENT, s_mesence_events, SA1_E_COUNT);
  dev_table_init(&s_t[DEV_REF_BSNES], "sa1-events/bsnes", DEV_REF_BSNES, QM_SHAPE_EVENT, s_events, SA1_E_COUNT);
  dev_table_init(&s_t[DEV_REF_FPGA], "sa1-events/fpga", DEV_REF_FPGA, QM_SHAPE_EVENT, s_events, SA1_E_COUNT);
  s_ready = 1;
}
const DevTable *sa1_event_table(DevRef r) { sa1_init(); return &s_t[r]; }
const QmShapeTable *sa1_event_shapes(DevRef r) { return &sa1_event_table(r)->qm; }

uint64_t sa1_timer_first_match(DevRef r, int h_en, int v_en, unsigned hcnt, unsigned vcnt, int linear) {
  const DevTable *t = sa1_event_table(r);
  const uint64_t line = dev_entry(t, linear ? SA1_E_TIMER_LINE_LINEAR : SA1_E_TIMER_LINE)->length;
  const uint64_t hpos = (uint64_t)hcnt * dev_entry(t, SA1_E_TIMER_MATCH_H)->period;
  const uint64_t lines = dev_entry(t, linear ? SA1_E_TIMER_FIELD_LINEAR : SA1_E_TIMER_FIELD)->length;
  if (!h_en && !v_en) return UINT64_MAX;
  if (v_en && vcnt >= lines) return UINT64_MAX;               /* the V counter never reaches it */
  if (h_en && hpos >= line) return UINT64_MAX;                /* the H counter never reaches it */
  if (!h_en) return (uint64_t)(vcnt ? vcnt : lines) * line;   /* V only: H == 0 on line VCNT (line 0: a whole field later) */
  if (!v_en) return hpos ? hpos : line;
  return hpos ? (uint64_t)vcnt * line + hpos : (uint64_t)(vcnt ? vcnt : lines) * line;
}

/* Registers the table(s) in the device's set (device_shapes.h): the EVENT class. */
int sa1_timing_register(void) {
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    bad |= device_shape_register("sa1", (ShapeRef)r, sa1_event_shapes((DevRef)r));
  }
  return bad;
}
