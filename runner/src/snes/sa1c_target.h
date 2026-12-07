/*
 * What every generated SA-1 unit includes first: the S-CPU emitter's memory-access names mapped onto the SA-1's inline timed
 * accessors, so the shared semantic emitters (recompiler/v2/codegen.py emit_op) are used unchanged (designs/sa1-compile.md).
 *
 * Every accessor TIMES the access first (the inline compare against S->lim[mem], slow path on a miss) and only then has its
 * effect, so an access that does not fit before the limit leaves no trace: `goto SA1C_AB` (the instruction's abort label,
 * #defined before each instruction by the generator) restores what the instruction changed and returns pc | SA1C_STOP.
 * A word access times both of its bytes before it touches memory.
 */
#ifndef SNESRECOMP_SA1C_TARGET_H
#define SNESRECOMP_SA1C_TARGET_H

#include <stdint.h>

#include "cpu_state.h"
#include "sa1_compiled.h"

#define SA1C_ADDR(b, a)   ((((uint32_t)(uint8_t)(b)) << 16) | (uint16_t)(a))
#define SA1C_HI(a)        (((a) & 0xff0000u) | (((a) + 1u) & 0xffffu))   /* the high byte of a word wraps inside its bank */

/* Timing only (a cycle whose effect the generator performs itself: flow instructions). */
#define SA1C_T(a)         do { if (!sa1c_time_acc(S, (a))) { goto SA1C_AB; } } while (0)
#define SA1C_I()          sa1c_internal(S)
#define SA1C_F(a, byte)   do { if (!sa1c_fetch(S, (a), (byte))) { goto SA1C_AB; } } while (0)

#define SA1C_RD8(b, a) ({ const uint32_t _a = SA1C_ADDR(b, a); if (!sa1c_time_acc(S, _a)) { goto SA1C_AB; } sa1c_rd(S, _a); })
#define SA1C_RD16(b, a) ({ const uint32_t _a = SA1C_ADDR(b, a), _h = SA1C_HI(_a); \
  if (!sa1c_time_acc(S, _a)) { goto SA1C_AB; } if (!sa1c_time_acc(S, _h)) { goto SA1C_AB; } \
  const uint8_t _lo = sa1c_rd(S, _a); (uint16_t)(_lo | ((uint16_t)sa1c_rd(S, _h) << 8)); })
#define SA1C_WR8(b, a, v) do { const uint32_t _a = SA1C_ADDR(b, a); const uint8_t _v = (uint8_t)(v); \
  if (!sa1c_time_acc(S, _a)) { goto SA1C_AB; } sa1c_wr(S, _a, _v); } while (0)
#define SA1C_WR16(b, a, v) do { const uint32_t _a = SA1C_ADDR(b, a), _h = SA1C_HI(_a); const uint16_t _v = (uint16_t)(v); \
  if (!sa1c_time_acc(S, _a)) { goto SA1C_AB; } if (!sa1c_time_acc(S, _h)) { goto SA1C_AB; } \
  sa1c_wr(S, _a, (uint8_t)_v); sa1c_wr(S, _h, (uint8_t)(_v >> 8)); } while (0)
/* A read-modify-write writes the high byte first (the shape's order). */
#define SA1C_WR16R(b, a, v) do { const uint32_t _a = SA1C_ADDR(b, a), _h = SA1C_HI(_a); const uint16_t _v = (uint16_t)(v); \
  if (!sa1c_time_acc(S, _h)) { goto SA1C_AB; } if (!sa1c_time_acc(S, _a)) { goto SA1C_AB; } \
  sa1c_wr(S, _h, (uint8_t)(_v >> 8)); sa1c_wr(S, _a, (uint8_t)_v); } while (0)

#define cpu_read8(c, b, a)        SA1C_RD8(b, a)
#define cpu_read16(c, b, a)       SA1C_RD16(b, a)
#define cpu_write8(c, b, a, v)    SA1C_WR8(b, a, v)
#define cpu_write16(c, b, a, v)   SA1C_WR16(b, a, v)

/* Tracing and bookkeeping of the S-CPU tier: nothing on the SA-1. */
#define cpu_trace_stack_op(...)   ((void)0)
#define cpu_trace_event(...)      ((void)0)
#define cpu_trace_px_record(...)  ((void)0)
#define cpu_trace_db_change(...)  ((void)0)
#define cpu_trace_pb_change(...)  ((void)0)

/* Flags and S saved for an instruction that changes them before its last access (stack ops, read-modify-write). */
#define SA1C_SAVE(cpu) ((uint64_t)(cpu)->S | ((uint64_t)(cpu)->_flag_C << 16) | ((uint64_t)(cpu)->_flag_Z << 17) | \
                        ((uint64_t)(cpu)->_flag_N << 18) | ((uint64_t)(cpu)->_flag_V << 19) | ((uint64_t)(cpu)->DB << 24) | \
                        ((uint64_t)(cpu)->D << 32))
#define SA1C_RESTORE(cpu, sv) do { (cpu)->S = (uint16_t)(sv); (cpu)->_flag_C = ((sv) >> 16) & 1; (cpu)->_flag_Z = ((sv) >> 17) & 1; \
  (cpu)->_flag_N = ((sv) >> 18) & 1; (cpu)->_flag_V = ((sv) >> 19) & 1; (cpu)->DB = (uint8_t)((sv) >> 24); \
  (cpu)->D = (uint16_t)((sv) >> 32); } while (0)

/* The block head: one compare against the due time (events pulled to now, the catch-up target, the timer match). */
#define SA1C_HEAD(pc24)   do { if (S->clk >= S->due) return (pc24) | SA1C_STOP; } while (0)

/* A backward flow into a wait-loop candidate (a loop with no store, call or push): the one compare against ldue, which is 0 while
 * the loop engine may take the loop over (the run ends at the edge `to`, sa1_compiled.inc), else the due time. */
#define SA1C_LOOPBACK(from, to) do { if (S->clk >= S->ldue) { S->lh_from = (from); return (to) | SA1C_LOOP | SA1C_STOP; } } while (0)

/* The start of an instruction: its clock and the open bus value (restored when it is aborted). */
#define SA1C_BEGIN()      do { S->t0 = S->clk; S->ob0 = S->ob; } while (0)

#ifdef SA1C_EDGE_HOOK
#define SA1C_EDGE(pc24)   sa1c_edge(S, (pc24))
#else
#define SA1C_EDGE(pc24)   ((void)0)
#endif

#endif
