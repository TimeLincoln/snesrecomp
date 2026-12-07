/*
 * What every generated SA-1 unit includes first: the S-CPU emitter's names mapped onto the SA-1's accessors, so the shared
 * semantic emitters (recompiler/v2/codegen.py emit_op) are used unchanged (designs/sa1-compile.md, section 1).
 * Only the names the emitters use for memory access and tracing are redefined; register and flag code is the S-CPU's own.
 */
#ifndef SNESRECOMP_SA1C_TARGET_H
#define SNESRECOMP_SA1C_TARGET_H

#include <stdint.h>

#include "cpu_state.h"
#include "sa1_compiled.h"

#define cpu_read8(c, b, a)        sa1c_rd8((c), (uint8_t)(b), (uint16_t)(a))
#define cpu_read16(c, b, a)       sa1c_rd16((c), (uint8_t)(b), (uint16_t)(a))
#define cpu_write8(c, b, a, v)    sa1c_wr8((c), (uint8_t)(b), (uint16_t)(a), (uint8_t)(v))
#define cpu_write16(c, b, a, v)   sa1c_wr16((c), (uint8_t)(b), (uint16_t)(a), (uint16_t)(v))

/* Tracing and bookkeeping of the S-CPU tier: nothing on the SA-1. */
#define cpu_trace_stack_op(...)   ((void)0)
#define cpu_trace_event(...)      ((void)0)
#define cpu_trace_px_record(...)  ((void)0)
#define cpu_trace_db_change(...)  ((void)0)
#define cpu_trace_pb_change(...)  ((void)0)

#endif
