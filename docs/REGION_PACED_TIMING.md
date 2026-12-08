# Opt-in region-paced instruction timing

`generate --instruction-blocks --region-paced` enables a conservative timing
path for hosts that use the interpreter bridge as an instruction-boundary
scheduler with an armed master-clock deadline. The runtime's deadline guard
requires an active owning scheduler/bounce context; these flags do not retrofit
that ownership into a host that calls compiled routines directly.
Both flags default to false. SA-1 retains its existing instruction-block
behavior. The options participate in generation-recipe identity, output-cache
identity, and per-bank cache identity; a tree emitted under one setting cannot
be silently reused under the other.

```text
python snesrecomp_cli.py generate --rom owner.sfc --cfg-dir recomp --out-dir private-gen --instruction-blocks --region-paced
```

A project recipe may declare `instruction_blocks = true` and
`region_paced = true` in `generate.toml`. Region pacing requires instruction
blocks explicitly. This changes emission and timing; it does not prove a
routine safe to compile or turn off interpreter fallback.

## Clock contract

Each supported instruction charges its ordinary CPU-cycle count. Master-clock
accounting prices each opcode/operand fetch byte through `cpu_region_speed`
using the live program bank, prices internal cycles at six clocks, and uses
the existing paced helpers for architectural data and stack transfers. Fetch
values come from the materialized instruction bytes, without a duplicate ROM
read, and update the open-bus latch before data accesses. Dynamic direct-page,
index/page-cross and taken-branch additions use six master clocks per internal
cycle. A proven taken conditional branch still pays its extra cycle when
constant-Z folding lowers it to an unconditional IR transfer.

An emission-time byte-access count must agree with the instruction's supported
bus recipe. If a lowering changes that count, the instruction remains
interpreted. Prologue reads that sample the paired host-return frame are ABI
bookkeeping and stay unpaced.

Every region-mode fetch/internal/dynamic addition and each paced data helper
uses `cpu_add_aot_master_cycles`. That API updates the master clock and invokes
the nullable `g_cpu_aot_master_credit_hook`. The active interpreter bridge
installs a callback that queues native instruction time in the existing APU
pending accumulator under the same scheduling predicate as interpretation.
The callback ignores calls outside an active bridge, missing machines,
shared-clock co-sim, and non-extended absolute ownership. Extended absolute
mode retains a pending marker for scheduled syncs; the flush's existing absolute
branch clears it without adding relative catch-up. Crediting itself does not
flush the APU midway through an instruction.

Credits originate at actual increments. They are never inferred from elapsed
time around a call, which could include nested interpretation, nested native
execution, DRAM refresh, DMA, or parked time. Existing interpreter opcode
credit remains separate. The pending accumulator already belongs to bridge
rollback state; the callback adds no independent clock counter to save.

The separate nullable `g_cpu_aot_instruction_boundary_hook` observes completion
of the preceding instruction. Emitted paced labels call `cpu_aot_instruction_boundary_at(cpu, pc16)`,
which also gives the pc16 of the block entered next to the nullable
`g_cpu_aot_instruction_pc_hook`; nothing installs that hook yet. Paced labels call it after refresh finalization
and before the deadline check. Paired returns with a nonempty native scheduling marker also call it after
finalizing refresh, covering a last native return instruction without another
label. An aggregate body without origin credit leaves this path inactive.
The bridge applies its existing pending-clock batch threshold there, synchronizes
the beam, and flushes the existing accumulator. It adds no credit. Flushing in
the per-access credit callback would run the SPC midway through an instruction;
omitting boundary flushes can defer a logged SPC event into the next host frame.

## Fallback and ownership

The initial native-mode implementation supports ordinary immediate/implied,
direct-page/absolute/long memory, stack, direct call/return and branch paths.
It falls back before charging the current instruction for:

- Emulation-mode entry and `XCE`, which can change emulation mode mid-body.
- Indirect dispatches, `PEI`, software interrupts/`RTI`, block moves,
  waits/stops, live operands, or an unrecognized bus recipe.
- Effective addresses in system-bank MMIO windows, unusual stack windows,
  and word accesses crossing a bank boundary.

The optional cached-pointer recipe supports load/store and accumulator ALU
operations through `(dp)`, `(dp,X)`, `(dp),Y`, `[dp]`, `[dp],Y` and `(sr,S),Y`.
It first requires the entire pointer in plain low WRAM and previews that host
memory without a CPU bus access. Effective MMIO targets and word bank crossings
fall back before guest changes. Accepted instructions fetch the architectural
pointer exactly once through paced bus helpers, cache it, and preserve full
24-bit indexing carry. Dynamic dispatch, live operands and other pointer
operations remain interpreted. The [pointer fixture](../tests/v2/test_region_pointers.py)
checks all six modes against the actual interpreter, including refusal paths.

Compiled I/O (architecture Rule 3). A direct-mode load/store/ALU/RMW whose effective address falls in the register window
runs a second body inside its guard instead of unwinding: `interp_bridge_io_ok` decides (register class, no multiply/divide in
flight, native mode, no word across a page edge), then the emitted code calls `interp_bridge_io_begin` (the refresh the
interpreter's step settles first), the usual instruction begin and publish, `interp_bridge_io_precharge` (the interpreter's
bus-timing window with the fetch cycles in it; the static charge is noted as the paced code notes it but not paid yet), the
accesses through `interp_bridge_io_read8/16`, `write8/16` (the interpreter's own bus functions, so the same APU flush, claimed
16-bit accesses, epochs and `cpu_read8`/`cpu_write8`), and `interp_bridge_io_end`, which pays the instruction's whole charge
once. The clock stays at the instruction's start while it runs, and the bus-cycle counters give the devices the same lead
(`interp_bridge_access_lead`) as for an interpreted instruction. `SNESRECOMP_COMPILED_IO=0` restores the handback for every
class. $420B-$420D: the DMA edge (`bridge_dma_edge`) takes the next fetch from the compiled instruction's fall-through address and the
internal cycles before the write from the instruction's published clocks. The multiply/divide unit ($4202-$4206 writes, $4214-$4217
reads): the unit steps once per cycle number the access reports; with compiled I/O on, the cycles compiled instructions ran
(`cpu->cycles`, the figure the interpreter's own count is checked against) are added to that numbering before an interpreted step or
a compiled-I/O access, and a load/store's data access is numbered as the instruction's cycles so far less its own bytes. Kept with
the interpreter (`io_ok` false): $3000-$37FF (SA-1 I-RAM, Super FX registers and RAM: allowing them moves a general-DMA/HDMA halt in
the SA-1's log, because more code then stays compiled and a compiled instruction's HDMA placement reads `snes_next_refresh` from a beam
that compiled code has not synced since 792 clocks earlier), read-modify-write of the ALU registers, emulation mode, word accesses at $xxFFFF.
Unit test: `S-CIO` in tests/interp816/bridge_test.c compares each form against the interpreted instruction.

MMIO guards do not access a device register to decide whether to fall back.
The pointer preview does not change open bus, clocks or memory. This preserves
side effects and leaves unmodeled device-access timing to the interpreter.

These guards use `interp_tier_dispatch_tail`. When an interpreter owns the
active AOT bounce, that helper unwinds to that owner and resumes the exact guest
PC with registers and stack intact. Starting a new balanced interpreter at a
mid-body guard can consume the wrong guest continuation. Without an active
owner, the helper retains its established balanced fallback.

A JSL envelope restores its caller's bank on ordinary `NORMAL`/`SKIP_N` returns.
During a pending LLE yield/deadline unwind it preserves the live resume bank
through every ancestor. `interp_bridge_lle_unwind_pending()` identifies that
ownership state directly; the emitter does not guess from a sentinel value
that decreases as host frames unwind.

## Evidence and limits

The ROM-free [region fixture](../tests/v2/test_region_pacing.py) executes emitted
C against the actual interpreter core and current runtime paced-helper
definitions. It compares CPU/master totals, registers, flags, stack, memory,
and open bus across slow/FastROM cases, plus credit-policy and ownership guards.
The [deadline fixture](../tests/v2/test_instruction_block_deadline.py) demonstrates
aggregate-block overshoot, and the [JSL fixture](../tests/v2/test_jsl_live_pb.py)
checks live-bank preservation through nested unwinds.

These are bounded synthetic checks, not hardware, campaign, performance, or
gameplay qualification. Instruction-boundary agreement does not establish
per-bus-phase scheduling or device-state equivalence. A game must retain its
code-patch guards and interpreter policies, then compare matched-input native
and interpreter execution, guest memory, devices and rendered output before
claiming route qualification. See upstream [timing issue 205](https://github.com/RetroPortingToolKit/snesrecomp/issues/205)
for the associated timing investigation.
