# Timing reference: `bsnes` or `fpga`

One process-wide setting decides which behavior the emulation follows wherever
bsnes v115 / ares and the real hardware differ.

| `SNESRECOMP_TIMING_REF` | meaning |
|---|---|
| `bsnes` (default; unset, empty or any other value) | what bsnes v115 / ares do. Compatible with the speedrun community's tools and with everything this runtime did before the switch existed. |
| `fpga` | what the MiSTer SNES core's FPGA models do (the core is written against real-hardware behavior and runs real cartridges). Where a row below cites a hardware fact it says so. |

It is **not** a speed-versus-accuracy mode (that is what `SNESRECOMP_SA1_TIMING`
is): both values aim to be exact against their own reference. Changing it
changes guest-visible timing for the chips listed below, so a recording made
with one value is only reproducible with the same value. It is read when a
device is created and is not part of saved state.

Code asks `snes_timing_ref()` (`runner/src/snes/timing_ref.h`). A new
fpga-vs-bsnes difference adds a branch on that accessor and a row below
with its evidence. It does not add a switch of its own.

## Differences

| chip | what differs | `bsnes` | `fpga` | evidence |
|---|---|---|---|---|
| Cx4 | cost of loading a 256-instruction program page | 256 word reads, one wait each | 512 byte reads, one wait each | The chip's ROM data bus is 8 bits (RD0-RD7 on the HG51B169 pinout), so a 512-byte page is 512 bus reads. MiSTer's Cx4 fills its cache byte-wise: 512 x (WS1 + 1) cycles (checked in a GHDL simulation of that core). See `runner/src/snes/CX4_NOTES.md`. |
| Cx4 | `$7F48` (cache load) | loads the page at the running `pb` only when no cached page has that address; the next start loads lazily | always refills the selected page from `$7F49-4B` + `$7F4D/E` x 512, charged in closed form (not re-copied when the tag matches); a start then hits the cache | MiSTer's cache controller refills on every `$7F48` write with no hit check (checked in simulation: one load per command) |
| Cx4 | bus access cost | 1 + wait cycles | wait cycles (3-bit counter, wait 0 = 8) | MiSTer `BUS_ACCESS_CNT` = WS-1; durations of 1219 recorded commands matched to within sub-cycle alignment |
| Cx4 | DMA byte into data RAM | source wait | source wait - 1 | MiSTer `DMA_WAIT_CNT` |
| Cx4 | status | bits 6/7 readable at `$7F53-5F` | only `$7F5E`; bit 6 busy (run, page load or DMA), bit 7 bus access, bit 1 IRQ flag, bit 0 suspend | MiSTer register map |
| Cx4 | IRQ at power-up | enabled | disabled | MiSTer resets IRQ_EN to 0 |
| Cx4 | vector override while busy | `$FFC0-$FFFF` | `$FFE0-$FFFF` | MiSTer returns Cx4 vectors only for the 32 vector bytes |
| S-SMP | power-on phase of the timer prescalers (decides which cycle of the first period a tick falls on; visible in `test_timer_speed3` rows 2A/6A/7A/EA) | prescaler 2 cycles past the period boundary at reset (`timer_phase` -1) | 1 cycle before it (`timer_phase` 1) | MiSTer SMP simulated in GHDL: TM01_CNT adds 3 per SMP cycle and ticks at >= 384, TM2 every 16 cycles, free-running from reset; 210 phase sweeps of single instructions matched this core (`~/Projects/snesrecomp-ci/fpga-sim/smp`, `facts/smp-fpga-sim.md`). The bsnes value is the one that reproduces the BizHawk bsnes reference frames of the ROM. `SNESRECOMP_SPC_TIMER_PHASE` still overrides both. |
| SuperFX | cache-line fill | 16 bytes x access time | 16 bytes x access time + 4 clocks (2 at CLSR=1); the overhead runs alongside the extra cycles of the instruction being fetched (MULT) | MiSTer GSU measured in GHDL: 100 / 82 clocks per 16-byte fill, `tests/superfx/fpga_microtests.txt` |
| SuperFX | ROM-buffer latency (R14 changed by the program, then GETB/GETC/ROMB) | 6 (5 at CLSR=1) clocks | 12 (8); an uncached code fetch that overlaps the load starts one clock-enable before it ends | same |
| SuperFX | S-CPU write of R14 | starts a ROM-buffer load | starts none (GETB returns the old buffer, no wait) | same |
| SuperFX | RAM loads (LDB/LDW/LM/LMS) | no cost | the GSU stalls: word 2 accesses (12/10 clocks), byte one access + 1 clock-enable (8/6) | same |
| SuperFX | RAM stores (STB/STW/SM/SMS/SBK) | the store stalls the GSU for its first byte | retires at once; the RAM unit is busy 2 accesses per word, 1 access + 1 clock-enable per byte; the next RAM-class operation and STOP wait for it | same |
| SuperFX | PLOT pixel-cache flush | foreground: the PLOT stalls for every plane access | background on the same RAM unit; RPIX, STOP and the next flush wait for it; RPIX costs 2 clock-enables more | same |
| SuperFX | start latency | the GSU runs from the strobe of the R15 high-byte write | the GSU starts 3 clocks (2 at CLSR=1) after the strobe (SFR.G itself is set at the strobe here; the core raises it that much later) | same |
| SuperFX | S-CPU write to Game Pak RAM while SFR.G and SCMR.RAN | applied | dropped (the RAM bus belongs to the GSU) | MiSTer GSU GSUMap/GSU RAM mux; microtest `scpu_ram_write_while_run_RAN` |
| SuperFX | S-CPU writes to R0-R15, BRAMR, PBR, CFGR, CLSR while SFR.G | applied | ignored (the core latches them only while stopped); SFR, SCBR, SCMR and the cache RAM take writes | MiSTer GSU register process; microtest `scpu_reg_write_while_run` |

Not modelled under `fpga` for SuperFX (kept as bsnes does): an S-CPU read of GSU RAM while it owns the
bus (the core returns the byte the GSU's address happens to select; both modes return the S-CPU open bus), a `$3030` write clearing GO while
running (the core does not abort), RON/RAN clear while running (the core's GSU stalls forever), and ownership
being released at the next S-CPU cycle after STOP. Default mode: S-CPU reads of GSU RAM while the GSU owns it return the S-CPU's open-bus value
(`Cart.cpuOpenBus`, wired to the S-CPU latch), not 0.

Not modelled under `fpga` (not exercised by the checked game): far branch to the
other bank reloading it, program-counter wrap staying inside the page, `$6C00-6FFF`
being RAM, and Cx4 RAM/register writes being dropped while it runs.

### S-SMP opcode bus placement (no row: the two references agree)

The cycle each SPC700 opcode's bus accesses fall on (`spc_accessCycleTab`) was measured on the MiSTer SMP in GHDL (every
opcode, `tests/spc/spc_bus_test.c` pins it) and also reproduces `spc_mem_access_times` against bsnes, so it is not
switched. The one place the references differ is not modeled in either setting: the FPGA's idle cycles read the bus,
bsnes' do not, which only matters when the idle address is `$F0-$FF` (a `$FD-$FF` read clears a timer counter).
Under wait states the tick placement within an opcode (an access on cycle k sees the ticks of cycles 0..k) is the bsnes
convention; the FPGA was not simulated under wait states.
