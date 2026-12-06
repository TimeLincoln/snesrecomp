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
