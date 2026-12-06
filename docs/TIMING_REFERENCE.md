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

Not modelled under `fpga` (not exercised by the checked game): far branch to the
other bank reloading it, program-counter wrap staying inside the page, `$6C00-6FFF`
being RAM, and Cx4 RAM/register writes being dropped while it runs.
