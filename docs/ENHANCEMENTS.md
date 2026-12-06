# Opt-in enhancements

`config.ini` section `[Enhancements]` holds options that make the emulation do something the hardware does not. They are
off by default, are saved in the config like any setting, and are not accurate by definition: they are excluded from the
accuracy tooling (TAS replays, tier checks) and must not be used to judge a build's correctness. (Presentation-only
options, which never change the emulated machine, live in `[Graphics]`; see [DISPLAY_PACING.md](DISPLAY_PACING.md) and
[SHADOW_ENHANCEMENTS.md](SHADOW_ENHANCEMENTS.md).)

| key | values | default | what |
|---|---|---|---|
| `SuperFXOverclock` | `100` .. `800` (percent) | `100` | the Super FX (GSU) runs at this percentage of its hardware clock |

## Super FX overclock

```ini
[Enhancements]
SuperFXOverclock = 200
```

The GSU's clock is scaled: it earns `SuperFXOverclock / 100` GSU clocks per master clock, so every instruction, ROM
and RAM access, cache fill, multiply and pixel plot takes that much less real time. The S-CPU, the PPU, the bus and the
audio are not changed. This is the same idea as the overclock option of other emulators: a game whose 3D drawing cannot
finish within a frame (the Super FX titles typically draw at 15 to 30 frames per second) finishes sooner, so it draws more
often per second. Values outside 100..800 are clamped.

What it does not do, and the consequences:

- The program the GSU runs, and the order of its effects on RAM, are unchanged; only when they happen moves earlier.
  Code that polls the GSU or races it against the S-CPU or an interrupt sees a different interleaving than on hardware.
  A title that relies on the GSU being slow (a fixed busy-wait, a game that is tuned to the frame the GSU finishes on) can
  misbehave; lower the value or return to 100 if it does.
- Game speed is normally unchanged: gameplay is paced by the vertical blank, not by the GSU. A game that drops frames
  while the GSU is busy runs smoother, not faster.
- Both timing references (`SNESRECOMP_TIMING_REF=bsnes|fpga`) scale the same way, and the lazy coprocessor catch-up
  composes with it (syncing in pieces gives the same state as syncing at once; tested).
- At 100 nothing is scaled: the emulation is identical, state for state, to a build without the option.
- Saved states do not contain the setting; a state saved at one value loads at another.

### Not for verification

The setting is read once at startup. When any of the verification environments is active (`SNESRECOMP_INPUT_CLOCK`,
`SNESRECOMP_STATE_SAVE`, `SNESRECOMP_RAM_SAVE`, `SNESRECOMP_TIER2*`; that is what `tools/tas/segments.sh` and the tier
captures set) and the value is not 100, the host prints a banner naming the variable and runs the Super FX at 100.
`SNESRECOMP_OVERCLOCK_MEASURE=1` lifts the refusal for performance measurements only (it needs the input clock and RAM
dumps to count logic frames); the TAS and tier tools never set it. The ready-made check is `superfx_overclock_for_run()` in `runner/src/snes/superfx.h`.

### Measurements

A 5000-frame scripted run of a Super FX game (unpaced, guest-time windows of 10 s), drawn = distinct game-rendered frames per
guest second; the in-level steady state is the same at every setting because the game itself starts a new frame at most
every third vertical blank (about 18.8 per guest second, console rate 60.1 Hz); the Super FX only matters in the heavy
stretches where the game is slower than that cap:

| SuperFXOverclock | heavy stretch A | heavy stretch B | in-level steady state |
|---|---|---|---|
| 100 | 13.7 | 16.1 | 18.8 |
| 200 | 15.7 | 16.7 | 18.8 |
| 300 | 15.9 | 16.8 | 18.8 |
| 400 | 15.9 | 16.8 | 18.8 |
| 800 | 16.0 | 16.9 | 18.8 |

The simulation tick (one field per console frame, same NMI cadence) is unchanged by the setting; only the Super FX's
share of it moves. Saved game state diverges from the 100 run from the first checkpoint, as expected.
Beyond about 300 nothing more is gained; 60 drawn frames per second is not reachable by the Super FX clock alone in
this title, because of the game's own frame limit.
