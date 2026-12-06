# Display pacing and presentation mode

The desktop host simulates on an emulated clock (NTSC 60.0988 Hz, PAL 50.007 Hz, or the title's own rate) and presents
what it simulated. How those two relate is `[Graphics] Presentation` in `config.ini`:

| value | behaviour |
|---|---|
| `auto` (default) | `lockstep` when the display refresh is within 1% of the emulated frame rate, otherwise `decoupled` |
| `lockstep` | one presentation per simulated frame, paced by the host's deadline clock (and by the swap when VSync is on) |
| `decoupled` | simulate on the emulated clock, present the newest completed frame at every display refresh |

The simulation (emulated state, frames produced, audio samples) is the same in every mode. Only when frames are shown
changes. Nothing is interpolated or blended between frames.

## What lockstep does on a display that is not near the emulated rate

A lockstep host presents once per simulated frame, so a guest frame that lasts 16.64 ms is shown for one or two refreshes of
a 74.97 Hz display (13.34 ms) with the pattern set by when the frame happened to complete. Where the driver's swap does not
block (Wayland with a free buffer, at a frame rate below the refresh), the host's deadline clock is the only pacer and
the compositor decides which refresh shows each frame.

Note that "frames simulated per second" is not the emulated rate. A title's frame (one `RtlRunFrame`) spans
`RtlLastFramePeriods()` field periods, and for some titles that averages above 1 (a Super FX title measured 1.039 to
1.047, i.e. 57.4 to 57.9 frames per second at 60.0988 fields per second). The host paces guest time, which advances at
exactly the wall clock (measured 1.0000x), so a frame rate below 60.0988 is that title's frame length, not a pacing loss.

## Decoupled presentation

With VSync on (the default) the swap is the presentation pacer: the loop presents once per refresh, and a guest frame that
falls due before the next refresh is simulated at the current one, so a frame is never more than one refresh early and
is shown at the very next swap. The deadline clock keeps the long-run rate exactly the emulated rate; the audio ring and its
drift servo are unchanged. A guest frame is repeated once every few refreshes (at 74.97 Hz, about one refresh in five).
With VSync off the host paces presentations itself at the display refresh rate. `DisableFrameDelay`, turbo, headless and
capture runs are never decoupled.

A title's own `presentation_hz` hook, when it has one, takes precedence over `auto`.

Variable-refresh displays are not detectable through SDL: set `Presentation = lockstep` there.

## Black frame insertion

```ini
[Graphics]
BlackFrameInsertion = auto     # off | auto | 2..8
BlackFrameStrength = 100       # 0..100: how dark the inserted frames are (100 = black)
```

For a display whose refresh is an integer multiple N of the game's frame rate (120, 180 or 240 Hz for NTSC 60.0988;
100, 150 or 200 Hz for PAL 50.007), each game frame is shown for one refresh and black for the other N-1, which cuts
the motion blur of a sample-and-hold display (at the price of brightness and, at 120 Hz, some flicker). It is a
presentation setting: the simulated frames, game state and audio are the same with it on or off.

- `off` (default): nothing changes.
- `auto`: N is the nearest integer to refresh / game rate, used when N is 2..8 and the refresh is within 1% of N times the
  game rate (the tolerance of `Presentation = auto`). Otherwise it is turned off and the reason is logged once, for example
  `black frame insertion: off (display refresh is not within 1% of an integer multiple of the game rate; display 74.970 Hz,
  game 60.0988 Hz)`. A 74.97 Hz display is always off.
- `N` (2..8): the same test with that N; a display that does not match is off, with the reason logged.
- `BlackFrameStrength` below 100 dims the inserted frames instead of blanking them (0 = no effect).

BFI uses the decoupled presentation clock (one present per refresh), so it also overrides `Presentation = lockstep`. The
phase lock is a counter on the newest completed game frame: a new frame is lit for one refresh, then N-1 refreshes are black;
a frame that arrives early waits for the cycle to end (the newest frame is shown); when the cycle is over and no new frame has
come (a lag frame, or a display a hair faster than N times the game rate) the last frame is lit again so the duty cycle never
gaps. Frame dumps, screenshots and the `SNESRECOMP_PRESENT_LOG` hash record the game frame; the log's `black` column and the
`B` rows of the pace log mark the inserted refreshes. Not used with `DisableFrameDelay`, turbo, headless and capture runs, or
a title that sets its own `presentation_hz`.

Variable-refresh and non-multiple displays do not benefit. The picture is dark for (N-1)/N of the time, so average
brightness falls by about that fraction; raise the display's brightness to compensate.

`SNESRECOMP_FAKE_REFRESH=<Hz>` makes the host believe the display runs at that rate (nothing is changed on the display), to
check the presentation modes, BFI included, against a rate the machine's display does not offer; with VSync off the host
clock then paces presentations at that rate and `SNESRECOMP_PACE_LOG` shows the lit (`P`) and black (`B`) refreshes.

## Measuring

`SNESRECOMP_PACE_LOG=<path.csv>` (default off) writes one row per simulated frame (`S`: simulate start, simulate end, guest
periods spanned) and per presentation (`P`: present start, swap return, start of the last simulation, audio native-sample
fill, SDL stream bytes queued, cumulative output underflows; `B` for a black refresh of black frame insertion). Times are seconds since the run started.
