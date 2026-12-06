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

## Measuring

`SNESRECOMP_PACE_LOG=<path.csv>` (default off) writes one row per simulated frame (`S`: simulate start, simulate end, guest
periods spanned) and per presentation (`P`: present start, swap return, start of the last simulation, audio native-sample
fill, SDL stream bytes queued, cumulative output underflows). Times are seconds since the run started.
