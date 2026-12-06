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

## Why lockstep needs a display near the emulated rate

A lockstep host waits for the next simulation deadline (16.64 ms at NTSC) and then presents, and with VSync on the
present also waits for the next refresh. On a display whose refresh does not divide the frame period (74.97 Hz is a
13.34 ms refresh) the two waits disagree: frames are shown for one or two refreshes unevenly. See
`facts`/measurements below for the numbers.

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
