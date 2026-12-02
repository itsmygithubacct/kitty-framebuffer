# kitty-framebuffer API guide

The session lifecycle, presentation, resize, restore, probe and diagnostics rules, moved here from the README together with its original introduction and the library's lineage. Declarations are in [`include/kitty_framebuffer.h`](../include/kitty_framebuffer.h); transports and partial presents are in [transports.md](transports.md).

`kitty-framebuffer` is a small C11 library that presents RGBA framebuffers
in a terminal through the [Kitty graphics
protocol](https://sw.kovidgoyal.net/kitty/graphics-protocol/). Hand it a
frame; it gets to the terminal, wrapped in a DEC 2026 synchronized update.

Encoding and the terminal write run on a presenter thread with a
newest-frame-wins pending slot, so a slow terminal connection costs
dropped frames, never a stalled render loop. Two image ids alternate
between frames - the new frame is transmitted under the id not on screen,
then the old id is deleted - so the screen never shows a blank or
half-decoded state.

## Quick start

```c
#include "kitty_framebuffer.h"

kittyfb_session session;
kittyfb_options options;

kittyfb_session_init(&session);
kittyfb_options_init(&options);

if (kittyfb_start(&session, STDIN_FILENO, STDOUT_FILENO, &options) != 0) {
    /* errno describes the failure; ENOTSUP means the terminal
     * answered the probe but does not speak the graphics protocol. */
}

int width = kittyfb_width(&session);
int height = kittyfb_height(&session);
uint8_t *frame = malloc((size_t)width * height * 4);

for (;;) {
    int new_width, new_height;
    if (kittyfb_check_resize(&session, &new_width, &new_height)) {
        /* reallocate the frame at the new size */
    }
    /* ... fill frame with RGBA pixels ... */
    if (!kittyfb_present(&session, frame, width, height)) {
        break;  /* invalid frame, or the presenter latched a failure */
    }
}

kittyfb_stop(&session);
```

`kittyfb_start()` measures the terminal, switches it to raw mode, probes
for graphics support, enters the alternate screen and hides the cursor.
Each step can be disabled through the options. The chosen framebuffer
size is derived from the terminal's reported pixel geometry, clamped into
the configured bounds (640x400 .. 1600x1000 by default), snapped to whole
cells and centered, with one cell row left free for the shell prompt
after exit.

Applications that need an additional terminal mode, such as mouse tracking,
can set `options.enter_sequence` and `options.leave_sequence`. The enter
sequence uses the same bounded nonblocking writer as framebuffer setup. The
leave sequence is copied into both normal and emergency restore paths, before
the cursor and alternate screen are restored; each sequence is limited to
`KITTYFB_CONTROL_SEQUENCE_MAX` bytes.

## Presenting frames

`kittyfb_present()` copies the frame out and returns immediately;
compression, encoding and the write happen on the presenter thread. If a
new frame arrives while the previous one is still encoding, the pending
frame is replaced (counted in `frames_dropped`). If the presenter thread
cannot be created, the frame is encoded synchronously on the caller.

Frames may be any size representable as one C object; most applications present
at the size the library chose. All size arithmetic is overflow-checked, objects
larger than `PTRDIFF_MAX` are rejected, and every buffer growth is verified, so
oversized or hostile dimensions fail cleanly with `false` rather than attempting
an impossible allocation or corrupting memory.

### Letting the library find the damage

A retained interface (a dashboard, a camera wall) often redraws its whole
frame every tick while little of it changes. `kittyfb_present_changes()`
takes that whole frame and compares it, in 64-pixel tiles, with the last
frame it presented: an identical frame writes nothing (counted in
`changes_skipped`), changed tiles go out through `kittyfb_present_damage()`,
and the first frame, a new size, a pending resize clear, or any other present
since the last call sends a full frame.

```c
for (;;) {
    draw_everything(rgba);
    kittyfb_present_changes(&session, rgba, width, height);
}
```

The session keeps one copy of the frame, freed by `kittyfb_stop()`. Like
damage presents the call is synchronous; make it from the thread that makes
the session's other presents.

## Resize handling

`kittyfb_check_resize()` re-reads the window size (a cheap ioctl; call it
once per frame) and re-derives the geometry. It returns true only when
the framebuffer pixel size changed - present at the new size from then
on. Any geometry change, including a centering-only change, schedules a
screen clear inside the next frame's synchronized update, so stale pixels
are wiped without an interleaved write.

A SIGWINCH handler that flags resizes is installed by default. It is
only a hint - detection works by polling - so applications that own
SIGWINCH can set `install_winch_handler = false` and optionally call
`kittyfb_notify_resize()` (async-signal-safe) from their handler.

## Shutdown and emergency restore

`kittyfb_suspend()` joins the presenter and restores the terminal but retains
the frame and encoder buffers at their high-water capacities. Call
`kittyfb_start()` after continuation; repeated job-control cycles then reuse
the large heap allocations. Shared-memory slots and their tmpfs objects are
released during suspension and recreated on the next start, which also
re-resolves changed transport options and environment. A final `kittyfb_stop()`
releases retained storage whether or not the session was restarted.

`kittyfb_stop()` joins the presenter thread, frees its buffers, and
restores the terminal: it ends any pending synchronized update *first*
(a truncated update would freeze the terminal), closes any half-written
graphics escape with an ST, deletes the session's two image ids - and
only those; deleting all images (`d=A`) would wipe images other programs
placed - then shows the cursor, leaves the alternate screen, and restores
termios and descriptor flags. Stop is safe to call twice, and the
session can be started again afterwards.

`kittyfb_emergency_restore()` is for fatal-signal handlers. It is
async-signal-safe: no locks, no join. It fences the presenter thread
through a `sig_atomic_t` flag so no further frame bytes interleave with
the restore, then writes one prebuilt restore sequence and restores
termios. Because the output descriptor is non-blocking for the whole
session, the signal path can never hang on a stalled connection. If the
process survives, a later `kittyfb_stop()` still reclaims the presenter
thread and its memory.

```c
static kittyfb_session session;

static void on_fatal_signal(int signal_number)
{
    kittyfb_emergency_restore(&session);
    _exit(128 + signal_number);
}
```

## Graphics probe

By default, start sends a 1x1 Kitty graphics query paired with a primary
device-attributes request. Graphics terminals answer the query; every
terminal answers the DA1, which bounds the wait on terminals that
silently ignore graphics escapes. When the terminal answers only the
DA1, `kittyfb_start()` fails with `errno = ENOTSUP` and restores
everything it changed - the deliberate behavior for unsupported
terminals, matching the game family this library was extracted from.
To run anyway (for example through a passthrough multiplexer), set
`options.probe_graphics = false` or the environment variable
`KITTYFB_SKIP_PROBE` (conventionally `KITTYFB_SKIP_PROBE=1`); frames are then
written blind. Probe reads use one monotonic deadline, so repeated signals do
not extend the configured timeout indefinitely.

## Diagnostics

`kittyfb_get_stats()` snapshots frames presented, encoded, and dropped; encode
failures; and damage/scroll presents, fallbacks, and bytes. When compression,
allocation, or the terminal write fails, the failure latches:
`kittyfb_present()` returns false from then on and `kittyfb_failed()` reports it,
so the application can exit its render loop instead of animating into a void.
The latch clears on the next start.

## Composing with kitty-input

This library pairs with
[`kitty-input`](https://github.com/itsmygithubacct/kitty-input) for input; its
low-level decoder lives in
[`third_party/kitty_keyboard`](https://github.com/itsmygithubacct/kitty-input/tree/main/third_party/kitty_keyboard).
The libraries share no state. Start `kitty-framebuffer` first: its probe reads
the graphics/DA1 responses from the input descriptor, and a keyboard decoder
reading concurrently would swallow them. (Alternatively set
`probe_graphics = false`.) Then start the keyboard layer with its
`make_raw` disabled, since this library already owns raw mode - and stop
it before `kittyfb_stop()`, so its mode pop happens inside the alternate
screen it was pushed on.

## Behavior contract

- One session owns the terminal; call the API from one thread (the
  presenter thread is internal). `kittyfb_emergency_restore()` is the
  only call safe from a signal handler.
- The output descriptor is `O_NONBLOCK` for the session's lifetime and
  every write is poll-based with a stall limit; original flags are
  restored on stop. Do not write to the descriptor yourself while a
  session is active.
- Raw mode is applied with `TCSAFLUSH`, discarding input typed before
  start.
- Image ids default to 1 and 2; configure `image_id_a`/`image_id_b` if
  the application places its own images.
- The API is pre-1.0 and may change between minor releases.

## Lineage

Extracted from the terminal presenter shared by the chess-bash /
terminal-lander family of games (github.com/itsmygithubacct), which
copy-pasted and independently hardened the same `term.c`. This library
consolidates that lineage and bakes in the fixes the forks accumulated:
the pending-buffer-only growth rule, the presenter fence with a
synchronized-update-first emergency restore, targeted image deletes, and
restartability after stop.
