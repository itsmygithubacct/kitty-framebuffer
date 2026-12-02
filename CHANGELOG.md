# Changelog

## 0.5.0 — Unreleased

- Add `kittyfb_present_changes()`: present a whole frame and let the library
  find what changed against the last one, in 64-pixel tiles. An identical frame
  writes nothing; changes go out as damage patches; anything else that
  presented in between, a resize, or a new size sends a full frame. In the
  benchmark an unchanged 640x360 frame costs 0.12 ms and a one-tile change
  0.42 ms, against 46-91 ms to resend it.
- Add `kittyfb_present_scroll()` for retained-image shifts. Kilix terminals use
  overlapping same-frame replacement composition and patch the exposed strips;
  standard terminals and unsafe or uneconomical states retain the full-frame
  fallback.
- Add `kittyfb_present_scroll_region()` so document/editor content can scroll
  inside a clipped viewport without shifting or retransmitting fixed chrome.
- Place framebuffer images below `INT32_MIN / 2`, underneath non-default cell
  backgrounds and terminal foreground UI, so Kilix's software mouse cursor
  remains visible over full-window graphics.
- Correct multi-chunk `a=f` continuations: repeat the action but not the image
  id, which Kitty rejects on continuation packets.
- Permit inline `a=f` damage patches after a full image was delivered through
  shared memory, retaining the cheapest transport for both update sizes.
- With shared memory active, send damage over 2.5% of the frame as a
  shared-memory frame instead of synchronous compressed patches. At 3816x2124
  a full shared-memory frame costs the caller about 22 ms, which the patch path
  exceeds at about 2.6% of the frame (35% inline was ~300 ms and 6.9 MB of
  escape stream per present).
- Add scroll presentation, fallback, byte, mixed-transport, and wire-protocol
  coverage.
- Publish shared-memory frames from the presenting caller: pixels are written
  once, straight into the slot object through its descriptor, instead of being
  staged in a pending buffer, re-copied, and mapped per frame. Shared-memory
  sessions no longer allocate the full-frame staging buffers; newest-frame-wins,
  saturation drops, and rollback semantics are unchanged.
- Detect consumed shared-memory slots with one fstat of the held descriptor
  instead of a per-slot shm_open probe on every publish.
- Assemble each damage or scroll burst — synchronized-update markers, compose,
  and every rect packet — into one buffer and issue a single write, with
  byte-identical wire output.
- Add `kittyfb_try_present_damage()`, a bounded damage present that returns
  busy instead of blocking behind an in-flight full-frame write, and document
  the synchronous forms' worst-case wait.

## 0.4.0 — Unreleased

- Add `kittyfb_present_damage()`, `kittyfb_rect`, and damage statistics for
  synchronous in-place edits of an existing Kitty image. This changes the
  public session/stat structure layout; rebuild dependent objects and libraries.
- Serialize damage and asynchronous full-frame encoding so scratch buffers,
  image state, and terminal protocol bytes cannot race or interleave.
- Emit protocol-complete animation continuation chunks and use root-frame
  replacement semantics for patches.
- Validate frame sizes, dimensions, rectangle arrays, damage totals, geometry
  arithmetic, and packet-growth calculations without overflow or impossible
  allocations.
- Fall back to a newest full frame when an edit cannot safely apply: a full frame
  is pending or in flight, a clear is pending, dimensions differ, damage is too
  large or scattered, or the active transport is shared memory.
- Coalesce cost-free overlapping/adjacent damage and assemble each rectangle's
  chunks into one write. Speed up RGB packing and the overflow-safe base64 loop.
- Roll back failed shared-memory publications, preserve pending resize clears
  across dropped frames, release shared-memory mappings during suspension, and
  re-resolve the transport on restart.
- Bound graphics probing with a monotonic deadline, preserve real probe I/O
  errors, and make stop/suspend buffer ownership race-free.
- Complete ordinary signal-handler and descriptor bookkeeping after an
  emergency restore even when no presenter thread or frame buffer was created.
- Add concurrency, protocol, overflow, fault-injection, lifecycle, and benchmark
  coverage.

## 0.3.0

- Add the bounded POSIX shared-memory frame transport and automatic local-inline
  transport selection.

## 0.2.0

- Add paired terminal control sequences, race-safe normal/emergency shutdown,
  restartable suspension with retained heap buffers, and minimum-preserving
  geometry.

## 0.1.0

- Initial C11 Kitty graphics framebuffer presenter with asynchronous
  newest-frame-wins encoding.
