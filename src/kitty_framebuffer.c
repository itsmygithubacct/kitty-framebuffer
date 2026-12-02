/*
 * Terminal framebuffer presenter for the Kitty graphics protocol.
 *
 * Frames are packed to RGB, zlib-compressed (o=z) and pushed with a=T
 * (transmit + display), chunked into 4 KB base64 payloads.  Two image ids
 * are used alternately: the new frame is transmitted and placed under one
 * id, then the previous frame's id is deleted.  Retransmitting a single
 * id would flicker - the terminal drops the old placement (blank screen)
 * before the replacement finishes decoding.  Each frame is additionally
 * wrapped in a DEC 2026 synchronized update so it applies atomically.
 *
 * Compression + base64 + the terminal write run on a presenter thread so
 * a slow-to-encode frame overlaps the caller's next frame instead of
 * stalling it; if the encoder is still busy when the next frame arrives,
 * the newest frame simply replaces the pending one (a dropped frame,
 * never a stall).
 *
 * Hardening notes carried over from the presenter's game lineage:
 *
 * - Only the pending buffer is ever grown by the caller; the presenter
 *   swaps buffers together with their capacities.  Growing the encode
 *   buffer from the caller would let realloc free the block the encoder
 *   is reading mid-frame.
 * - Every buffer growth goes through a temporary pointer so a failed
 *   realloc keeps the old block and the old capacity instead of leaking
 *   the block and freezing the picture.
 * - The emergency restore is async-signal-safe: it fences the presenter
 *   with a sig_atomic flag (a signal handler cannot join the thread),
 *   then writes one prebuilt sequence that ends the synchronized update
 *   FIRST - a truncated update would otherwise freeze the terminal - and
 *   deletes only this session's image ids.  A d=A delete would wipe
 *   every Kitty image in the terminal, including other programs'.
 * - The output descriptor is non-blocking with a poll-based write loop,
 *   so neither the presenter nor the signal path can hang on a stalled
 *   terminal connection.
 */

#include "kitty_framebuffer_internal.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <zlib.h>

/* Damage-present limits.  The fraction is where per-rect overhead and many
 * small zlib streams stop being cheaper than one clean frame; the rect cap
 * bounds the stack array and catches a caller handing over a scatter of
 * damage that is really a full repaint. */
#define KITTYFB_DAMAGE_FRACTION_NUMERATOR 7u
#define KITTYFB_DAMAGE_FRACTION_DENOMINATOR 20u
/* With shared memory active, a full frame costs the caller one copy into a
 * slot and sends a ~100-byte packet, while each patch is still packed,
 * compressed, base64-encoded and written through the PTY on the calling
 * thread.  Caller CPU for the two crosses at 2.2-2.6% of the frame from
 * 640x360 to 3816x2124 (bench: full-width bands against a consumed
 * t=s frame), so above 1/40 a shared-memory session sends the frame. */
#define KITTYFB_SHM_DAMAGE_FRACTION_NUMERATOR 1u
#define KITTYFB_SHM_DAMAGE_FRACTION_DENOMINATOR 40u
#define KITTYFB_DAMAGE_MAX_RECTS 64

/* The probe never places an image (a=q is query-only), so this id cannot
 * collide with anything the application shows. */
#define KITTYFB_PROBE_IMAGE_ID 31

/* A stalled non-blocking write polls in 50 ms slices; give up after this
 * many consecutive slices without progress. */
#define KITTYFB_WRITE_STALL_LIMIT 40

/* While the terminal still holds shared-memory frames, an idle presenter
 * wakes to reap the ones it has read, backing off from the first delay to
 * the last; once none are outstanding it sleeps until the next frame. */
#define KITTYFB_SHM_REAP_FIRST_MS 25L
#define KITTYFB_SHM_REAP_LAST_MS 1000L

static const char BASE64_TABLE[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/* One flag for the whole process: a signal handler cannot carry a session
 * pointer, and a session owns the terminal exclusively anyway. */
static volatile sig_atomic_t winch_flag;

/* Full-frame presentation happens on the presenter thread, while damage
 * presentation is synchronous on the caller.  Both paths share encoder
 * scratch and one output stream, so they must claim this serializer before
 * consuming a pending frame or editing the image already on screen.  Keeping
 * it private preserves the pre-1.0 public session layout and safely degrades
 * unusual multi-terminal processes to process-wide encode serialization. */
static pthread_mutex_t encode_lock = PTHREAD_MUTEX_INITIALIZER;

/* Dimensions of the last full frame completed under encode_lock.  The public
 * session has pending-frame dimensions but deliberately has no ABI room for a
 * second displayed-frame pair.  A single cache is safe for the documented
 * one-terminal session; a second simultaneous session merely forces damage to
 * fall back to a full frame when this cache names the other session. */
static const kittyfb_session *displayed_session;
static int displayed_width;
static int displayed_height;

static void handle_winch(int signal_number)
{
    (void)signal_number;
    winch_flag = 1;
}

void kittyfb_notify_resize(void)
{
    winch_flag = 1;
}

/* ------------------------------ pure parts ------------------------------ */

size_t kittyfb_base64_encode(const uint8_t *input, size_t length, char *output)
{
    size_t in = 0;
    size_t out = 0;
    const size_t complete_end = length - length % 3u;

    while (in < complete_end) {
        uint32_t value = ((uint32_t)input[in] << 16) |
                         ((uint32_t)input[in + 1] << 8) |
                         (uint32_t)input[in + 2];
        output[out++] = BASE64_TABLE[(value >> 18) & 63u];
        output[out++] = BASE64_TABLE[(value >> 12) & 63u];
        output[out++] = BASE64_TABLE[(value >> 6) & 63u];
        output[out++] = BASE64_TABLE[value & 63u];
        in += 3;
    }
    if (length - complete_end == 1u) {
        uint32_t value = (uint32_t)input[in] << 16;
        output[out++] = BASE64_TABLE[(value >> 18) & 63u];
        output[out++] = BASE64_TABLE[(value >> 12) & 63u];
        output[out++] = '=';
        output[out++] = '=';
    } else if (length - complete_end == 2u) {
        uint32_t value = ((uint32_t)input[in] << 16) |
                         ((uint32_t)input[in + 1] << 8);
        output[out++] = BASE64_TABLE[(value >> 18) & 63u];
        output[out++] = BASE64_TABLE[(value >> 12) & 63u];
        output[out++] = BASE64_TABLE[(value >> 6) & 63u];
        output[out++] = '=';
    }
    return out;
}

int kittyfb_snap_axis(int value, int cell, int minimum, int maximum)
{
    int64_t step;
    int64_t snapped;

    if (cell <= 0 || minimum <= 0 || maximum < minimum) {
        return 0;
    }
    if (value < minimum) {
        value = minimum;
    } else if (value > maximum) {
        value = maximum;
    }

    /* An odd cell dimension needs a two-cell step for an even pixel size. */
    step = (cell % 2 == 0) ? cell : (int64_t)cell * 2;
    snapped = ((int64_t)value / step) * step;
    if (snapped < minimum) {
        int64_t rounded_minimum =
            (((int64_t)minimum + step - 1) / step) * step;

        snapped = rounded_minimum <= maximum
            ? rounded_minimum
            : ((int64_t)maximum / step) * step;
    }
    if (snapped <= 0) {
        /* No cell-aligned value fits. Preserve the hard maximum bound. */
        snapped = (int64_t)maximum & ~INT64_C(1);
    }
    return (int)snapped;
}

bool kittyfb_derive_geometry(
    int columns,
    int rows,
    int xpixel,
    int ypixel,
    const kittyfb_options *options,
    kittyfb_geometry *out)
{
    if (options == NULL || out == NULL) {
        return false;
    }
    if (columns <= 0) {
        columns = 80;
    }
    if (rows <= 0) {
        rows = 24;
    }

    /* cell size in pixels; assume 9x18 if the terminal doesn't report it */
    int cell_width = xpixel > 0 ? xpixel / columns : 9;
    int cell_height = ypixel > 0 ? ypixel / rows : 18;
    if (cell_width <= 0) {
        cell_width = 9;
    }
    if (cell_height <= 0) {
        cell_height = 18;
    }

    /* leave one cell row free at the bottom so the shell prompt after
     * exit doesn't scroll the image */
    int grid_rows = rows > 1 ? rows - 1 : 1;
    int64_t available_width = (int64_t)columns * (int64_t)cell_width;
    int64_t available_height = (int64_t)grid_rows * (int64_t)cell_height;
    int width = available_width < options->min_width
                    ? options->min_width
                    : available_width > options->max_width
                          ? options->max_width
                          : (int)available_width;
    int height = available_height < options->min_height
                     ? options->min_height
                     : available_height > options->max_height
                           ? options->max_height
                           : (int)available_height;
    /* Snap to whole, even cell groups without crossing back below the
     * requested minimum. A minimum can encode a required integer scale,
     * so rounding below it is more harmful than covering one extra cell. */
    width = kittyfb_snap_axis(
        width, cell_width, options->min_width, options->max_width);
    height = kittyfb_snap_axis(
        height, cell_height, options->min_height, options->max_height);
    if (width <= 0 || height <= 0) {
        return false;
    }

    /* center the image instead of pinning it top-left */
    int image_columns = (int)(((int64_t)width + cell_width - 1) / cell_width);
    int image_rows = (int)(((int64_t)height + cell_height - 1) / cell_height);
    int origin_column = 1 + (columns - image_columns) / 2;
    int origin_row = 1 + (grid_rows - image_rows) / 2;
    if (origin_column < 1) {
        origin_column = 1;
    }
    if (origin_row < 1) {
        origin_row = 1;
    }

    out->width = width;
    out->height = height;
    out->cell_width = cell_width;
    out->cell_height = cell_height;
    out->origin_row = origin_row;
    out->origin_column = origin_column;
    return true;
}

size_t kittyfb_build_packet(
    char *output,
    size_t capacity,
    const char *payload,
    size_t payload_length,
    int new_id,
    int old_id,
    int width,
    int height,
    const char *origin,
    bool clear_first)
{
    char *at = output;
    size_t remaining = capacity;
    int printed;

    if (output == NULL || payload == NULL || payload_length == 0u ||
        origin == NULL ||
        new_id <= 0 || old_id <= 0 || width <= 0 || height <= 0) {
        return 0;
    }

    printed = snprintf(
        at,
        remaining,
        "\x1b[?2026h%s%s",
        clear_first ? "\x1b[2J" : "",
        origin);
    if (printed < 0 || (size_t)printed >= remaining) {
        return 0;
    }
    at += printed;
    remaining -= (size_t)printed;

    size_t offset = 0;
    bool first = true;
    while (offset < payload_length) {
        size_t count = payload_length - offset;
        if (count > KITTYFB_CHUNK_SIZE) {
            count = KITTYFB_CHUNK_SIZE;
        }
        int more = offset + count < payload_length ? 1 : 0;
        if (first) {
            printed = snprintf(
                at,
                remaining,
                "\x1b_Ga=T,f=24,i=%d,q=2,o=z,s=%d,v=%d,z=-1073741825,m=%d;",
                new_id,
                width,
                height,
                more);
            first = false;
        } else {
            printed = snprintf(at, remaining, "\x1b_Gm=%d;", more);
        }
        if (printed < 0 || (size_t)printed >= remaining) {
            return 0;
        }
        at += printed;
        remaining -= (size_t)printed;
        if (count + 2 > remaining) {
            return 0;
        }
        memcpy(at, payload + offset, count);
        at += count;
        *at++ = '\x1b';
        *at++ = '\\';
        remaining -= count + 2;
        offset += count;
    }

    /* d=I frees the old frame's pixel data in the terminal, not just the
     * placement, so terminal memory stays at two frames */
    printed = snprintf(
        at,
        remaining,
        "\x1b_Ga=d,d=I,i=%d,q=2\x1b\\\x1b[?2026l",
        old_id);
    if (printed < 0 || (size_t)printed >= remaining) {
        return 0;
    }
    at += printed;
    return (size_t)(at - output);
}

size_t kittyfb_build_shm_packet(
    char *output,
    size_t capacity,
    const char *shm_name,
    int new_id,
    int old_id,
    int width,
    int height,
    const char *origin,
    bool clear_first)
{
    char encoded[KITTYFB_SHM_NAME_MAX * 4 / 3 + 8];
    char *at = output;
    size_t remaining = capacity;
    size_t name_length;
    size_t encoded_length;
    int printed;

    if (output == NULL || shm_name == NULL || origin == NULL ||
        new_id <= 0 || old_id <= 0 || width <= 0 || height <= 0) {
        return 0;
    }
    name_length = strlen(shm_name);
    if (name_length == 0 || name_length >= KITTYFB_SHM_NAME_MAX) {
        return 0;
    }
    encoded_length = kittyfb_base64_encode(
        (const uint8_t *)shm_name, name_length, encoded);

    printed = snprintf(
        at,
        remaining,
        "\x1b[?2026h%s%s",
        clear_first ? "\x1b[2J" : "",
        origin);
    if (printed < 0 || (size_t)printed >= remaining) {
        return 0;
    }
    at += printed;
    remaining -= (size_t)printed;

    /* f=32: the object holds RGBA.  t=s: the payload is a name, not
     * pixels, so there is nothing to chunk and nothing to compress. */
    printed = snprintf(
        at,
        remaining,
        "\x1b_Ga=T,f=32,i=%d,q=2,t=s,s=%d,v=%d,z=-1073741825;%.*s\x1b\\",
        new_id,
        width,
        height,
        (int)encoded_length,
        encoded);
    if (printed < 0 || (size_t)printed >= remaining) {
        return 0;
    }
    at += printed;
    remaining -= (size_t)printed;

    printed = snprintf(
        at,
        remaining,
        "\x1b_Ga=d,d=I,i=%d,q=2\x1b\\\x1b[?2026l",
        old_id);
    if (printed < 0 || (size_t)printed >= remaining) {
        return 0;
    }
    at += printed;
    return (size_t)(at - output);
}

/* ------------------------------ small utils ----------------------------- */

/* A C object cannot usefully exceed PTRDIFF_MAX bytes even when SIZE_MAX is
 * larger.  Applying that bound before allocation also keeps hostile int-sized
 * dimensions out of zlib, mmap/ftruncate and pointer-offset arithmetic. */
static bool frame_byte_count(int width, int height, size_t *out)
{
    if (width <= 0 || height <= 0 || out == NULL ||
        (size_t)width > (size_t)PTRDIFF_MAX / 4u / (size_t)height) {
        return false;
    }
    *out = (size_t)width * (size_t)height * 4u;
    return true;
}

/* Growth always goes through a temporary so a failed realloc keeps the
 * old buffer and the old capacity: with "cap = n; p = realloc(p, cap)" a
 * single OOM left p == NULL while cap claimed the space existed, so every
 * later frame skipped the realloc and bailed - the picture froze forever
 * and the old block leaked. */
#if defined(__GNUC__) && !defined(__clang__) && __GNUC__ >= 10
/* GCC 12's analyzer can merge distinct session scratch fields across
 * successive realloc calls and report the successful moved result as leaked
 * on the impossible branch where that same result is NULL.  Keep ordinary
 * compiler warnings enabled and suppress only that modeled false positive in
 * these canonical temporary-pointer realloc helpers. */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wanalyzer-malloc-leak"
#endif

static bool
grow_bytes(uint8_t **buffer, size_t *capacity, size_t needed)
{
    if (needed > (size_t)PTRDIFF_MAX) {
        return false;
    }
    if (needed <= *capacity) {
        return true;
    }
    uint8_t *grown = realloc(*buffer, needed);
    if (grown != NULL) {
        *buffer = grown;
        *capacity = needed;
        return true;
    }
    return false;
}

static bool
grow_chars(char **buffer, size_t *capacity, size_t needed)
{
    if (needed > (size_t)PTRDIFF_MAX) {
        return false;
    }
    if (needed <= *capacity) {
        return true;
    }
    char *grown = realloc(*buffer, needed);
    if (grown != NULL) {
        *buffer = grown;
        *capacity = needed;
        return true;
    }
    return false;
}

#if defined(__GNUC__) && !defined(__clang__) && __GNUC__ >= 10
#pragma GCC diagnostic pop
#endif

/* Cancellable, poll-based write loop for the non-blocking output fd.
 * Returns false when fenced, cancelled, stalled out, or on error. */
static bool write_raw(kittyfb_session *session, const char *data, size_t size)
{
    size_t offset = 0;
    int stalled_polls = 0;

    while (offset < size) {
        if (__atomic_load_n(&session->presenter_disabled, __ATOMIC_ACQUIRE) ||
            __atomic_load_n(&session->write_cancel, __ATOMIC_ACQUIRE)) {
            return false;
        }
        ssize_t count = write(session->output_fd, data + offset, size - offset);
        if (count > 0) {
            offset += (size_t)count;
            session->partial_output = offset < size;
            stalled_polls = 0;
            continue;
        }
        if (count < 0 && errno == EINTR) {
            continue;
        }
        if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (++stalled_polls > KITTYFB_WRITE_STALL_LIMIT) {
                errno = ETIMEDOUT;
                return false;
            }
            struct pollfd descriptor = { session->output_fd, POLLOUT, 0 };
            int ready = poll(&descriptor, 1u, 50);
            if (ready < 0 && errno == EINTR) {
                /* Return to the outer loop so cancellation/fencing and the
                 * bounded stall counter are observed under signal traffic. */
                continue;
            }
            if (ready < 0) {
                return false;
            }
            if (ready > 0 &&
                (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                errno = EIO;
                return false;
            }
            continue;
        }
        if (count == 0) {
            errno = EIO;
        }
        return false;
    }
    return true;
}

/* tmux consumes bare graphics commands. Forward each complete APC through
 * its passthrough envelope, keeping ordinary terminal controls local. */
static bool write_all(kittyfb_session *session, const char *data, size_t size)
{
    const char *tmux = getenv("TMUX");
    if (tmux == NULL || *tmux == '\0') return write_raw(session, data, size);
    size_t start = 0;
    for (size_t i = 0; i + 2 < size; ++i) {
        if (memcmp(data + i, "\x1b_G", 3) != 0) continue;
        size_t end = i + 3;
        while (end + 1 < size && memcmp(data + end, "\x1b\\", 2) != 0) ++end;
        if (end + 1 >= size) break;
        if (!write_raw(session, data + start, i - start) ||
            !write_raw(session, "\x1bPtmux;\x1b", 8) ||
            !write_raw(session, data + i, end - i) ||
            !write_raw(session, "\x1b\x1b\\\x1b\\", 5)) {
            session->partial_output = true;
            return false;
        }
        start = end + 2;
        i = start - 1;
    }
    return write_raw(session, data + start, size - start);
}

static bool read_byte_timeout(int fd, unsigned char *byte, int timeout_ms)
{
    struct timespec deadline;
    bool polled_once = false;

    if (byte == NULL || timeout_ms < 0 ||
        clock_gettime(CLOCK_MONOTONIC, &deadline) != 0) {
        return false;
    }
    deadline.tv_sec += (time_t)(timeout_ms / 1000);
    deadline.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (deadline.tv_nsec >= 1000000000L) {
        deadline.tv_sec++;
        deadline.tv_nsec -= 1000000000L;
    }

    /* Retry across signal interruptions (SIGWINCH arrives continuously
     * while a window is dragged); an EINTR misread as a timeout would
     * truncate the probe response mid-parse.  Keep one monotonic deadline,
     * though, so signal traffic cannot restart the timeout indefinitely. */
    for (;;) {
        struct timespec now;
        struct pollfd descriptor = { fd, POLLIN, 0 };
        time_t seconds;
        long nanoseconds;
        int remaining;
        int ready;

        if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
            return false;
        }
        seconds = deadline.tv_sec - now.tv_sec;
        nanoseconds = deadline.tv_nsec - now.tv_nsec;
        if (nanoseconds < 0) {
            seconds--;
            nanoseconds += 1000000000L;
        }
        if (seconds < 0 || (seconds == 0 && nanoseconds <= 0)) {
            if (polled_once) {
                errno = ETIMEDOUT;
                return false;
            }
            remaining = 0;
        } else if (seconds >= (time_t)(INT_MAX / 1000)) {
            remaining = INT_MAX;
        } else {
            int64_t milliseconds = (int64_t)seconds * 1000 +
                ((int64_t)nanoseconds + 999999) / 1000000;
            remaining = milliseconds > INT_MAX
                ? INT_MAX
                : (int)milliseconds;
        }
        polled_once = true;
        ready = poll(&descriptor, 1u, remaining);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (ready == 0) {
            errno = ETIMEDOUT;
            return false;
        }
        if ((descriptor.revents & POLLIN) == 0) {
            errno = (descriptor.revents & POLLNVAL) != 0 ? EBADF : EIO;
            return false;
        }
        ssize_t count = read(fd, byte, 1u);
        if (count == 1) {
            return true;
        }
        if (count == 0) {
            errno = EIO;
            return false;
        }
        if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
            return false;
        }
    }
}

/* ---------------------------- options/session --------------------------- */

void kittyfb_options_init(kittyfb_options *options)
{
    if (options == NULL) {
        return;
    }
    options->manage_raw_mode = true;
    options->manage_alt_screen = true;
    options->hide_cursor = true;
    options->probe_graphics = true;
    options->install_winch_handler = true;
    options->probe_timeout_ms = 1000;
    options->enter_sequence = NULL;
    options->leave_sequence = NULL;
    options->min_width = 640;
    options->min_height = 400;
    options->max_width = 1600;
    options->max_height = 1000;
    options->image_id_a = 1;
    options->image_id_b = 2;
    options->zlib_level = 1;
    options->transport = KITTYFB_TRANSPORT_AUTO;
    options->shm_slots = 3;
}

void kittyfb_session_init(kittyfb_session *session)
{
    if (session == NULL) {
        return;
    }
    (void)memset(session, 0, sizeof(*session));
    session->input_fd = -1;
    session->output_fd = -1;
    session->saved_output_flags = -1;
    (void)pthread_mutex_init(&session->frame_lock, NULL);
    {
        pthread_condattr_t attributes;

        (void)pthread_condattr_init(&attributes);
        (void)pthread_condattr_setclock(&attributes, CLOCK_MONOTONIC);
        (void)pthread_cond_init(&session->frame_cond, &attributes);
        (void)pthread_condattr_destroy(&attributes);
    }
    (void)pthread_mutex_init(&session->output_lock, NULL);
}

int kittyfb_width(const kittyfb_session *session)
{
    return session != NULL ? session->width : 0;
}

int kittyfb_height(const kittyfb_session *session)
{
    return session != NULL ? session->height : 0;
}

int kittyfb_cell_width(const kittyfb_session *session)
{
    return session != NULL ? session->cell_width : 0;
}

int kittyfb_cell_height(const kittyfb_session *session)
{
    return session != NULL ? session->cell_height : 0;
}

int kittyfb_origin_x(const kittyfb_session *session)
{
    return session != NULL ? session->origin_x : 0;
}

int kittyfb_origin_y(const kittyfb_session *session)
{
    return session != NULL ? session->origin_y : 0;
}

bool kittyfb_failed(const kittyfb_session *session)
{
    bool failed;
    kittyfb_session *mutable_session;

    if (session == NULL) return false;
    /* Locking is logically const: it protects the snapshot without changing
     * the session's observable state. */
    mutable_session = (kittyfb_session *)session;
    pthread_mutex_lock(&mutable_session->frame_lock);
    failed = mutable_session->presenter_failed;
    pthread_mutex_unlock(&mutable_session->frame_lock);
    return failed;
}

void kittyfb_get_stats(kittyfb_session *session, kittyfb_stats *out)
{
    if (session == NULL || out == NULL) {
        return;
    }
    pthread_mutex_lock(&session->frame_lock);
    *out = session->stats;
    pthread_mutex_unlock(&session->frame_lock);
}

/* -------------------------- shared-memory ring -------------------------- */

/*
 * Slot names must be unique across concurrent sessions in this process
 * and across processes.  The pid and its namespace separate processes and
 * this counter separates sessions within one.  A name can still exist
 * already - a leaked object from a dead process whose pid was recycled,
 * or a writer that shares /dev/shm without being visible to us - and it
 * is never removed: creation moves on to a fresh serial instead.
 */
static unsigned shm_session_serial;

#define KITTYFB_SHM_NAME_ATTEMPTS 16

unsigned long kittyfb_pid_namespace(void)
{
    struct stat state;

    return stat("/proc/self/ns/pid", &state) == 0 ?
        (unsigned long)state.st_ino : 0ul;
}

static bool shm_slot_name(struct kittyfb_shm_slot *slot, unsigned serial,
                          int index, unsigned long pid_namespace)
{
    int printed = snprintf(slot->name, sizeof(slot->name),
                           "/kilix-fb-%ld-%u-%d-%lu",
                           (long)getpid(), serial, index, pid_namespace);

    return printed > 0 && (size_t)printed < sizeof(slot->name);
}

/* Create the slot's object, taking fresh names while one already exists. */
static int shm_slot_create(struct kittyfb_shm_slot *slot, int index)
{
    unsigned long pid_namespace = kittyfb_pid_namespace();

    for (int attempt = 0; attempt < KITTYFB_SHM_NAME_ATTEMPTS; attempt++) {
        int fd = shm_open(slot->name, O_RDWR | O_CREAT | O_EXCL, 0600);

        if (fd >= 0 || errno != EEXIST) return fd;
        if (!shm_slot_name(slot, __atomic_fetch_add(&shm_session_serial, 1u,
                                                    __ATOMIC_RELAXED),
                           index, pid_namespace)) {
            errno = ENAMETOOLONG;
            return -1;
        }
    }
    errno = EEXIST;
    return -1;
}

static void shm_slot_release(struct kittyfb_shm_slot *slot)
{
    if (slot->fd >= 0) {
        (void)close(slot->fd);
        slot->fd = -1;
    }
    slot->size = 0u;
    slot->busy = false;
    slot->queued = false;
}

/*
 * Free every slot the terminal has consumed.  Kitty unlinks a t=s object
 * as soon as it has read it, and the slot's own fd - held open for the
 * whole busy period - observes that as its link count dropping to zero.
 * One lookup-free fstat per slot replaces a shm_open/close pathname
 * probe, and unlike the name probe it cannot be confused by a recycled
 * name resolving to a newer object.  Linux link-count semantics for
 * shared memory are already relied on by kittyfb_reap_orphans().
 * Returns the number of free slots.
 */
static int shm_ring_reap(kittyfb_session *session)
{
    int free_count = 0;

    for (int index = 0; index < session->shm_slot_count; index++) {
        struct kittyfb_shm_slot *slot = &session->shm_slots[index];
        struct stat state;

        if (!slot->busy) {
            free_count++;
            continue;
        }
        if (fstat(slot->fd, &state) == 0 && state.st_nlink == 0) {
            shm_slot_release(slot);
            free_count++;
        }
        /* A surviving link means the object is still unread.  An fstat
         * error leaves the slot busy: it will be retried on the next
         * frame, and the ring degrades to fewer slots rather than
         * handing the terminal an object it may still be reading. */
    }
    return free_count;
}

/* Land the frame in the object with positioned writes.  On tmpfs a
 * full-page write allocates and fills each page in one pass, where a
 * memcpy into a fresh mapping first minor-faults the page in and zeroes
 * it before overwriting it - and the mapping itself would cost an
 * mmap/munmap pair per frame.  The held fd alone keeps the unlinked
 * object alive for the terminal. */
static bool shm_slot_store(int fd, const uint8_t *data, size_t size)
{
    size_t offset = 0u;

    while (offset < size) {
        uint8_t opaque[16384];
        size_t length = size - offset < sizeof opaque ? size - offset : sizeof opaque;
        memcpy(opaque, data + offset, length);
        for (size_t i = 3u - offset % 4u; i < length; i += 4u)
            opaque[i] = 255u;
        ssize_t count = pwrite(fd, opaque, length,
                               (off_t)offset);

        if (count > 0) {
            offset += (size_t)count;
            continue;
        }
        if (count < 0 && errno == EINTR) {
            continue;
        }
        return false;
    }
    return true;
}

/* Roll back a slot whose packet never completed.  Leaving its still-present
 * name marked busy would permanently shrink the ring because no terminal was
 * given a complete request that could unlink it. */
static void shm_slot_discard(struct kittyfb_shm_slot *slot)
{
    (void)shm_unlink(slot->name);
    shm_slot_release(slot);
}

/*
 * Hand the caller's frame straight to the ring; frame_lock must be held.
 * The pixels land in a slot object with one full-file write - the only
 * copy the transport makes.
 *
 * Preference order: overwrite the queued-but-unsent slot, dropping the
 * older frame exactly as the inline pending slot drops an undelivered
 * frame; otherwise fill a free slot; otherwise every slot is
 * terminal-owned and unread, and this frame is dropped (*dropped).
 * Returns false with *dropped clear only when the object could not be
 * created or written.
 */
static bool shm_enqueue_frame(
    kittyfb_session *session,
    const uint8_t *data,
    size_t size,
    int width,
    int height,
    bool *dropped)
{
    struct kittyfb_shm_slot *slot = NULL;

    *dropped = false;
    for (int index = 0; index < session->shm_slot_count; index++) {
        if (session->shm_slots[index].queued) {
            slot = &session->shm_slots[index];
            break;
        }
    }
    if (slot != NULL) {
        /* Replace the queued frame in place.  A failed shrink or store
         * leaves unknown bytes in the object, so the slot cannot stay
         * queued for the presenter; roll it back and report the failure. */
        if ((slot->size != size &&
             ftruncate(slot->fd, (off_t)size) != 0) ||
            !shm_slot_store(slot->fd, data, size)) {
            shm_slot_discard(slot);
            session->frame_pending = false;
            return false;
        }
        session->stats.frames_dropped++;
        slot->size = size;
        slot->width = width;
        slot->height = height;
        return true;
    }

    if (shm_ring_reap(session) > 0) {
        for (int index = 0; index < session->shm_slot_count; index++) {
            if (!session->shm_slots[index].busy) {
                slot = &session->shm_slots[index];
                break;
            }
        }
    }
    if (slot == NULL) {
        *dropped = true;
        return false;
    }

    int fd = shm_slot_create(slot, (int)(slot - session->shm_slots));
    if (fd < 0) {
        return false;
    }
    if (!shm_slot_store(fd, data, size)) {
        (void)close(fd);
        (void)shm_unlink(slot->name);
        return false;
    }

    slot->fd = fd;
    slot->size = size;
    slot->width = width;
    slot->height = height;
    slot->busy = true;
    slot->queued = true;
    return true;
}

static void shm_ring_destroy(kittyfb_session *session)
{
    if (session->shm_slots == NULL) {
        return;
    }
    for (int index = 0; index < session->shm_slot_count; index++) {
        struct kittyfb_shm_slot *slot = &session->shm_slots[index];
        /* Unlink unconditionally: a slot still in flight at teardown was
         * never read, and leaving it behind leaks a frame of tmpfs until
         * the next reboot. */
        (void)shm_unlink(slot->name);
        shm_slot_release(slot);
    }
    free(session->shm_slots);
    session->shm_slots = NULL;
    session->shm_slot_count = 0;
    session->shm_active = false;
}

/*
 * Allocate the ring and prove shared memory actually works by creating
 * and removing one object.  Returns false when the transport is
 * unavailable, which for AUTO means falling back to INLINE.
 */
static bool shm_ring_create(kittyfb_session *session, int slot_count)
{
    unsigned serial = __atomic_fetch_add(
        &shm_session_serial, 1u, __ATOMIC_RELAXED);
    unsigned long pid_namespace = kittyfb_pid_namespace();
    struct kittyfb_shm_slot *slots =
        calloc((size_t)slot_count, sizeof(*slots));

    if (slots == NULL) {
        return false;
    }
    for (int index = 0; index < slot_count; index++) {
        slots[index].fd = -1;
        if (!shm_slot_name(&slots[index], serial, index, pid_namespace)) {
            free(slots);
            return false;
        }
    }

    /* A probe is the only way to know shm_open() is usable here: it fails
     * on systems without /dev/shm mounted, and inside containers that
     * deny it, and neither is visible any other way. */
    int probe = shm_slot_create(&slots[0], 0);
    if (probe < 0) {
        free(slots);
        return false;
    }
    (void)close(probe);
    (void)shm_unlink(slots[0].name);

    session->shm_slots = slots;
    session->shm_slot_count = slot_count;
    return true;
}

/* Parse one unsigned decimal component no greater than maximum: digits
 * only, no sign or space. */
static bool parse_name_number(const char **cursor, unsigned long maximum,
                              unsigned long *value)
{
    const char *text = *cursor;
    unsigned long result = 0ul;

    if (*text < '0' || *text > '9') return false;
    while (*text >= '0' && *text <= '9') {
        unsigned long digit = (unsigned long)(*text - '0');

        if (result > (maximum - digit) / 10ul) return false;
        result = result * 10ul + digit;
        text++;
    }
    *cursor = text;
    *value = result;
    return true;
}

/* Accept exactly "kilix-fb-<pid>-<serial>-<slot>-<pid namespace>" as
 * shm_slot_name() writes it.  Older names without the namespace, and
 * anything else sharing the prefix, are not ours to judge. */
static bool parse_frame_name(const char *name, pid_t *owner,
                             unsigned long *pid_namespace)
{
    static const char prefix[] = "kilix-fb-";
    const char *cursor = name;
    unsigned long pid;
    unsigned long serial;
    unsigned long slot;

    if (strncmp(cursor, prefix, sizeof(prefix) - 1u) != 0) return false;
    cursor += sizeof(prefix) - 1u;
    if (!parse_name_number(&cursor, (unsigned long)INT_MAX, &pid) ||
        pid == 0ul || *cursor++ != '-' ||
        !parse_name_number(&cursor, (unsigned long)UINT_MAX, &serial) ||
        *cursor++ != '-' ||
        !parse_name_number(&cursor,
                           (unsigned long)(KITTYFB_SHM_SLOTS_MAX - 1),
                           &slot) ||
        *cursor++ != '-' ||
        !parse_name_number(&cursor, ULONG_MAX, pid_namespace) ||
        *pid_namespace == 0ul || *cursor != '\0') {
        return false;
    }
    (void)serial;
    (void)slot;
    *owner = (pid_t)pid;
    return true;
}

/*
 * Best-effort cleanup of objects left behind by a process that died
 * without unwinding - a SIGKILL, or a crash before kittyfb_stop().  The
 * emergency restore deliberately does not do this: it is async-signal
 * safe and unlinking a slot array in a signal handler is not worth the
 * risk, so the names carry the owning pid instead and a later run
 * reclaims them.
 *
 * Only well-formed frame names from this PID namespace whose pid no
 * longer exists are removed: a pid means nothing in another namespace
 * that shares /dev/shm, so a running session's frames are never pulled
 * out from under it.  Names without a namespace, from before it was
 * recorded, are left alone.  Linux exposes shared memory as a directory;
 * elsewhere this does nothing, which is correct rather than merely
 * tolerable - the leak is bounded by shm_slots frames per crashed process
 * and tmpfs is cleared on reboot.
 */
int kittyfb_reap_orphans(void)
{
    unsigned long own_namespace = kittyfb_pid_namespace();
    DIR *directory;
    struct dirent *entry;
    int reaped = 0;

    if (own_namespace == 0ul) {
        return 0;
    }
    directory = opendir("/dev/shm");
    if (directory == NULL) {
        return 0;
    }
    while ((entry = readdir(directory)) != NULL) {
        char name[KITTYFB_SHM_NAME_MAX];
        unsigned long pid_namespace;
        pid_t owner;
        int printed;

        if (!parse_frame_name(entry->d_name, &owner, &pid_namespace) ||
            pid_namespace != own_namespace) {
            continue;
        }
        /* ESRCH is the only answer that proves the owner is gone.  EPERM
         * means a live process this user may not signal. */
        if (kill(owner, 0) == 0 || errno != ESRCH) {
            continue;
        }
        printed = snprintf(name, sizeof(name), "/%s", entry->d_name);
        if (printed < 0 || (size_t)printed >= sizeof(name)) {
            continue;
        }
        if (shm_unlink(name) == 0) {
            reaped++;
        }
    }
    (void)closedir(directory);
    return reaped;
}

/* ------------------------------- encoding ------------------------------- */

/* Runs on the presenter thread, or on the caller when thread creation
 * failed; either way it is the only user of the encoder scratch. */
/*
 * Write the ~100-byte t=s packet naming an already-filled slot; the
 * shared-memory transport has no alpha strip and no compression, because
 * neither byte saving buys anything once the pixels stop travelling down
 * the terminal connection.  encode_lock must be held (packet scratch and
 * shown_image_id); frame_lock must not be.  The caller owns the slot's
 * ring state and rolls it back when this fails.
 */
static bool shm_emit_slot(
    kittyfb_session *session,
    const struct kittyfb_shm_slot *slot,
    int width,
    int height,
    const char *origin,
    bool clear_first)
{
    if (__atomic_load_n(&session->write_cancel, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&session->presenter_disabled, __ATOMIC_ACQUIRE)) {
        return false;
    }

    int new_id = session->shown_image_id == session->options.image_id_a
                     ? session->options.image_id_b
                     : session->options.image_id_a;

    size_t packet_needed = KITTYFB_SHM_NAME_MAX * 2u + 512u;
    if (!grow_chars(&session->packet_buffer, &session->packet_capacity,
                    packet_needed)) {
        return false;
    }
    size_t packet_length = kittyfb_build_shm_packet(
        session->packet_buffer,
        session->packet_capacity,
        slot->name,
        new_id,
        session->shown_image_id,
        width,
        height,
        origin,
        clear_first);
    if (packet_length == 0) {
        return false;
    }

    /* Re-check the fence right before the write: if a restore raced in
     * after the top check, this frame's packet must not go out at all. */
    if (__atomic_load_n(&session->presenter_disabled, __ATOMIC_ACQUIRE)) {
        return false;
    }
    if (!write_all(session, session->packet_buffer, packet_length)) {
        return false;
    }
    session->shown_image_id = new_id;
    return true;
}

/* Source and destination are distinct session/caller buffers.  Expressing
 * that contract lets optimizing compilers vectorize the 4-byte to 3-byte
 * shuffle instead of guarding a hot full-frame loop for hypothetical alias. */
static void pack_rgb(
    const uint8_t *restrict rgba,
    uint8_t *restrict rgb,
    size_t pixels)
{
    while (pixels >= 4u) {
        rgb[0] = rgba[0];
        rgb[1] = rgba[1];
        rgb[2] = rgba[2];
        rgb[3] = rgba[4];
        rgb[4] = rgba[5];
        rgb[5] = rgba[6];
        rgb[6] = rgba[8];
        rgb[7] = rgba[9];
        rgb[8] = rgba[10];
        rgb[9] = rgba[12];
        rgb[10] = rgba[13];
        rgb[11] = rgba[14];
        rgba += 16;
        rgb += 12;
        pixels -= 4u;
    }
    while (pixels != 0u) {
        rgb[0] = rgba[0];
        rgb[1] = rgba[1];
        rgb[2] = rgba[2];
        rgba += 4;
        rgb += 3;
        --pixels;
    }
}

static bool encode_and_write(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height,
    const char *origin,
    bool clear_first)
{
    size_t rgba_length;

    /* A signal-time restore has fenced the presenter: emit nothing. */
    if (__atomic_load_n(&session->presenter_disabled, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&session->write_cancel, __ATOMIC_ACQUIRE)) {
        return false;
    }
    if (rgba == NULL || !frame_byte_count(width, height, &rgba_length)) {
        return false;
    }

    /* strip the (ignored) alpha channel: 25% less data to compress,
     * encode and push down the terminal connection every frame */
    size_t pixels = rgba_length / 4u;
    size_t raw_length = pixels * 3u;
    if (!grow_bytes(&session->rgb_buffer, &session->rgb_capacity, raw_length)) {
        return false;
    }
    pack_rgb(rgba, session->rgb_buffer, pixels);
    if (__atomic_load_n(&session->write_cancel, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&session->presenter_disabled, __ATOMIC_ACQUIRE)) {
        return false;
    }

    size_t z_needed = (size_t)compressBound((uLong)raw_length);
    if (z_needed > SIZE_MAX - 2u) {
        return false;
    }
    size_t base64_groups = (z_needed + 2u) / 3u;
    if (base64_groups > (SIZE_MAX - 1u) / 4u) {
        return false;
    }
    size_t base64_needed = base64_groups * 4u + 1u;
    if (base64_needed > SIZE_MAX - 512u) {
        return false;
    }
    size_t chunk_count = base64_needed / KITTYFB_CHUNK_SIZE + 1u;
    if (chunk_count > (SIZE_MAX - base64_needed - 512u) / 96u) {
        return false;
    }
    size_t packet_needed = base64_needed + chunk_count * 96u + 512u;
    if (!grow_bytes(&session->z_buffer, &session->z_capacity, z_needed) ||
        !grow_chars(&session->b64_buffer, &session->b64_capacity,
                    base64_needed) ||
        !grow_chars(&session->packet_buffer, &session->packet_capacity,
                    packet_needed)) {
        return false;
    }

    uLongf z_length = (uLongf)z_needed;
    if (compress2(session->z_buffer, &z_length, session->rgb_buffer,
                  (uLong)raw_length, session->options.zlib_level) != Z_OK) {
        return false;
    }

    size_t base64_length = kittyfb_base64_encode(
        session->z_buffer,
        (size_t)z_length,
        session->b64_buffer);

    /* Double buffer: transmit the new frame under the id NOT currently
     * on screen, then delete the old id.  Inside a synchronized update
     * the swap is atomic, so the screen never shows a half-drawn or
     * blank state. */
    int new_id = session->shown_image_id == session->options.image_id_a
                     ? session->options.image_id_b
                     : session->options.image_id_a;

    size_t packet_length = kittyfb_build_packet(
        session->packet_buffer,
        session->packet_capacity,
        session->b64_buffer,
        base64_length,
        new_id,
        session->shown_image_id,
        width,
        height,
        origin,
        clear_first);
    if (packet_length == 0) {
        return false;
    }

    /* Re-check the fence right before the write: if a restore raced in
     * after the top check, this frame's packet must not go out at all. */
    if (__atomic_load_n(&session->presenter_disabled, __ATOMIC_ACQUIRE)) {
        return false;
    }
    if (!write_all(session, session->packet_buffer, packet_length)) {
        return false;
    }
    session->shown_image_id = new_id;
    return true;
}

/* --------------------------- presenter thread --------------------------- */

/*
 * Book-keep one full-frame attempt; frame_lock must be held.  Success
 * records the encoded frame and makes it the damage-patch target; failure
 * hands a consumed clear back to the next frame that actually reaches the
 * screen.  A dropped frame (saturated shared-memory ring) is the same
 * bargain the pending slot makes and must not latch.
 *
 * The presenter treats a cancelled or fenced write as shutdown noise and
 * also stops its own loop when latching; the synchronous fallback runs on
 * the caller with no thread to stop, and latches unconditionally so the
 * caller's failed present is never silently forgotten.
 */
static void record_frame_outcome(
    kittyfb_session *session,
    bool encoded,
    bool dropped,
    bool clear_first,
    int width,
    int height,
    bool from_presenter)
{
    if (encoded) {
        session->stats.frames_encoded++;
        displayed_session = session;
        displayed_width = width;
        displayed_height = height;
        return;
    }
    /* A clear belongs to the next frame that actually reaches the
     * screen.  Keep it pending across a saturated SHM ring or an
     * encode/write failure instead of silently consuming it. */
    if (clear_first) {
        session->clear_pending = true;
    }
    if (dropped) {
        session->stats.frames_dropped++;
        return;
    }
    if (from_presenter &&
        (__atomic_load_n(&session->write_cancel, __ATOMIC_ACQUIRE) ||
         __atomic_load_n(&session->presenter_disabled, __ATOMIC_ACQUIRE))) {
        /* A cancelled or fenced write is shutdown noise, not a failure. */
        return;
    }
    session->stats.encode_failures++;
    session->presenter_failed = true;
    if (from_presenter) {
        session->presenter_running = false;
    }
}

/*
 * Claim the queued shared-memory slot and put its packet on the wire;
 * encode_lock must be held, frame_lock must not be.  Clearing `queued`
 * under frame_lock is the claim: from that moment no newer frame may
 * overwrite the slot, because its name is about to reach the terminal.
 * A packet that never completes is rolled back so the ring keeps its
 * width - no terminal received a request that could unlink the slot.
 */
static bool shm_present_queued(kittyfb_session *session, bool from_presenter)
{
    struct kittyfb_shm_slot *slot = NULL;
    char origin[sizeof(session->origin_sequence)];
    int width;
    int height;
    bool clear_first;
    bool ok;

    pthread_mutex_lock(&session->frame_lock);
    for (int index = 0; index < session->shm_slot_count; index++) {
        if (session->shm_slots[index].queued) {
            slot = &session->shm_slots[index];
            break;
        }
    }
    if (slot == NULL) {
        session->frame_pending = false;
        pthread_mutex_unlock(&session->frame_lock);
        return true;
    }
    slot->queued = false;
    width = slot->width;
    height = slot->height;
    memcpy(origin, session->origin_sequence, sizeof(origin));
    clear_first = session->clear_pending;
    session->clear_pending = false;
    session->frame_pending = false;
    pthread_mutex_unlock(&session->frame_lock);

    /* Nothing else may write to the terminal while the packet goes out:
     * a damage patch landing inside it would interleave escape
     * sequences. */
    pthread_mutex_lock(&session->output_lock);
    ok = shm_emit_slot(session, slot, width, height, origin, clear_first);
    pthread_mutex_unlock(&session->output_lock);

    pthread_mutex_lock(&session->frame_lock);
    if (!ok) {
        shm_slot_discard(slot);
    }
    record_frame_outcome(session, ok, false, clear_first, width, height,
                         from_presenter);
    pthread_mutex_unlock(&session->frame_lock);
    return ok;
}

/* frame_lock must be held.  Reaps read slots; true while any remain with
 * the terminal. */
static bool shm_frames_outstanding(kittyfb_session *session)
{
    return session->shm_active && session->shm_slots != NULL &&
           shm_ring_reap(session) < session->shm_slot_count;
}

/* frame_lock must be held.  Sleep until a frame is pending or the
 * presenter stops, reaping consumed shared-memory frames meanwhile so an
 * idle view does not pin their tmpfs pages. */
static void presenter_wait(kittyfb_session *session)
{
    long delay_ms = KITTYFB_SHM_REAP_FIRST_MS;

    while (!session->frame_pending && session->presenter_running) {
        struct timespec deadline;

        if (!shm_frames_outstanding(session) ||
            clock_gettime(CLOCK_MONOTONIC, &deadline) != 0) {
            pthread_cond_wait(&session->frame_cond, &session->frame_lock);
            delay_ms = KITTYFB_SHM_REAP_FIRST_MS;
            continue;
        }
        deadline.tv_sec += delay_ms / 1000L;
        deadline.tv_nsec += (delay_ms % 1000L) * 1000000L;
        if (deadline.tv_nsec >= 1000000000L) {
            deadline.tv_sec++;
            deadline.tv_nsec -= 1000000000L;
        }
        if (pthread_cond_timedwait(&session->frame_cond, &session->frame_lock,
                                   &deadline) == ETIMEDOUT &&
            delay_ms < KITTYFB_SHM_REAP_LAST_MS) {
            delay_ms = delay_ms * 2L < KITTYFB_SHM_REAP_LAST_MS ?
                delay_ms * 2L : KITTYFB_SHM_REAP_LAST_MS;
        }
    }
}

static void *presenter_main(void *opaque)
{
    kittyfb_session *session = opaque;

    for (;;) {
        pthread_mutex_lock(&session->frame_lock);
        presenter_wait(session);
        if (!session->presenter_running) {
            pthread_mutex_unlock(&session->frame_lock);
            break;
        }
        pthread_mutex_unlock(&session->frame_lock);

        /* Claim the shared encoder/output before consuming the pending slot.
         * A damage call that wins this race can see frame_pending and safely
         * replace it with a complete newest frame instead of patching the
         * older image underneath an in-flight transmission. */
        pthread_mutex_lock(&encode_lock);
        pthread_mutex_lock(&session->frame_lock);
        if (!session->presenter_running) {
            pthread_mutex_unlock(&session->frame_lock);
            pthread_mutex_unlock(&encode_lock);
            break;
        }
        if (!session->frame_pending) {
            pthread_mutex_unlock(&session->frame_lock);
            pthread_mutex_unlock(&encode_lock);
            continue;
        }
        if (session->shm_active) {
            /* The caller already filled a slot; only the packet write is
             * left, and it needs no staging buffers. */
            pthread_mutex_unlock(&session->frame_lock);
            (void)shm_present_queued(session, true);
            pthread_mutex_lock(&session->frame_lock);
            bool still_running = session->presenter_running;
            pthread_mutex_unlock(&session->frame_lock);
            pthread_mutex_unlock(&encode_lock);
            if (!still_running) {
                break;
            }
            continue;
        }
        /* Swap buffers together with their capacities: the caller keeps
         * writing new frames into pending_buffer while this one encodes
         * from encode_buffer.  The caller only ever grows the pending
         * buffer, so the block being encoded can never be reallocated
         * out from under the encoder. */
        uint8_t *swap_buffer = session->pending_buffer;
        session->pending_buffer = session->encode_buffer;
        session->encode_buffer = swap_buffer;
        size_t swap_capacity = session->pending_capacity;
        session->pending_capacity = session->encode_capacity;
        session->encode_capacity = swap_capacity;
        int width = session->frame_width;
        int height = session->frame_height;
        char origin[sizeof(session->origin_sequence)];
        memcpy(origin, session->origin_sequence, sizeof(origin));
        bool clear_first = session->clear_pending;
        session->clear_pending = false;
        session->frame_pending = false;
        pthread_mutex_unlock(&session->frame_lock);

        /* Nothing else may write to the terminal while this frame goes
         * out: a damage patch landing between two of its writes would
         * interleave escape sequences. */
        pthread_mutex_lock(&session->output_lock);
        bool encoded = encode_and_write(
            session,
            session->encode_buffer,
            width,
            height,
            origin,
            clear_first);
        pthread_mutex_unlock(&session->output_lock);

        pthread_mutex_lock(&session->frame_lock);
        record_frame_outcome(session, encoded, false, clear_first,
                             width, height, true);
        bool keep_running = session->presenter_running;
        pthread_mutex_unlock(&session->frame_lock);
        pthread_mutex_unlock(&encode_lock);
        if (!keep_running) {
            break;
        }
    }
    return NULL;
}

/* *frame_dropped reports a frame accepted but never shown because every
 * shared-memory slot was still terminal-owned. */
static bool present_frame(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height,
    bool *frame_dropped)
{
    size_t needed;

    *frame_dropped = false;

    if (session == NULL || !session->active || rgba == NULL ||
        !frame_byte_count(width, height, &needed)) {
        return false;
    }

    (void)__atomic_fetch_add(&session->present_serial, 1u, __ATOMIC_RELAXED);
    pthread_mutex_lock(&session->frame_lock);
    if (session->presenter_failed ||
        (session->presenter_started && !session->presenter_running)) {
        pthread_mutex_unlock(&session->frame_lock);
        return false;
    }
    /* Only the pending buffer may be grown here: the presenter could be
     * mid-encode on encode_buffer and realloc would free it under its
     * feet.  The capacities travel with the buffers through the swap.
     * A shared-memory session publishes straight into a slot object and
     * needs neither staging buffer at all. */
    if (!session->shm_active &&
        !grow_bytes(&session->pending_buffer, &session->pending_capacity,
                    needed)) {
        pthread_mutex_unlock(&session->frame_lock);
        return false;
    }
    bool synchronous = false;
    if (!session->presenter_started) {
        session->presenter_running = true;
        if (pthread_create(&session->presenter_thread, NULL, presenter_main,
                           session) != 0) {
            /* Synchronous fallback; thread creation is retried on the
             * next present. */
            session->presenter_running = false;
            synchronous = true;
        } else {
            session->presenter_started = true;
        }
    }

    if (session->shm_active) {
        /* Publish from here: reap and fill a slot with the caller's own
         * pixels, and leave the presenter only the ~100-byte packet.
         * The frame never passes through a staging buffer, so the
         * transport costs one copy - into the slot object - instead of
         * two plus a fresh mapping per frame. */
        bool dropped = false;

        if (!shm_enqueue_frame(session, rgba, needed, width, height,
                               &dropped)) {
            if (dropped) {
                /* Every slot is terminal-owned and unread.  Dropping the
                 * newest frame is the same bargain the pending slot
                 * makes: a slow terminal costs frames, never a stall. */
                session->stats.frames_presented++;
                session->stats.frames_dropped++;
                pthread_mutex_unlock(&session->frame_lock);
                *frame_dropped = true;
                return true;
            }
            session->stats.encode_failures++;
            session->presenter_failed = true;
            pthread_mutex_unlock(&session->frame_lock);
            return false;
        }
        session->frame_pending = true;
        session->stats.frames_presented++;
        if (!synchronous) {
            pthread_cond_signal(&session->frame_cond);
            pthread_mutex_unlock(&session->frame_lock);
            return true;
        }
        pthread_mutex_unlock(&session->frame_lock);
        pthread_mutex_lock(&encode_lock);
        bool emitted = shm_present_queued(session, false);
        pthread_mutex_unlock(&encode_lock);
        return emitted;
    }

    if (synchronous) {
        char origin[sizeof(session->origin_sequence)];
        memcpy(origin, session->origin_sequence, sizeof(origin));
        bool clear_first = session->clear_pending;
        session->clear_pending = false;
        session->stats.frames_presented++;
        pthread_mutex_unlock(&session->frame_lock);
        pthread_mutex_lock(&encode_lock);
        pthread_mutex_lock(&session->output_lock);
        bool encoded = encode_and_write(
            session, rgba, width, height, origin, clear_first);
        pthread_mutex_unlock(&session->output_lock);
        pthread_mutex_lock(&session->frame_lock);
        record_frame_outcome(session, encoded, false, clear_first,
                             width, height, false);
        pthread_mutex_unlock(&session->frame_lock);
        pthread_mutex_unlock(&encode_lock);
        return encoded;
    }

    /* overwriting an undelivered frame = dropping it in favor of this one */
    if (session->frame_pending) {
        session->stats.frames_dropped++;
    }
    memcpy(session->pending_buffer, rgba, needed);
    session->frame_width = width;
    session->frame_height = height;
    session->frame_pending = true;
    session->stats.frames_presented++;
    pthread_cond_signal(&session->frame_cond);
    pthread_mutex_unlock(&session->frame_lock);
    return true;
}

bool kittyfb_present(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height)
{
    bool dropped;

    return present_frame(session, rgba, width, height, &dropped);
}

/* Join the presenter.  Suspension retains high-water buffers so a
 * stop/start job-control cycle does not churn multi-megabyte allocations;
 * final shutdown releases them.  Safe when the thread was never started. */
static void presenter_shutdown(
    kittyfb_session *session,
    bool release_buffers)
{
    __atomic_store_n(&session->write_cancel, 1, __ATOMIC_RELEASE);
    pthread_mutex_lock(&session->frame_lock);
    bool must_join = session->presenter_started;
    session->presenter_running = false;
    session->frame_pending = false;
    pthread_cond_broadcast(&session->frame_cond);
    pthread_mutex_unlock(&session->frame_lock);
    if (must_join) {
        pthread_join(session->presenter_thread, NULL);
    }

    pthread_mutex_lock(&session->frame_lock);
    session->presenter_started = false;
    if (release_buffers) {
        free(session->pending_buffer);
        free(session->encode_buffer);
        session->pending_buffer = NULL;
        session->encode_buffer = NULL;
        session->pending_capacity = 0;
        session->encode_capacity = 0;
        free(session->rgb_buffer);
        free(session->z_buffer);
        free(session->b64_buffer);
        free(session->packet_buffer);
        free(session->changes_frame);
        session->changes_frame = NULL;
        session->changes_capacity = 0;
        session->changes_width = session->changes_height = 0;
        session->rgb_buffer = NULL;
        session->z_buffer = NULL;
        session->b64_buffer = NULL;
        session->packet_buffer = NULL;
        session->rgb_capacity = 0;
        session->z_capacity = 0;
        session->b64_capacity = 0;
        session->packet_capacity = 0;
    }
    /* A suspended process may remain stopped indefinitely; do not pin unread
     * multi-megabyte tmpfs objects during that time.  Heap encoder buffers
     * retain the expensive high-water allocations, while start cheaply
     * resolves a fresh ring and honors any changed transport options. */
    shm_ring_destroy(session);
    pthread_mutex_unlock(&session->frame_lock);
    __atomic_store_n(&session->write_cancel, 0, __ATOMIC_RELEASE);
}

/* ------------------------------- lifecycle ------------------------------ */

/* Ask the terminal whether it speaks the Kitty graphics protocol: a 1x1
 * query image followed by a primary device-attributes request.  Graphics
 * terminals answer the APC query; every terminal answers the DA1, which
 * bounds the wait on terminals that silently ignore APCs. */
typedef enum probe_result {
    PROBE_ERROR = -1,
    PROBE_UNSUPPORTED = 0,
    PROBE_SUPPORTED = 1
} probe_result;

static probe_result probe_for_graphics(kittyfb_session *session)
{
    char query[80];
    char expected[24];
    char response[512];
    size_t length = 0;
    bool graphics = false;
    bool da_complete = false;

    int printed = snprintf(
        query,
        sizeof(query),
        "\x1b_Gi=%d,a=q,t=d,f=24,s=1,v=1;AAAA\x1b\\\x1b[c",
        KITTYFB_PROBE_IMAGE_ID);
    if (printed < 0 || (size_t)printed >= sizeof(query)) {
        errno = EOVERFLOW;
        return PROBE_ERROR;
    }
    if (!write_all(session, query, (size_t)printed)) {
        return PROBE_ERROR;
    }
    printed = snprintf(
        expected,
        sizeof(expected),
        "\x1b_Gi=%d;OK\x1b\\",
        KITTYFB_PROBE_IMAGE_ID);
    if (printed < 0 || (size_t)printed >= sizeof(expected)) {
        errno = EOVERFLOW;
        return PROBE_ERROR;
    }

    while (length + 1 < sizeof(response)) {
        unsigned char byte;
        /* Give the first byte a generous window so a high-latency
         * connection to a fully capable terminal is not misjudged as
         * lacking graphics support; once bytes flow they arrive fast. */
        int wait_ms = length == 0 ? session->options.probe_timeout_ms : 250;
        if (!read_byte_timeout(session->input_fd, &byte, wait_ms)) {
            break;
        }
        response[length++] = (char)byte;
        response[length] = '\0';
        if (strstr(response, expected) != NULL) {
            graphics = true;
        }
        /* primary DA reply terminator */
        if (byte == 'c' && strstr(response, "\x1b[?") != NULL) {
            da_complete = true;
            break;
        }
    }
    if (graphics) {
        return PROBE_SUPPORTED;
    }
    if (da_complete || errno == ETIMEDOUT) {
        return PROBE_UNSUPPORTED;
    }
    if (length + 1u >= sizeof(response)) {
        errno = EOVERFLOW;
    }
    return PROBE_ERROR;
}

static bool validate_options(const kittyfb_options *options)
{
    size_t maximum_frame_bytes;
    bool enter_valid = options->enter_sequence == NULL ||
        memchr(options->enter_sequence, '\0',
               KITTYFB_CONTROL_SEQUENCE_MAX + 1u) != NULL;
    bool leave_valid = options->leave_sequence == NULL ||
        memchr(options->leave_sequence, '\0',
               KITTYFB_CONTROL_SEQUENCE_MAX + 1u) != NULL;
    return options->min_width > 0 && options->min_height > 0 &&
           options->min_width <= options->max_width &&
           options->min_height <= options->max_height &&
           options->image_id_a > 0 && options->image_id_b > 0 &&
           options->image_id_a != options->image_id_b &&
           options->zlib_level >= -1 && options->zlib_level <= 9 &&
           options->probe_timeout_ms >= 0 &&
           options->transport >= KITTYFB_TRANSPORT_AUTO &&
           options->transport <= KITTYFB_TRANSPORT_SHM &&
           options->shm_slots >= 1 &&
           options->shm_slots <= KITTYFB_SHM_SLOTS_MAX &&
           enter_valid && leave_valid &&
           frame_byte_count(options->max_width, options->max_height,
                            &maximum_frame_bytes);
}

/*
 * Decide the transport once, here, rather than per frame: a per-frame
 * decision is a per-frame syscall and a session whose behavior changes
 * under the caller.
 *
 * tmux disqualifies shared memory even when shm_open() works, because
 * tmux forwards the escape to a terminal that need not share this
 * process's /dev/shm - and a name it cannot open is a blank screen, not
 * a degraded one.  An explicit KITTYFB_TRANSPORT_SHM still honors the
 * caller's choice; only AUTO declines.
 */
static void resolve_transport(kittyfb_session *session)
{
    kittyfb_transport requested = session->options.transport;
    const char *override = getenv("KITTYFB_TRANSPORT");

    /* An environment override makes both paths reachable in a real
     * terminal without rebuilding the application, which is the only way
     * to check the one the application did not choose. */
    if (override != NULL) {
        if (strcmp(override, "inline") == 0) {
            requested = KITTYFB_TRANSPORT_INLINE;
        } else if (strcmp(override, "shm") == 0) {
            requested = KITTYFB_TRANSPORT_SHM;
        } else if (strcmp(override, "auto") == 0) {
            requested = KITTYFB_TRANSPORT_AUTO;
        }
    }

    session->shm_active = false;
    if (requested == KITTYFB_TRANSPORT_INLINE) {
        return;
    }
    if (requested == KITTYFB_TRANSPORT_AUTO) {
        const char *tmux = getenv("TMUX");
        if ((tmux != NULL && tmux[0] != '\0') || getenv("SSH_CONNECTION") || getenv("SSH_TTY")) {
            return;
        }
    }
    if (shm_ring_create(session, session->options.shm_slots)) {
        session->shm_active = true;
    }
    /* An explicit SHM request that cannot be honored falls back to
     * inline rather than failing the start: a working picture beats a
     * refused session, and kittyfb_active_transport() reports it. */
}

kittyfb_transport kittyfb_active_transport(const kittyfb_session *session)
{
    if (session == NULL || !session->shm_active) {
        return KITTYFB_TRANSPORT_INLINE;
    }
    return KITTYFB_TRANSPORT_SHM;
}

static bool build_emergency_sequence(kittyfb_session *session)
{
    /* End the synchronized update FIRST: the presenter's packet begins
     * with ?2026h, and a signal that truncated the packet before its
     * closing ?2026l would leave the terminal frozen, swallowing the
     * rest of this restore.  The ST then closes any half-written APC,
     * and the second ?2026l covers the case where the first one was
     * consumed as APC payload.  Deletes target only this session's two
     * image ids. */
    int printed = snprintf(
        session->emergency,
        sizeof(session->emergency),
        "\x1b[?2026l\x1b\\"
        "\x1b_Ga=d,d=i,i=%d,q=2\x1b\\"
        "\x1b_Ga=d,d=i,i=%d,q=2\x1b\\"
        "\x1b[?2026l%s%s%s",
        session->options.image_id_a,
        session->options.image_id_b,
        session->options.leave_sequence != NULL
            ? session->options.leave_sequence : "",
        session->options.hide_cursor ? "\x1b[?25h" : "",
        session->options.manage_alt_screen ? "\x1b[?1049l" : "");
    if (printed < 0 || (size_t)printed >= sizeof(session->emergency)) {
        return false;
    }
    session->emergency_length = (size_t)printed;
    return true;
}

static void finish_partial_output(kittyfb_session *session)
{
    if (session->partial_output) {
        (void)write_raw(session, "\x1b\\", 2);
        session->partial_output = false;
    }
}

/* Ordinary teardown runs with the presenter joined, so it knows whether a
 * graphics string was left open.  Send ST only then: the emergency
 * sequence's unconditional ST is for signal time, where that is unknown.
 * Its layout is "\x1b[?2026l" "\x1b\\" followed by the rest. */
static void write_restore_sequence(kittyfb_session *session)
{
    static const size_t end_sync = sizeof("\x1b[?2026l") - 1u;
    static const size_t prefix = end_sync + 2u;

    if (session->emergency_length <= prefix) return;
    finish_partial_output(session);
    (void)write_all(session, session->emergency, end_sync);
    (void)write_all(session, session->emergency + prefix,
                    session->emergency_length - prefix);
}

static void set_geometry(kittyfb_session *session, const kittyfb_geometry *g)
{
    session->width = g->width;
    session->height = g->height;
    session->cell_width = g->cell_width;
    session->cell_height = g->cell_height;
    /* The placement is a cursor position, in cells.  Anything that has to
     * relate terminal pixel coordinates to frame pixel coordinates - a
     * mouse, most obviously - needs it as pixels, and deriving it from
     * the escape sequence is not something a caller should be doing. */
    session->origin_x = (g->origin_column - 1) * g->cell_width;
    session->origin_y = (g->origin_row - 1) * g->cell_height;
    (void)snprintf(
        session->origin_sequence,
        sizeof(session->origin_sequence),
        "\x1b[%d;%dH",
        g->origin_row,
        g->origin_column);
}

int kittyfb_start(
    kittyfb_session *session,
    int input_fd,
    int output_fd,
    const kittyfb_options *options)
{
    kittyfb_options defaults;
    struct winsize window;
    kittyfb_geometry geometry;
    char setup[32];
    int printed;
    int failure;
    bool setup_started = false;

    if (session == NULL || input_fd < 0 || output_fd < 0) {
        errno = EINVAL;
        return -1;
    }
    if (session->active || session->presenter_started) {
        errno = EBUSY;
        return -1;
    }
    if (options == NULL) {
        kittyfb_options_init(&defaults);
        options = &defaults;
    }
    if (!validate_options(options)) {
        errno = EINVAL;
        return -1;
    }
    if (!isatty(output_fd)) {
        errno = ENOTTY;
        return -1;
    }
    if ((options->manage_raw_mode || options->probe_graphics) &&
        !isatty(input_fd)) {
        errno = ENOTTY;
        return -1;
    }

    session->options = *options;
    session->input_fd = input_fd;
    session->output_fd = output_fd;

    if (ioctl(output_fd, TIOCGWINSZ, &window) != 0) {
        return -1;
    }
    if (!kittyfb_derive_geometry(window.ws_col, window.ws_row,
                                 window.ws_xpixel, window.ws_ypixel,
                                 &session->options, &geometry)) {
        errno = ERANGE;
        return -1;
    }
    set_geometry(session, &geometry);
    if (!build_emergency_sequence(session)) {
        errno = EOVERFLOW;
        return -1;
    }

    /* Reset every one-shot guard: a second start after stop must work,
     * and a latched claim or fence from the previous run must not
     * swallow this run's shutdown. */
    session->shutdown_claimed = 0;
    __atomic_store_n(&session->presenter_disabled, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&session->write_cancel, 0, __ATOMIC_RELEASE);
    session->presenter_started = false;
    session->presenter_running = false;
    session->presenter_failed = false;
    session->frame_pending = false;
    session->clear_pending = false;
    session->partial_output = false;
    /* Start clears the screen: the retained comparison frame is no longer
     * what is shown, so the first change-aware present must be full. */
    session->changes_width = session->changes_height = 0;
    session->shown_image_id = session->options.image_id_b;
    session->termios_saved = false;
    session->winch_handler_installed = false;
    session->output_flags_saved = false;
    (void)memset(&session->stats, 0, sizeof(session->stats));
    winch_flag = 0;

    /* Rings are cheap metadata around potentially large in-flight objects.
     * Re-resolve on every start so suspend does not pin tmpfs and changed
     * transport options or environment are honored on resume. */
    shm_ring_destroy(session);
    resolve_transport(session);

    /* Non-blocking output: neither the presenter nor the async-signal
     * restore may ever hang on a stalled terminal connection. */
    int flags = fcntl(output_fd, F_GETFL);
    if (flags < 0) {
        goto fail;
    }
    session->saved_output_flags = flags;
    session->output_flags_saved = true;
    if ((flags & O_NONBLOCK) == 0 &&
        fcntl(output_fd, F_SETFL, flags | O_NONBLOCK) != 0) {
        goto fail;
    }

    if (session->options.manage_raw_mode) {
        if (tcgetattr(input_fd, &session->saved_termios) != 0) {
            goto fail;
        }
        session->termios_saved = true;
        struct termios raw = session->saved_termios;
        raw.c_lflag &= (tcflag_t)~(ECHO | ICANON | ISIG | IEXTEN);
        raw.c_iflag &= (tcflag_t)~(IXON | ICRNL | BRKINT | INPCK | ISTRIP);
        raw.c_oflag &= (tcflag_t)~OPOST;
        raw.c_cflag |= CS8;
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        if (tcsetattr(input_fd, TCSAFLUSH, &raw) != 0) {
            session->termios_saved = false;
            goto fail;
        }
    }

    if (session->options.probe_graphics &&
        getenv("KITTYFB_SKIP_PROBE") == NULL) {
        probe_result probe = probe_for_graphics(session);

        if (probe != PROBE_SUPPORTED) {
            if (probe == PROBE_UNSUPPORTED) {
                errno = ENOTSUP;
            }
            goto fail;
        }
    }

    session->winch_handler_installed = false;
    if (session->options.install_winch_handler) {
        struct sigaction action;
        (void)memset(&action, 0, sizeof(action));
        action.sa_handler = handle_winch;
        (void)sigemptyset(&action.sa_mask);
        action.sa_flags = SA_RESTART;
        if (sigaction(SIGWINCH, &action, &session->saved_winch_action) == 0) {
            session->winch_handler_installed = true;
        }
    }

    /* alt screen, hide cursor, clear */
    printed = snprintf(
        setup,
        sizeof(setup),
        "%s%s\x1b[2J\x1b[H",
        session->options.manage_alt_screen ? "\x1b[?1049h" : "",
        session->options.hide_cursor ? "\x1b[?25l" : "");
    setup_started = true;
    if (printed < 0 || (size_t)printed >= sizeof(setup) ||
        !write_all(session, setup, (size_t)printed)) {
        goto fail;
    }
    if (session->options.enter_sequence != NULL &&
        !write_all(session, session->options.enter_sequence,
                   strlen(session->options.enter_sequence))) {
        goto fail;
    }

    session->active = 1;
    return 0;

fail:
    failure = errno;
    if (setup_started) write_restore_sequence(session);
    if (session->winch_handler_installed) {
        (void)sigaction(SIGWINCH, &session->saved_winch_action, NULL);
        session->winch_handler_installed = false;
    }
    if (session->termios_saved) {
        (void)tcsetattr(input_fd, TCSAFLUSH, &session->saved_termios);
        session->termios_saved = false;
    }
    if (session->output_flags_saved) {
        (void)fcntl(output_fd, F_SETFL, session->saved_output_flags);
        session->output_flags_saved = false;
    }
    shm_ring_destroy(session);
    /* The descriptors go back to the caller, who may close or reuse them:
     * a later emergency restore must not write to them. */
    session->emergency_length = 0;
    session->input_fd = -1;
    session->output_fd = -1;
    errno = failure;
    return -1;
}

bool kittyfb_check_resize(kittyfb_session *session, int *width, int *height)
{
    struct winsize window;
    kittyfb_geometry geometry;
    char origin[sizeof(session->origin_sequence)];

    if (session == NULL || !session->active) {
        return false;
    }
    /* Consume the SIGWINCH hint, but measure regardless: the polled
     * TIOCGWINSZ catches resizes even when the signal was missed or the
     * handler was never installed. */
    winch_flag = 0;
    if (ioctl(session->output_fd, TIOCGWINSZ, &window) != 0) {
        return false;
    }
    if (!kittyfb_derive_geometry(window.ws_col, window.ws_row,
                                 window.ws_xpixel, window.ws_ypixel,
                                 &session->options, &geometry)) {
        return false;
    }
    int printed = snprintf(
        origin,
        sizeof(origin),
        "\x1b[%d;%dH",
        geometry.origin_row,
        geometry.origin_column);
    if (printed < 0 || (size_t)printed >= sizeof(origin)) {
        return false;
    }

    pthread_mutex_lock(&session->frame_lock);
    bool size_changed = geometry.width != session->width ||
                        geometry.height != session->height;
    bool anything_changed =
        size_changed ||
        geometry.cell_width != session->cell_width ||
        geometry.cell_height != session->cell_height ||
        strcmp(origin, session->origin_sequence) != 0;
    if (anything_changed) {
        set_geometry(session, &geometry);
        /* The presenter wipes stale cells inside its next synchronized
         * update; clearing here would interleave with an in-flight
         * frame write. */
        session->clear_pending = true;
    }
    pthread_mutex_unlock(&session->frame_lock);

    if (size_changed) {
        if (width != NULL) {
            *width = geometry.width;
        }
        if (height != NULL) {
            *height = geometry.height;
        }
    }
    return size_changed;
}

/* One-shot guard shared by the normal and signal-handler restore paths. */
static bool claim_shutdown(kittyfb_session *session)
{
    return !__sync_lock_test_and_set(&session->shutdown_claimed, 1);
}

static void restore_process_state(kittyfb_session *session)
{
    if (session->termios_saved) {
        (void)tcsetattr(session->input_fd, TCSAFLUSH,
                        &session->saved_termios);
        session->termios_saved = false;
    }
    if (session->output_flags_saved) {
        (void)fcntl(session->output_fd, F_SETFL,
                    session->saved_output_flags);
        session->output_flags_saved = false;
    }
    if (session->winch_handler_installed) {
        (void)sigaction(SIGWINCH, &session->saved_winch_action, NULL);
        session->winch_handler_installed = false;
    }
}

void kittyfb_quiesce(kittyfb_session *session)
{
    if (session && session->active) {
        presenter_shutdown(session, false);
        finish_partial_output(session);
    }
}

static void restore_terminal(kittyfb_session *session)
{
    write_restore_sequence(session);
    restore_process_state(session);
}

void kittyfb_stop(kittyfb_session *session)
{
    bool restore;
    bool retained;

    if (session == NULL) {
        return;
    }
    /* The signal-safe emergency path restores the OS state but deliberately
     * leaves ordinary bookkeeping intact.  Even when no frame was ever
     * presented (and therefore no presenter or retained buffer exists), a
     * later stop must clear that bookkeeping, restore SIGWINCH, and reapply
     * descriptor/termios state after any outer lifecycle layer unwinds. */
    restore = session->active || session->presenter_started ||
        session->termios_saved || session->output_flags_saved ||
        session->winch_handler_installed;
    retained = false;
    if (!restore) {
        /* The presenter swaps these pointers while holding frame_lock.  They
         * need not be sampled at all for an active session, and a suspended
         * session is inspected under the same lock before deciding whether
         * final cleanup is needed. */
        pthread_mutex_lock(&session->frame_lock);
        retained =
            session->pending_buffer != NULL ||
            session->encode_buffer != NULL ||
            session->rgb_buffer != NULL ||
            session->z_buffer != NULL ||
            session->b64_buffer != NULL ||
            session->packet_buffer != NULL ||
            session->shm_slots != NULL;
        pthread_mutex_unlock(&session->frame_lock);
    }
    if (!restore && !retained) return;
    /* Stop the presenter first so no frame write interleaves with the
     * restore sequence.  This also reclaims the thread and buffers after
     * an emergency restore already released the terminal. */
    presenter_shutdown(session, true);
    if (restore) {
        if (claim_shutdown(session)) {
            restore_terminal(session);
        } else {
            /* The signal-safe path cannot clear ordinary bool bookkeeping or
             * restore the process's previous SIGWINCH disposition.  Retry the
             * idempotent OS-state restoration here without emitting the
             * terminal escape sequence a second time. */
            restore_process_state(session);
        }
    }
    session->active = 0;
}

void kittyfb_suspend(kittyfb_session *session)
{
    if (session == NULL ||
        (!session->active && !session->presenter_started)) {
        return;
    }
    presenter_shutdown(session, false);
    if (claim_shutdown(session)) {
        restore_terminal(session);
    } else {
        restore_process_state(session);
    }
    session->active = 0;
}

void kittyfb_emergency_restore(kittyfb_session *session)
{
    if (session == NULL) {
        return;
    }
    /* Fence the presenter first (an async-signal-safe flag write): the
     * thread cannot be joined from a signal handler, so this stops it
     * emitting bytes that would interleave with the restore below. */
    __atomic_store_n(&session->presenter_disabled, 1, __ATOMIC_RELEASE);
    if (!claim_shutdown(session)) {
        return;
    }
    /* write, tcsetattr, fcntl and sigaction are async-signal-safe; the
     * output descriptor is non-blocking, so nothing here can hang. */
    if (session->emergency_length > 0) {
        (void)write(session->output_fd, session->emergency,
                    session->emergency_length);
    }
    if (session->termios_saved) {
        (void)tcsetattr(session->input_fd, TCSAFLUSH,
                        &session->saved_termios);
    }
    if (session->output_flags_saved) {
        (void)fcntl(session->output_fd, F_SETFL,
                    session->saved_output_flags);
    }
    session->active = 0;
}

/* ------------------------------ damage ---------------------------------- */

/*
 * Patch the image already on screen instead of re-sending it.
 *
 * kittyfb_present() alternates two image ids and transmits every pixel,
 * which is right for video and wrong for an editor: moving a pointer
 * changes a few hundred pixels, and a full 1080p frame is ~1.5 MB of
 * escape stream per motion event.  kitty's a=f edits the root frame of an
 * existing image in place at an x/y offset, so the wire cost follows the
 * damage.
 *
 * Deliberately synchronous, unlike kittyfb_present().  The presenter
 * thread keeps only the newest pending frame and drops the rest, which is
 * correct for video - a dropped frame is one the viewer never needed - and
 * corrupting for patches, because each one carries only its own
 * rectangles.  A dropped patch leaves that region wrong on screen until
 * something else happens to redraw it.  Patches are small, so writing
 * them on the calling thread costs little and cannot drop.
 */

static bool damage_rect_valid(const kittyfb_rect *rect, int width, int height,
                              kittyfb_rect *clamped)
{
    kittyfb_rect out = *rect;

    if (out.x0 < 0) { out.x0 = 0; }
    if (out.y0 < 0) { out.y0 = 0; }
    if (out.x1 > width) { out.x1 = width; }
    if (out.y1 > height) { out.y1 = height; }
    /* Empty or inverted is skipped rather than rejected: a caller
     * computing damage from geometry should not have to special-case the
     * frame edges. */
    if (out.x1 <= out.x0 || out.y1 <= out.y0) {
        return false;
    }
    *clamped = out;
    return true;
}

static size_t damage_rect_area(const kittyfb_rect *rect)
{
    return (size_t)(rect->x1 - rect->x0) *
           (size_t)(rect->y1 - rect->y0);
}

/* Merge overlap/adjacency only when the bounding rectangle sends no more
 * pixels than the two streams it replaces.  The complete frame is available,
 * so including the unchanged pixels between partially overlapping rects is
 * correct, but it is not automatically cheaper. */
static bool merge_damage_rects(
    const kittyfb_rect *a,
    const kittyfb_rect *b,
    kittyfb_rect *merged)
{
    kittyfb_rect out;

    if (a->x1 < b->x0 || b->x1 < a->x0 ||
        a->y1 < b->y0 || b->y1 < a->y0) {
        return false;
    }
    out.x0 = a->x0 < b->x0 ? a->x0 : b->x0;
    out.y0 = a->y0 < b->y0 ? a->y0 : b->y0;
    out.x1 = a->x1 > b->x1 ? a->x1 : b->x1;
    out.y1 = a->y1 > b->y1 ? a->y1 : b->y1;
    if (damage_rect_area(&out) >
        damage_rect_area(a) + damage_rect_area(b)) {
        return false;
    }
    *merged = out;
    return true;
}

static size_t collect_damage_rects(
    const kittyfb_rect *rects,
    size_t rect_count,
    int width,
    int height,
    kittyfb_rect *clamped,
    bool *too_many_rects,
    size_t *damaged_pixels)
{
    size_t usable = 0u;
    const size_t total_pixels = (size_t)width * (size_t)height;

    *too_many_rects = rect_count > KITTYFB_DAMAGE_MAX_RECTS;
    *damaged_pixels = 0u;
    for (size_t i = 0u; i < rect_count && !*too_many_rects; i++) {
        kittyfb_rect fixed;

        if (!damage_rect_valid(&rects[i], width, height, &fixed)) {
            continue;
        }
        for (;;) {
            bool merged = false;

            for (size_t prior = 0u; prior < usable; ++prior) {
                kittyfb_rect combined;

                if (merge_damage_rects(&fixed, &clamped[prior], &combined)) {
                    fixed = combined;
                    clamped[prior] = clamped[--usable];
                    merged = true;
                    break;
                }
            }
            if (!merged) {
                break;
            }
        }
        clamped[usable++] = fixed;
    }
    for (size_t i = 0u; i < usable; ++i) {
        const size_t area = damage_rect_area(&clamped[i]);

        /* Rectangles whose bounding box was not cheap enough to merge can
         * still overlap. Count conservatively and saturate instead of
         * wrapping into a patch-fast path. */
        *damaged_pixels = area >= total_pixels - *damaged_pixels
                              ? total_pixels
                              : *damaged_pixels + area;
    }
    return usable;
}

/* The damaged-pixel budget below which patching beats one clean frame on
 * the session's transport, computed without overflowing the
 * total * numerator product.  shm_active is fixed for the session's run. */
static size_t damage_budget(const kittyfb_session *session,
                            size_t total_pixels)
{
    const size_t numerator = session->shm_active
                                 ? KITTYFB_SHM_DAMAGE_FRACTION_NUMERATOR
                                 : KITTYFB_DAMAGE_FRACTION_NUMERATOR;
    const size_t denominator = session->shm_active
                                   ? KITTYFB_SHM_DAMAGE_FRACTION_DENOMINATOR
                                   : KITTYFB_DAMAGE_FRACTION_DENOMINATOR;

    return (total_pixels / denominator) * numerator +
           ((total_pixels % denominator) * numerator) / denominator;
}

/*
 * Fall back when patching cannot help or cannot work; frame_lock must be
 * held.
 *
 *   - nothing on screen yet, so there is no frame to edit.
 *     shown_image_id is pre-seeded at start, so it cannot distinguish
 *     "nothing presented yet" - only a completed encode can;
 *   - a frame is already queued.  Patching now would put newer
 *     pixels on screen and then let the older frame overwrite them,
 *     and the screen would stay wrong until something else changed.
 *     Replacing that frame instead is the same newest-wins bargain
 *     the pending slot already makes;
 *   - too much changed, where per-rect overhead and many small zlib
 *     streams cost more than one clean frame on this transport
 *     (see damage_budget).
 *
 * Falling back rather than refusing is what lets a caller use this
 * unconditionally instead of reasoning about when it pays.  A damage call
 * treats an empty usable set as "nothing changed" before ever locking;
 * a scroll still has its compose to place, so its caller passes
 * empty_set_falls_back.
 */
static bool patch_needs_full_frame(
    const kittyfb_session *session,
    int width,
    int height,
    size_t damaged_pixels,
    size_t damage_limit,
    bool too_many_rects,
    size_t usable,
    bool empty_set_falls_back)
{
    return session->stats.frames_encoded == 0u ||
           session->shown_image_id == 0 ||
           session->frame_pending || session->clear_pending ||
           displayed_session != session || displayed_width != width ||
           displayed_height != height ||
           damaged_pixels > damage_limit || too_many_rects ||
           (empty_set_falls_back && usable == 0u) ||
           usable >= KITTYFB_DAMAGE_MAX_RECTS;
}

/*
 * Book-keep one synchronous patch/scroll burst and report its result.
 * Success feeds the caller's own present/byte counters, including the DEC
 * synchronized-update begin/end around the graphics packets, so the byte
 * counter describes all bytes the burst emitted.  Failure latches unless
 * the write was cancelled or fenced (shutdown noise), and wakes the
 * presenter so it observes the stop.
 */
static bool finish_patch_burst(
    kittyfb_session *session,
    bool ok,
    uint64_t *presents,
    uint64_t *byte_total,
    size_t bytes)
{
    pthread_mutex_lock(&session->frame_lock);
    if (ok) {
        (*presents)++;
        *byte_total += bytes + 16u;
    } else if (!__atomic_load_n(&session->write_cancel, __ATOMIC_ACQUIRE) &&
               !__atomic_load_n(&session->presenter_disabled,
                                __ATOMIC_ACQUIRE)) {
        session->stats.encode_failures++;
        session->presenter_failed = true;
        session->presenter_running = false;
        pthread_cond_broadcast(&session->frame_cond);
    }
    pthread_mutex_unlock(&session->frame_lock);
    return ok;
}

/* Append raw bytes to the packet buffer at *length, growing it as needed. */
static bool append_packet_bytes(
    kittyfb_session *session,
    const char *data,
    size_t size,
    size_t *length)
{
    if (size > SIZE_MAX - *length ||
        !grow_chars(&session->packet_buffer, &session->packet_capacity,
                    *length + size)) {
        return false;
    }
    memcpy(session->packet_buffer + *length, data, size);
    *length += size;
    return true;
}

/* One a=f packet for one rectangle - RGB, zlib, base64, chunked -
 * appended to the packet buffer at *packet_length so a whole burst
 * accumulates into one contiguous write. */
static bool append_damage_rect(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    const kittyfb_rect *rect,
    int image_id,
    size_t *packet_length)
{
    const int rect_width = rect->x1 - rect->x0;
    const int rect_height = rect->y1 - rect->y0;
    const size_t pixels = (size_t)rect_width * (size_t)rect_height;
    const size_t rgb_length = pixels * 3u;
    uLongf z_length;
    size_t encoded_length;
    size_t needed;

    if (!grow_bytes(&session->rgb_buffer, &session->rgb_capacity, rgb_length)) {
        return false;
    }
    /* Strip alpha while copying the sub-rectangle out of the full frame:
     * one pass, and 25% less to compress. */
    {
        uint8_t *out = session->rgb_buffer;

        for (int y = rect->y0; y < rect->y1; y++) {
            const uint8_t *row = rgba + ((size_t)y * (size_t)width +
                                         (size_t)rect->x0) * 4u;
            pack_rgb(row, out, (size_t)rect_width);
            out += (size_t)rect_width * 3u;
        }
    }

    z_length = compressBound((uLong)rgb_length);
    if (!grow_bytes(&session->z_buffer, &session->z_capacity,
                    (size_t)z_length)) {
        return false;
    }
    if (compress2(session->z_buffer, &z_length, session->rgb_buffer,
                  (uLong)rgb_length, session->options.zlib_level) != Z_OK) {
        return false;
    }

    if ((size_t)z_length > SIZE_MAX - 2u) {
        return false;
    }
    needed = ((size_t)z_length + 2u) / 3u;
    if (needed > (SIZE_MAX - 1u) / 4u) {
        return false;
    }
    needed = needed * 4u + 1u;
    if (!grow_chars(&session->b64_buffer, &session->b64_capacity,
                    needed)) {
        return false;
    }
    encoded_length = kittyfb_base64_encode(
        session->z_buffer, (size_t)z_length, session->b64_buffer);

    /* Build the rect's chunks contiguously rather than issuing three
     * syscalls per 4 KiB chunk.  Animation-frame continuations must repeat
     * a=f, but the protocol permits only a=f, m, and optional q after the
     * first chunk.  In particular, repeating the image id aborts the load. */
    {
        size_t chunk_count =
            (encoded_length - 1u) / KITTYFB_CHUNK_SIZE + 1u;
        size_t packet_needed;
        char *at;
        size_t remaining;
        size_t offset = 0u;
        bool first = true;

        if (chunk_count == 0u ||
            chunk_count > (SIZE_MAX - encoded_length) / 194u) {
            return false;
        }
        packet_needed = encoded_length + chunk_count * 194u;
        if (packet_needed > SIZE_MAX - *packet_length ||
            !grow_chars(&session->packet_buffer, &session->packet_capacity,
                        *packet_length + packet_needed)) {
            return false;
        }
        at = session->packet_buffer + *packet_length;
        remaining = session->packet_capacity - *packet_length;

        while (offset < encoded_length) {
            size_t count = encoded_length - offset;
            int more;
            int printed;

            if (count > KITTYFB_CHUNK_SIZE) {
                count = KITTYFB_CHUNK_SIZE;
            }
            more = offset + count < encoded_length ? 1 : 0;
            if (first) {
                printed = snprintf(
                    at, remaining,
                    "\x1b_Ga=f,i=%d,r=1,X=1,q=2,f=24,o=z,x=%d,y=%d,s=%d,v=%d,m=%d;",
                    image_id, rect->x0, rect->y0, rect_width, rect_height,
                    more);
                first = false;
            } else {
                printed = snprintf(
                    at, remaining, "\x1b_Ga=f,q=2,m=%d;", more);
            }
            if (printed < 0 || (size_t)printed >= remaining) {
                return false;
            }
            at += printed;
            remaining -= (size_t)printed;
            if (count > remaining || remaining - count < 2u) {
                return false;
            }
            memcpy(at, session->b64_buffer + offset, count);
            at += count;
            *at++ = '\x1b';
            *at++ = '\\';
            remaining -= count + 2u;
            offset += count;
        }
        *packet_length =
            (size_t)(at - session->packet_buffer);
    }
    return true;
}

static kittyfb_present_result present_damage_run(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height,
    const kittyfb_rect *rects,
    size_t rect_count,
    bool wait,
    bool *dropped)
{
    kittyfb_rect clamped[KITTYFB_DAMAGE_MAX_RECTS];
    size_t usable = 0u;
    size_t damaged_pixels = 0u;
    size_t rgba_length;
    size_t damage_limit;
    int image_id;
    bool fallback;
    bool too_many_rects;
    size_t bytes = 0u;
    bool ok = true;

    if (session == NULL || !session->active || rgba == NULL ||
        !frame_byte_count(width, height, &rgba_length)) {
        return KITTYFB_PRESENT_ERROR;
    }
    if (rect_count == 0u) {
        return KITTYFB_PRESENT_OK;   /* nothing changed; not an error */
    }
    if (rects == NULL) {
        return KITTYFB_PRESENT_ERROR;
    }
    (void)__atomic_fetch_add(&session->present_serial, 1u, __ATOMIC_RELAXED);
    damage_limit = damage_budget(session, rgba_length / 4u);
    usable = collect_damage_rects(rects, rect_count, width, height, clamped,
                                  &too_many_rects, &damaged_pixels);
    if (usable == 0u && !too_many_rects) {
        return KITTYFB_PRESENT_OK;
    }

    /*
     * Claim the process-wide encoder before consuming a pending frame or
     * editing the displayed image.  The per-session output lock then covers
     * the complete escape-stream burst, preserving the later main-branch
     * guarantee that a synchronous patch cannot splice into a full frame.
     *
     * Both full-frame paths take the locks in this order.  Owning them also
     * makes frame_pending a reliable answer to whether an older frame is
     * queued or in flight.
     *
     * A bounded caller declines to wait here: the serializer may be held
     * across a full-frame encode and a stalled terminal write, and BUSY
     * lets it coalesce and retry instead of blocking behind that.
     */
    if (wait) {
        pthread_mutex_lock(&encode_lock);
    } else if (pthread_mutex_trylock(&encode_lock) != 0) {
        return KITTYFB_PRESENT_BUSY;
    }
    if (wait) {
        pthread_mutex_lock(&session->output_lock);
    } else if (pthread_mutex_trylock(&session->output_lock) != 0) {
        pthread_mutex_unlock(&encode_lock);
        return KITTYFB_PRESENT_BUSY;
    }
    pthread_mutex_lock(&session->frame_lock);
    if (!session->active || session->presenter_failed ||
        (session->presenter_started && !session->presenter_running)) {
        pthread_mutex_unlock(&session->frame_lock);
        pthread_mutex_unlock(&session->output_lock);
        pthread_mutex_unlock(&encode_lock);
        return KITTYFB_PRESENT_ERROR;
    }
    image_id = session->shown_image_id;
    fallback = patch_needs_full_frame(session, width, height, damaged_pixels,
                                      damage_limit, too_many_rects, usable,
                                      false);
    if (fallback) {
        session->stats.damage_fallbacks++;
        pthread_mutex_unlock(&session->frame_lock);
        pthread_mutex_unlock(&session->output_lock);
        pthread_mutex_unlock(&encode_lock);
        return present_frame(session, rgba, width, height, dropped)
                   ? KITTYFB_PRESENT_OK
                   : KITTYFB_PRESENT_ERROR;
    }
    pthread_mutex_unlock(&session->frame_lock);

    /* One synchronized update around every patch, so the screen never
     * shows a half-applied edit.  Assemble the whole burst - begin
     * marker, every patch packet, end marker - and issue one write: a
     * many-rect present costs one poll-guarded burst instead of one per
     * rect plus two, and a failure while building can no longer leave a
     * partially-transmitted update on the wire. */
    {
        size_t burst = 0u;

        ok = append_packet_bytes(session, "\x1b[?2026h", 8u, &burst);
        for (size_t i = 0u; i < usable && ok; i++) {
            ok = append_damage_rect(session, rgba, width, &clamped[i],
                                    image_id, &burst);
        }
        ok = ok && append_packet_bytes(session, "\x1b[?2026l", 8u, &burst);
        ok = ok && write_all(session, session->packet_buffer, burst);
        if (ok) {
            bytes = burst - 16u;
        }
    }
    pthread_mutex_unlock(&session->output_lock);

    ok = finish_patch_burst(session, ok, &session->stats.damage_presents,
                            &session->stats.damage_bytes, bytes);
    pthread_mutex_unlock(&encode_lock);
    return ok ? KITTYFB_PRESENT_OK : KITTYFB_PRESENT_ERROR;
}

bool kittyfb_present_damage(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height,
    const kittyfb_rect *rects,
    size_t rect_count)
{
    bool dropped;

    return present_damage_run(session, rgba, width, height, rects,
                              rect_count, true, &dropped) ==
           KITTYFB_PRESENT_OK;
}

kittyfb_present_result kittyfb_try_present_damage(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height,
    const kittyfb_rect *rects,
    size_t rect_count)
{
    bool dropped;

    return present_damage_run(session, rgba, width, height, rects,
                              rect_count, false, &dropped);
}

#define KITTYFB_CHANGES_TILE 64

/*
 * The tiles of `next` that differ from `shown`, as rects: each 64-pixel
 * band's runs of changed tiles become one rect apiece.  When that is more
 * rects than a damage present takes, each band collapses to the span of
 * its changes, and then neighbouring bands merge until they fit.
 */
static size_t changed_tiles(
    const uint8_t *next,
    const uint8_t *shown,
    int width,
    int height,
    kittyfb_rect *rects)
{
    const int tile = KITTYFB_CHANGES_TILE;
    size_t count = 0u;
    bool spans = false;

    for (int y0 = 0; y0 < height; y0 += tile) {
        int y1 = y0 + tile < height ? y0 + tile : height;
        int run = -1;
        int first = -1;
        int last = -1;

        for (int x0 = 0; ; x0 += width - x0 < tile ? width - x0 : tile) {
            bool changed = false;

            if (x0 < width) {
                int x1 = x0 + tile < width ? x0 + tile : width;
                size_t bytes = (size_t)(x1 - x0) * 4u;

                for (int y = y0; y < y1 && !changed; ++y) {
                    size_t at = ((size_t)y * (size_t)width + (size_t)x0) * 4u;
                    changed = memcmp(next + at, shown + at, bytes) != 0;
                }
            }
            if (changed) {
                if (run < 0) {
                    run = x0;
                }
                if (first < 0) {
                    first = x0;
                }
                last = x0 + tile < width ? x0 + tile : width;
            } else if (run >= 0) {
                if (!spans && count == KITTYFB_DAMAGE_MAX_RECTS) {
                    spans = true;  /* too many runs: one span per band */
                    count = 0u;
                    y0 = -tile;    /* start again over every band */
                    break;
                }
                if (!spans) {
                    rects[count++] = (kittyfb_rect){
                        run, y0, x0 < width ? x0 : width, y1};
                }
                run = -1;
            }
            if (x0 == width) break;
        }
        if (y0 < 0) {
            continue;
        }
        if (spans && first >= 0) {
            if (count == KITTYFB_DAMAGE_MAX_RECTS) {
                /* Halve: merge each pair of neighbouring spans. */
                size_t merged = 0u;

                for (size_t i = 0u; i < count; i += 2u) {
                    kittyfb_rect a = rects[i];

                    if (i + 1u < count) {
                        kittyfb_rect b = rects[i + 1u];

                        a.x0 = a.x0 < b.x0 ? a.x0 : b.x0;
                        a.x1 = a.x1 > b.x1 ? a.x1 : b.x1;
                        a.y1 = b.y1;
                    }
                    rects[merged++] = a;
                }
                count = merged;
            }
            rects[count++] = (kittyfb_rect){first, y0, last, y1};
        }
    }
    return count;
}

bool kittyfb_present_changes(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height)
{
    kittyfb_rect rects[KITTYFB_DAMAGE_MAX_RECTS];
    size_t length;
    bool comparable;
    bool clearing;
    bool dropped = false;
    bool ok;

    if (session == NULL || !session->active || rgba == NULL ||
        !frame_byte_count(width, height, &length)) {
        return false;
    }
    pthread_mutex_lock(&session->frame_lock);
    clearing = session->clear_pending;
    pthread_mutex_unlock(&session->frame_lock);
    comparable = !clearing && session->changes_frame != NULL &&
                 session->changes_width == width &&
                 session->changes_height == height &&
                 session->changes_serial ==
                     __atomic_load_n(&session->present_serial, __ATOMIC_RELAXED);
    if (comparable) {
        size_t count = changed_tiles(rgba, session->changes_frame,
                                     width, height, rects);

        if (count == 0u) {
            pthread_mutex_lock(&session->frame_lock);
            session->stats.changes_skipped++;
            pthread_mutex_unlock(&session->frame_lock);
            return true;
        }
        ok = present_damage_run(session, rgba, width, height, rects, count,
                                true, &dropped) == KITTYFB_PRESENT_OK;
    } else {
        ok = present_frame(session, rgba, width, height, &dropped);
    }

    /* A frame the ring dropped never reached the screen: leave no
     * baseline, so the next call sends a full frame instead of a diff. */
    session->changes_width = session->changes_height = 0;
    if (!ok || dropped || !grow_bytes(&session->changes_frame,
                           &session->changes_capacity, length)) {
        return ok;
    }
    (void)memcpy(session->changes_frame, rgba, length);
    session->changes_width = width;
    session->changes_height = height;
    session->changes_serial =
        __atomic_load_n(&session->present_serial, __ATOMIC_RELAXED);
    return ok;
}

static bool kilix_scroll_compose_available(void)
{
    const char *value = getenv("KITTY_KILIX_RENDERING");

    return value != NULL && strcmp(value, "1") == 0;
}

static bool present_scroll_fallback(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height)
{
    pthread_mutex_lock(&session->frame_lock);
    session->stats.scroll_fallbacks++;
    pthread_mutex_unlock(&session->frame_lock);
    return kittyfb_present(session, rgba, width, height);
}

bool kittyfb_present_scroll_region(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height,
    const kittyfb_rect *scroll_region,
    int dx,
    int dy,
    const kittyfb_rect *extra_rects,
    size_t extra_rect_count)
{
    kittyfb_rect requested[KITTYFB_DAMAGE_MAX_RECTS + 2u];
    kittyfb_rect clamped[KITTYFB_DAMAGE_MAX_RECTS];
    size_t requested_count = 0u;
    size_t usable = 0u;
    size_t damaged_pixels = 0u;
    size_t rgba_length;
    size_t damage_limit;
    size_t bytes = 0u;
    bool too_many_rects = false;
    bool fallback;
    bool ok = true;
    int image_id;
    int src_x;
    int src_y;
    int dest_x;
    int dest_y;
    int copy_width;
    int copy_height;
    int region_width;
    int region_height;
    kittyfb_rect region;
    char compose[224];
    int compose_length;

    if (session == NULL || !session->active || rgba == NULL ||
        !frame_byte_count(width, height, &rgba_length) ||
        scroll_region == NULL ||
        (extra_rect_count > 0u && extra_rects == NULL)) {
        return false;
    }
    (void)__atomic_fetch_add(&session->present_serial, 1u, __ATOMIC_RELAXED);
    if (!damage_rect_valid(scroll_region, width, height, &region)) {
        return present_scroll_fallback(session, rgba, width, height);
    }
    if (dx == 0 && dy == 0) {
        return kittyfb_present_damage(session, rgba, width, height,
                                      extra_rects, extra_rect_count);
    }

    /* A shift with no overlapping interior is simply a new frame.  Compare
     * in int64_t so INT_MIN cannot overflow while being negated. */
    region_width = region.x1 - region.x0;
    region_height = region.y1 - region.y0;
    if ((int64_t)dx <= -(int64_t)region_width ||
        (int64_t)dx >= (int64_t)region_width ||
        (int64_t)dy <= -(int64_t)region_height ||
        (int64_t)dy >= (int64_t)region_height ||
        !kilix_scroll_compose_available()) {
        return present_scroll_fallback(session, rgba, width, height);
    }

    /* The exposed strips are mandatory.  The caller only describes changes
     * that are not explained by the shift, such as fixed chrome. */
    if (dx > 0) {
        requested[requested_count++] = (kittyfb_rect){
            region.x0, region.y0, region.x0 + dx, region.y1};
    } else if (dx < 0) {
        requested[requested_count++] = (kittyfb_rect){
            region.x1 + dx, region.y0, region.x1, region.y1};
    }
    if (dy > 0) {
        requested[requested_count++] = (kittyfb_rect){
            region.x0, region.y0, region.x1, region.y0 + dy};
    } else if (dy < 0) {
        requested[requested_count++] = (kittyfb_rect){
            region.x0, region.y1 + dy, region.x1, region.y1};
    }
    if (extra_rect_count > KITTYFB_DAMAGE_MAX_RECTS ||
        requested_count + extra_rect_count >
            KITTYFB_DAMAGE_MAX_RECTS + 2u) {
        too_many_rects = true;
    } else {
        for (size_t i = 0u; i < extra_rect_count; i++) {
            requested[requested_count++] = extra_rects[i];
        }
        usable = collect_damage_rects(
            requested, requested_count, width, height, clamped,
            &too_many_rects, &damaged_pixels);
    }

    damage_limit = damage_budget(session, rgba_length / 4u);

    src_x = region.x0 + (dx < 0 ? -dx : 0);
    src_y = region.y0 + (dy < 0 ? -dy : 0);
    dest_x = region.x0 + (dx > 0 ? dx : 0);
    dest_y = region.y0 + (dy > 0 ? dy : 0);
    copy_width = region_width - (dx < 0 ? -dx : dx);
    copy_height = region_height - (dy < 0 ? -dy : dy);

    pthread_mutex_lock(&encode_lock);
    pthread_mutex_lock(&session->output_lock);
    pthread_mutex_lock(&session->frame_lock);
    if (!session->active || session->presenter_failed ||
        (session->presenter_started && !session->presenter_running)) {
        pthread_mutex_unlock(&session->frame_lock);
        pthread_mutex_unlock(&session->output_lock);
        pthread_mutex_unlock(&encode_lock);
        return false;
    }
    image_id = session->shown_image_id;
    fallback = patch_needs_full_frame(session, width, height, damaged_pixels,
                                      damage_limit, too_many_rects, usable,
                                      true);
    if (fallback) {
        session->stats.scroll_fallbacks++;
        pthread_mutex_unlock(&session->frame_lock);
        pthread_mutex_unlock(&session->output_lock);
        pthread_mutex_unlock(&encode_lock);
        return kittyfb_present(session, rgba, width, height);
    }
    pthread_mutex_unlock(&session->frame_lock);

    compose_length = snprintf(
        compose, sizeof(compose),
        "\x1b_Ga=c,i=%d,r=1,c=1,x=%d,y=%d,X=%d,Y=%d,w=%d,h=%d,C=1,N=2,q=2;\x1b\\",
        image_id, dest_x, dest_y, src_x, src_y, copy_width, copy_height);
    if (compose_length < 0 || (size_t)compose_length >= sizeof(compose)) {
        ok = false;
    }
    /* As in the damage path: the compose and every exposed-strip patch
     * form one synchronized update, assembled first and written as one
     * burst. */
    {
        size_t burst = 0u;

        ok = ok && append_packet_bytes(session, "\x1b[?2026h", 8u, &burst);
        ok = ok && append_packet_bytes(session, compose,
                                       (size_t)compose_length, &burst);
        for (size_t i = 0u; i < usable && ok; i++) {
            ok = append_damage_rect(session, rgba, width, &clamped[i],
                                    image_id, &burst);
        }
        ok = ok && append_packet_bytes(session, "\x1b[?2026l", 8u, &burst);
        ok = ok && write_all(session, session->packet_buffer, burst);
        if (ok) {
            bytes = burst - 16u;
        }
    }
    pthread_mutex_unlock(&session->output_lock);

    ok = finish_patch_burst(session, ok, &session->stats.scroll_presents,
                            &session->stats.scroll_bytes, bytes);
    pthread_mutex_unlock(&encode_lock);
    return ok;
}

bool kittyfb_present_scroll(
    kittyfb_session *session,
    const uint8_t *rgba,
    int width,
    int height,
    int dx,
    int dy,
    const kittyfb_rect *extra_rects,
    size_t extra_rect_count)
{
    const kittyfb_rect full_frame = {0, 0, width, height};

    return kittyfb_present_scroll_region(
        session, rgba, width, height, &full_frame, dx, dy,
        extra_rects, extra_rect_count);
}
