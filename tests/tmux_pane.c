#include "kitty_framebuffer.h"
#include <stdio.h>
#include <unistd.h>
int main(void)
{
    kittyfb_session s;
    kittyfb_options o;
    kittyfb_stats stats;
    unsigned char pixel[4] = {255,255,255,255};
    kittyfb_session_init(&s);
    kittyfb_options_init(&o);
    o.probe_graphics = false;
    o.image_id_a = 31001;
    o.image_id_b = 31002;
    puts("L6-READY");
    fflush(stdout);
    if (getchar() == EOF) return 3;
    sleep(2);
    const char before[] = "\033Ptmux;\033\033_Ga=q,i=31004,f=24,s=1,v=1;AAAA\033\033\\\033\\";
    write(1, before, sizeof before - 1);
    if (kittyfb_start(&s, 0, 1, &o) || !kittyfb_present(&s, pixel, 1, 1)) return 2;
    for (int i = 0; i < 200; ++i) {
        kittyfb_get_stats(&s, &stats);
        if (stats.frames_encoded) break;
        usleep(10000);
    }
    int ok = stats.frames_encoded && kittyfb_active_transport(&s) == KITTYFB_TRANSPORT_INLINE;
    kittyfb_stop(&s);
    /* Verify that the configured pane can forward a wrapped graphics query. */
    const char wrapped[] = "\033Ptmux;\033\033_Ga=q,i=31003,f=24,s=1,v=1;AAAA\033\033\\\033\\";
    sleep(1);
    write(1, wrapped, sizeof wrapped - 1);
    puts(ok ? "L6-PANE-SENT" : "L6-PANE-ERROR");
    fflush(stdout);
    usleep(400000);
    if (getchar() == EOF) return 4;
    return !ok;
}
