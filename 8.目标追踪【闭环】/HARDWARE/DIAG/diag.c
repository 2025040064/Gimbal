#include "diag.h"
#include <stdio.h>

void Diag_Init(FollowDiag *d, uint32_t now)
{
    d->window_start = now;
    d->frames = 0;
    d->fps_x10 = 0;
    d->max_gap_ms = 0;
    d->min_gap_ms = 0;
    d->last_frame = now;
    d->have_last = 0;
    d->yaw_peak = 0;
    d->pitch_peak = 0;
}

void Diag_OnFrame(FollowDiag *d, uint32_t now)
{
    if (d->have_last) {
        uint32_t gap = now - d->last_frame;
        if (gap > d->max_gap_ms) d->max_gap_ms = gap;
        if (d->min_gap_ms == 0 || gap < d->min_gap_ms) d->min_gap_ms = gap;
    }
    d->last_frame = now;
    d->have_last = 1;
    ++d->frames;
}

void Diag_OnSpeed(FollowDiag *d, int32_t yaw, int32_t pitch)
{
    int32_t a = yaw < 0 ? -yaw : yaw;
    int32_t b = pitch < 0 ? -pitch : pitch;
    if (a > d->yaw_peak) d->yaw_peak = a;
    if (b > d->pitch_peak) d->pitch_peak = b;
}

int Diag_Report(FollowDiag *d, uint32_t now, char *buf, unsigned size)
{
    uint32_t elapsed;
    int n;

    if ((uint32_t)(now - d->window_start) < DIAG_WINDOW_MS) return 0;
    elapsed = now - d->window_start;
    if (elapsed == 0) elapsed = 1;

    d->fps_x10 = d->frames * 10u * 1000u / elapsed;
    n = snprintf(buf, size, "DIAG,%lu,FPS=%lu.%lu,GAP=%lu/%lu,YP=%lu,PP=%lu\r\n",
                 (unsigned long)now,
                 (unsigned long)(d->fps_x10 / 10u), (unsigned long)(d->fps_x10 % 10u),
                 (unsigned long)d->min_gap_ms, (unsigned long)d->max_gap_ms,
                 (unsigned long)d->yaw_peak, (unsigned long)d->pitch_peak);
    if (n <= 0 || (unsigned)n >= size) return 0;

    d->frames = 0;
    d->max_gap_ms = 0;
    d->min_gap_ms = 0;
    d->yaw_peak = 0;
    d->pitch_peak = 0;
    d->window_start = now;
    return 1;
}
