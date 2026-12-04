#ifndef DIAG_H
#define DIAG_H

#include <stdint.h>

#define DIAG_WINDOW_MS 1000u

typedef struct {
    uint32_t window_start;
    uint32_t frames;
    uint32_t fps_x10;
    uint32_t max_gap_ms;
    uint32_t min_gap_ms;
    uint32_t last_frame;
    uint8_t have_last;
    int32_t yaw_peak;
    int32_t pitch_peak;
} FollowDiag;

void Diag_Init(FollowDiag *d, uint32_t now);
void Diag_OnFrame(FollowDiag *d, uint32_t now);
void Diag_OnSpeed(FollowDiag *d, int32_t yaw, int32_t pitch);

int Diag_Report(FollowDiag *d, uint32_t now, char *buf, unsigned size);

#endif
