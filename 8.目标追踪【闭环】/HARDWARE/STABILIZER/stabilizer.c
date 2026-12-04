#include "stabilizer.h"
#include "contest_config.h"
#include <string.h>

#define CONTINUITY_MS TRACK_OBSERVATION_MS
#define ROWS (1u + (2u * PITCH_LIMIT_DEG + SCAN_PITCH_STEP_DEG - 1u) / SCAN_PITCH_STEP_DEG)

#if SCAN_PITCH_STEP_DEG < 1 || SCAN_PITCH_STEP_DEG > 20
#error Invalid scan pitch step
#endif
#if SEARCH_PITCH_LIMIT_DEG < 0 || SEARCH_PITCH_LIMIT_DEG > PITCH_LIMIT_DEG || SEARCH_PITCH_LIMIT_DEG % SCAN_PITCH_STEP_DEG != 0
#error Invalid search pitch range
#endif
#if YAW_LIMIT_DEG < 1 || YAW_LIMIT_DEG > 90 || PITCH_LIMIT_DEG < 1 || PITCH_LIMIT_DEG > 45 || ROWS * 2u > 255u
#error Invalid scan bounds
#endif
#if D_TRIALS != 3 || B_TOTAL_MS < ACQUIRE_MS + B_HOLD_MS || TRACK_OBSERVATION_MS >= OBS_TIMEOUT_MS
#error Invalid contest timing configuration
#endif
#if TRACK_RESTART_PX <= TRACK_DEADZONE_PX || TRACK_RESTART_PX > CENTER_TOLERANCE_PX
#error Invalid tracking hysteresis
#endif
#if TRACK_ACCEL_PPS2 < 1000 || TRACK_ACCEL_PPS2 > 20000 || TRACK_GAIN_PPS < 1 || TRACK_GAIN_PPS > 10000
#error Invalid tracking gain or acceleration
#endif
#if TRACK_YAW_MAX_PPS < 100 || TRACK_YAW_MAX_PPS > 2000 || \
    TRACK_PITCH_MAX_PPS < 100 || TRACK_PITCH_MAX_PPS > 2000
#error Tracking speed ceiling must be within the 500us motor pulse floor
#endif
#if TRACK_YAW_ACCEL_PPS2 < 1000 || TRACK_PITCH_ACCEL_PPS2 < 1000 || \
    TRACK_YAW_ACCEL_PPS2 > 30000 || TRACK_PITCH_ACCEL_PPS2 > 30000 || \
    TRACK_DECEL_PPS2 < 1000 || TRACK_DECEL_PPS2 > 40000
#error Invalid per-axis acceleration ramp
#endif
#if TRACK_MIN_ACTIVE_PPS < 20 || TRACK_MIN_ACTIVE_PPS > 300
#error Invalid minimum active follow speed
#endif
#if TRACK_REVERSE_PCT < 10 || TRACK_REVERSE_PCT > 100
#error Invalid reverse speed percentage
#endif
#if TRACK_LEAD_PCT < 0 || TRACK_LEAD_PCT > 100
#error Invalid predictive lead percentage
#endif
#if TRACK_LEAD_MAX_PX < 0 || TRACK_LEAD_MAX_PX > 60
#error Invalid predictive lead clamp
#endif

void TrackControl_Reset(TrackControl *c)
{
    memset(c, 0, sizeof(*c));
}

int32_t TrackControl_Update(TrackControl *c, int error, int half,
                           uint16_t sequence, uint32_t now,
                           const TrackTuning *tuning)
{
    int32_t wanted, step, magnitude, ceiling, accel, est, delta, lead;
    int32_t shift_px_s, world, dv, vpx_s, ff;
    uint32_t dt, fdt;

    if (half <= 0 || tuning == 0 || tuning->gain_pps <= 0) {
        TrackControl_Reset(c);
        return 0;
    }

    dt = now - c->updated;
    c->updated = now;
    if (dt > 50u) dt = 50u;

    shift_px_s = c->speed * half / tuning->gain_pps;
    if (shift_px_s > 2000) shift_px_s = 2000;
    else if (shift_px_s < -2000) shift_px_s = -2000;
    c->motor_q8 += shift_px_s * 256 * (int32_t)dt / 1000;

    if (!c->initialized) {
        c->initialized = 1;
        c->sequence = sequence;
        c->prev_error = error;
        c->est_q8 = error * 256;
        c->frame_tick = now;
        c->motor_q8 = 0;
        c->world_prev_q8 = error * 256;
        c->vel_q8 = 0;
        c->world_valid = 0;
    } else if (sequence != c->sequence) {

        delta = error - c->prev_error;
        lead = delta * TRACK_LEAD_PCT / 100;
        if (lead > (int32_t)TRACK_LEAD_MAX_PX) lead = (int32_t)TRACK_LEAD_MAX_PX;
        else if (lead < -(int32_t)TRACK_LEAD_MAX_PX) lead = -(int32_t)TRACK_LEAD_MAX_PX;
        c->est_q8 = (error + lead) * 256;
        c->prev_error = error;

        fdt = now - c->frame_tick;
        if (fdt < 8u) fdt = 8u;
        if (fdt > 200u) fdt = 200u;
        world = error * 256;
        if (c->world_valid) {
            dv = world - c->world_prev_q8 + c->motor_q8;
            vpx_s = dv * 1000 / 256 / (int32_t)fdt;

            if (vpx_s > TRACK_FF_MAX_PX_PER_S) vpx_s = TRACK_FF_MAX_PX_PER_S;
            else if (vpx_s < -TRACK_FF_MAX_PX_PER_S) vpx_s = -TRACK_FF_MAX_PX_PER_S;

            c->vel_q8 = c->vel_q8 * (100 - TRACK_FF_SMOOTH_PCT) / 100
                      + vpx_s * 256 * TRACK_FF_SMOOTH_PCT / 100;
        }
        c->world_prev_q8 = world;
        c->world_valid = 1;
        c->motor_q8 = 0;
        c->frame_tick = now;
        c->sequence = sequence;
    }

    magnitude = error < 0 ? -error : error;

    if (magnitude <= TRACK_DEADZONE_PX) {
        c->moving = 0;
        c->speed = 0;
        c->prev_error = error;
        c->est_q8 = error * 256;
        return 0;
    }
    if (!c->moving && magnitude <= TRACK_RESTART_PX) {
        c->speed = 0;
        return 0;
    }
    c->moving = 1;

    est = c->est_q8 / 256;

    if ((est > 0 && error < 0) || (est < 0 && error > 0)) est = 0;
    wanted = est * tuning->gain_pps / half;

    ceiling = tuning->max_pps;

    if (c->world_valid && c->vel_q8 != 0) {
        ff = c->vel_q8 * tuning->gain_pps / ((int32_t)half * 256);
        ff = ff * TRACK_FF_PCT / 100;
        if (ff > ceiling) ff = ceiling;
        else if (ff < -ceiling) ff = -ceiling;
        wanted += ff;
    }

    if (wanted > ceiling) wanted = ceiling;
    if (wanted < -ceiling) wanted = -ceiling;

    if ((wanted < 0 && c->speed > 0) || (wanted > 0 && c->speed < 0)) {
        int32_t reverse_cap = ceiling * TRACK_REVERSE_PCT / 100;
        if (wanted > reverse_cap) wanted = reverse_cap;
        if (wanted < -reverse_cap) wanted = -reverse_cap;
    }

    if (wanted > 0 && wanted < TRACK_MIN_ACTIVE_PPS) wanted = TRACK_MIN_ACTIVE_PPS;
    if (wanted < 0 && wanted > -TRACK_MIN_ACTIVE_PPS) wanted = -TRACK_MIN_ACTIVE_PPS;

    accel = tuning->accel_pps2;
    if (wanted == 0) accel = TRACK_DECEL_PPS2;
    else if (c->speed != 0 && (wanted > 0) != (c->speed > 0)) accel = TRACK_DECEL_PPS2;
    else if (wanted > 0 && c->speed > wanted) accel = TRACK_DECEL_PPS2;
    else if (wanted < 0 && c->speed < wanted) accel = TRACK_DECEL_PPS2;
    step = (int32_t)dt * accel / 1000;
    if (step < 1) step = 1;
    if (c->speed < wanted) {
        c->speed += step;
        if (c->speed > wanted) c->speed = wanted;
    } else if (c->speed > wanted) {
        c->speed -= step;
        if (c->speed < wanted) c->speed = wanted;
    }
    return c->speed;
}

static void Enter(Contest *t, enum TaskState state, uint32_t now)
{
    t->state = state;
    t->entered = now;
}

void Contest_Init(Contest *t, char mode, uint8_t id, uint32_t now)
{
    memset(t, 0, sizeof(*t));
    t->mode = mode;
    t->id = id;
    Enter(t, TASK_SYNC, now);
}

int Contest_Ended(const Contest *t)
{
    return t->state >= TASK_DONE;
}

void Contest_Fail(Contest *t, enum TaskFault fault, uint32_t now)
{
    t->fault = fault;
    t->centered = 0;
    t->motion = MOTION_STOP;
    Enter(t, TASK_FAULT, now);
}

const char *Contest_Command(const Contest *t)
{
    if (t->state == TASK_SYNC || Contest_Ended(t)) return "STOP\n";
    return t->mode == 'A' ? "SCAN\n" : "ID";
}

static int Matching(const Contest *t, const VisionFrame *f)
{
    if (!f) return 0;
    if (VISION_ONE_WAY && f->mode == VISION_BROADCAST)
        return t->mode == 'A' || f->id == t->id;
    if (t->mode == 'A') return f->mode == VISION_SCAN;
    return f->mode == VISION_TRACK && f->id == t->id;
}

static void Scan(Contest *t, int arrived)
{
    unsigned row;
    unsigned rows = t->mode == 'A' ? ROWS : 1 + 2 * (SEARCH_PITCH_LIMIT_DEG / SCAN_PITCH_STEP_DEG);
    int pitch;
    if (t->scan_issued && arrived) {
        ++t->scan_point;
        if (t->scan_point >= rows * 2) t->scan_point = 0;
    }
    row = t->scan_point / 2u;
    if (t->mode == 'A') pitch = -PITCH_LIMIT_DEG + (int)row * SCAN_PITCH_STEP_DEG;
    else if (row == 0) pitch = 0;
    else pitch = (int)((row + 1) / 2) * SCAN_PITCH_STEP_DEG * ((row & 1) ? -1 : 1);
    t->pitch_deg = pitch > PITCH_LIMIT_DEG ? PITCH_LIMIT_DEG : pitch;
    t->yaw_deg = ((row + t->scan_point % 2u) % 2u) ? YAW_LIMIT_DEG : -YAW_LIMIT_DEG;
    t->scan_issued = 1;
    t->motion = MOTION_SCAN;
}

static int Centered(const VisionFrame *f)
{
    int dx = f->x - f->width / 2;
    int dy = f->y - f->height / 2;
    return f->x >= 0 && dx >= -CENTER_TOLERANCE_PX && dx <= CENTER_TOLERANCE_PX &&
           dy >= -CENTER_TOLERANCE_PX && dy <= CENTER_TOLERANCE_PX;
}

static int UpdateCenter(Contest *t, uint32_t now)
{
    uint32_t gap = now - t->last_sample;
    int was_centered = t->centered;
    t->centered = Centered(&t->frame);
    if (!was_centered || gap >= CONTINUITY_MS || !t->centered) t->center_since = now;
    if (t->locked && t->mode == 'B' && was_centered &&
        t->centered && gap < CONTINUITY_MS) {
        uint32_t from = t->last_sample - t->hold_started;
        uint32_t to = now - t->hold_started;
        if (from < B_HOLD_MS) {
            if (to > B_HOLD_MS) to = B_HOLD_MS;
            t->hold_ms += to - from;
        }
    }
    t->last_sample = now;
    return t->centered && now - t->center_since >= CENTER_REQUIRED_MS;
}

static void FinishDTrial(Contest *t, uint32_t now, int success)
{
    t->d_last_ms = success ? now - t->reveal_at : D_RECAPTURE_MS;
    t->d_times[t->d_trials] = t->d_last_ms;
    if (success) t->d_success_mask |= 1u << t->d_trials;
    ++t->d_trials;
    t->d_passes += success;
    t->centered = 0;
    if (t->d_trials == D_TRIALS) Enter(t, TASK_DONE, now);
    else Enter(t, success ? TASK_WAIT_LOSS : TASK_REARM, now);
}

void Contest_Update(Contest *t, const VisionFrame *f, uint32_t now, int arrived)
{
    int fresh = 0;
    int stable = 0;
    int target;

    if (t->state == TASK_FAULT && t->mode == 'F' && f &&
        (t->fault == FAULT_LINK || t->fault == FAULT_OBSERVATION || t->fault == FAULT_SYNC)) {
        char mode = t->mode;
        uint8_t id = t->id;
        uint8_t resyncs = t->resyncs;
        Contest_Init(t, mode, id, now);
        t->resyncs = resyncs;
    }
    t->motion = MOTION_STOP;
    if (Contest_Ended(t)) return;
    if (f && f->mode == VISION_FAULT) {
        Contest_Fail(t, FAULT_VISION, now);
        return;
    }
    if (t->state == TASK_SYNC) {
        if (f && (f->mode == VISION_IDLE || (VISION_ONE_WAY && Matching(t, f)))) Enter(t, TASK_ARM, now);
        else if (now - t->entered >= SYNC_TIMEOUT_MS) Contest_Fail(t, FAULT_SYNC, now);
        return;
    }
    if (t->state == TASK_ARM) {
        if (Matching(t, f)) {
            t->started = t->last_rx = t->last_obs = now;
            Enter(t, TASK_SEARCH, now);
        } else {
            if (now - t->entered >= ARM_TIMEOUT_MS) Contest_Fail(t, FAULT_ARM, now);
            return;
        }
    }
    if (Matching(t, f)) {
        t->last_rx = now;
        if (!t->have_sequence || (f->sequence != t->sequence &&
            (uint16_t)(f->sequence - t->sequence) < 32768u)) {
            t->have_sequence = 1;
            t->sequence = f->sequence;
            t->last_obs = now;
            t->frame = *f;
            fresh = 1;
        }
    } else if (f && f->mode != VISION_LEGACY) {
        Contest_Fail(t, FAULT_IDENTITY, now);
        return;
    }
    if (now - t->last_rx >= LINK_TIMEOUT_MS || now - t->last_obs >= OBS_TIMEOUT_MS) {
        enum TaskFault fault = now - t->last_rx >= LINK_TIMEOUT_MS ? FAULT_LINK : FAULT_OBSERVATION;
        if (t->mode == 'F' && t->resyncs < 250u) {
            char mode = t->mode;
            uint8_t id = t->id;
            uint8_t resyncs = (uint8_t)(t->resyncs + 1u);
            Contest_Init(t, mode, id, now);
            t->resyncs = resyncs;
            return;
        }
        Contest_Fail(t, fault, now);
        return;
    }

    if (t->mode == 'A') {
        if (now - t->started >= A_SCAN_MS) {
            Enter(t, TASK_DONE, now);
            return;
        }
        if (fresh) t->ids |= t->frame.ids & 0x03FFu;
        if (now - t->last_obs >= TRACK_OBSERVATION_MS) return;
        Scan(t, arrived);
        return;
    }

    target = t->frame.x >= 0;
    if (fresh && target) { t->last_target = now; t->seen_target = 1; }
    if (now - t->last_obs >= TRACK_OBSERVATION_MS) {
        t->centered = 0;
        t->center_since = now;

        target = 0;
    }
    if (t->mode == 'F') {

        if (now - t->last_obs >= TRACK_OBSERVATION_MS) {
            t->locked = 0;
            return;
        }
        if (fresh) {
            stable = UpdateCenter(t, now);
            if (stable && !t->locked) t->lock_ms = now - t->started;
            t->locked = stable;
        }
        if (target) {
            t->loss_active = 0;
            t->scan_issued = 0;
            t->scan_point = 0;
            t->motion = MOTION_TRACK;
            if (t->state != (t->locked ? TASK_HOLD : TASK_TRACK))
                Enter(t, t->locked ? TASK_HOLD : TASK_TRACK, now);
        } else {
            t->locked = 0;
            if (t->seen_target && !t->loss_active) {
                t->loss_active = 1;
                t->lost_at = now;
            }
            if (t->loss_active && now - t->lost_at < TARGET_LOSS_SEARCH_DELAY_MS) {
                if (t->state != TASK_OCCLUDED) Enter(t, TASK_OCCLUDED, now);
                return;
            }
            if (t->state != TASK_SEARCH) Enter(t, TASK_SEARCH, now);
            Scan(t, arrived);
        }
        return;
    }

    if (t->state == TASK_OCCLUDED) {
        t->centered = 0;
        t->center_since = now;
    }
    if (fresh && (t->state != TASK_OCCLUDED || now - t->lost_at >= D_OCCLUSION_MS))
        stable = UpdateCenter(t, now);

    if (t->mode == 'B') {
        uint32_t elapsed = now - t->started;
        if (elapsed >= B_TOTAL_MS) {
            Enter(t, t->locked ? TASK_DONE : TASK_TIMEOUT, now);
            return;
        }
        if (!t->locked && !t->acquire_failed) {
            if (stable && elapsed <= ACQUIRE_MS) {
                t->locked = 1;
                t->lock_ms = elapsed;
                t->hold_started = now;
                Enter(t, TASK_HOLD, now);
            } else if (elapsed >= ACQUIRE_MS) t->acquire_failed = 1;
        }
    } else if (t->mode == 'C') {
        t->scoring = now - t->started >= ACQUIRE_MS;
        if (now - t->started >= ACQUIRE_MS + C_SCORE_MS) {
            Enter(t, TASK_DONE, now);
            return;
        }
        if (t->scoring && !target) t->left_view = 1;
        if (stable && !t->locked) {
            t->locked = 1;
            t->lock_ms = now - t->started;
        }
    } else if (t->mode == 'D') {
        if (!t->locked) {
            if (now - t->started > ACQUIRE_MS || (now - t->started == ACQUIRE_MS && !stable)) {
                Enter(t, TASK_TIMEOUT, now);
                return;
            }
            if (stable) {
                t->locked = 1;
                t->lock_ms = now - t->started;
                Enter(t, TASK_WAIT_LOSS, now);
            }
        } else if (t->state == TASK_REARM) {
            if (stable) Enter(t, TASK_WAIT_LOSS, now);
            else if (now - t->entered >= ACQUIRE_MS) {
                Enter(t, TASK_TIMEOUT, now);
                return;
            }
        } else if (t->state == TASK_WAIT_LOSS) {
            if (fresh && !target) {
                t->lost_at = now;
                t->reveal_at = now + D_OCCLUSION_MS;
                t->scan_issued = 0;
                Enter(t, TASK_OCCLUDED, now);
                return;
            }
            if (now - t->entered >= D_WAIT_LOSS_MS) {
                Enter(t, TASK_TIMEOUT, now);
                return;
            }
        } else if (t->state == TASK_OCCLUDED) {
            if (now - t->lost_at < D_OCCLUSION_MS) return;
            Enter(t, TASK_SEARCH, now);
        }
        if (t->locked && (t->state == TASK_SEARCH || t->state == TASK_TRACK)) {
            uint32_t elapsed = now - t->reveal_at;
            if (stable && elapsed <= D_RECAPTURE_MS) FinishDTrial(t, now, 1);
            else if (elapsed >= D_RECAPTURE_MS) FinishDTrial(t, now, 0);
            if (Contest_Ended(t)) return;
        }
    }

    if (now - t->last_obs >= TRACK_OBSERVATION_MS) return;
    if (target) {
        t->motion = MOTION_TRACK;
        t->scan_issued = 0;
        t->scan_point = 0;
        if (t->state == TASK_SEARCH) Enter(t, TASK_TRACK, now);
    } else {
        if (t->seen_target && now - t->last_target < TRACK_LOSS_WAIT_MS) return;
        if (t->state == TASK_TRACK) {
            Enter(t, TASK_SEARCH, now);
        }
        Scan(t, arrived);
    }
}
