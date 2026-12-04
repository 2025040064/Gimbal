#include "leveling.h"
#include "contest_config.h"
#include <string.h>

#if LEVEL_TIMEOUT_MS < 1000u || LEVEL_STABLE_MS == 0 || LEVEL_SAMPLE_MS == 0
#error Invalid leveller timing
#endif
#if LEVEL_MIN_VALID_SAMPLES == 0 || LEVEL_MAX_CORRECTIONS == 0
#error Invalid leveller sample/correction count
#endif
#if LEVEL_PROBE_ATTEMPTS == 0 || LEVEL_PROBE_RETRY_PULSES <= LEVEL_PROBE_PULSES
#error Retry probe must be stronger than the first probe
#endif

#define MAX_CORRECTION_PULSES ((int32_t)(LEVEL_MAX_CORRECTION_DEG * PITCH_PULSES_PER_TURN / 360.0f))

static float Absf(float value) { return value < 0.0f ? -value : value; }

static void Enter(LevelCtrl *level, LevelState state, uint32_t now)
{
    level->state = state;
    level->entered = now;
    level->settle_since = 0;
    level->arrival_deadline = 0;
}

static uint32_t ArrivalBudget(int32_t delta, uint16_t period_us)
{
    float ms;
    if (delta < 0) delta = -delta;
    ms = (float)delta * (float)period_us / 1000.0f;
    return (uint32_t)(ms * 1.6f) + 400u;
}

static void CommandGoal(LevelCtrl *level, int32_t position, int32_t goal,
                        uint16_t period_us, uint32_t now)
{
    level->goal = goal;
    level->period_us = period_us;
    level->arrival_deadline = now + ArrivalBudget(goal - position, period_us);
}

static void Fault(LevelCtrl *level, LevelFault fault, const char *reason)
{
    level->goal = 0;
    level->period_us = 0;
    level->fault = fault;
    level->reason = reason;
    level->state = LEVEL_STATE_FAULT;
}

static int EnvelopeOk(const LevelCtrl *level, int32_t goal)
{
    int32_t delta = goal - level->start_position;
    return delta >= -MAX_CORRECTION_PULSES && delta <= MAX_CORRECTION_PULSES;
}

static int SettleElapsed(LevelCtrl *level, uint32_t now)
{
    if (!level->settle_since) {
        level->settle_since = now ? now : 1u;
        return 0;
    }
    if (now - level->settle_since < LEVEL_SETTLE_MS) return 0;
    level->settle_since = 0;
    return 1;
}

void Level_Init(LevelCtrl *level, uint32_t now)
{
    memset(level, 0, sizeof(*level));
    level->state = LEVEL_STATE_SAMPLE;
    level->started = now;
    level->entered = now;
    level->last_valid = now;
    level->reason = "init";
}

void Level_Update(LevelCtrl *level, const LevelInput *in, uint32_t now)
{
    float error, measured;
    int32_t step, goal, pulses;

    if (level->state == LEVEL_STATE_DONE || level->state == LEVEL_STATE_FAULT) return;

    if (level->state != LEVEL_STATE_SAMPLE && !in->imu_valid &&
        now - level->last_valid > LEVEL_SENSOR_LOST_MS) {
        Fault(level, LEVEL_FAULT_SENSOR, "imu lost");
        return;
    }
    if (now - level->started >= LEVEL_TIMEOUT_MS) {
        Fault(level, LEVEL_FAULT_TIMEOUT, "level timeout");
        return;
    }

    switch (level->state) {
    case LEVEL_STATE_SAMPLE:

        if (!level->origin_set) {
            level->start_position = in->position;
            level->origin_set = 1;
        }
        if (!in->imu_valid) {
            level->valid_samples = 0;
            if (!level->ever_valid) {
                if (now - level->started > LEVEL_IMU_STARTUP_MS)
                    Fault(level, LEVEL_FAULT_SENSOR, "imu silent at boot");
            } else if (now - level->last_valid > LEVEL_SENSOR_LOST_MS) {
                Fault(level, LEVEL_FAULT_SENSOR, "imu lost");
            }
            return;
        }
        level->last_valid = now;
        level->ever_valid = 1;
        if (++level->valid_samples < LEVEL_MIN_VALID_SAMPLES) return;

        level->probe_before = in->pitch_deg;

        level->probe_dir = level->up_known ? level->up_cmd
                                           : (int8_t)(PITCH_CMD_UP_SIGN >= 0 ? 1 : -1);
        pulses = level->probe_attempts ? (int32_t)LEVEL_PROBE_RETRY_PULSES
                                       : (int32_t)LEVEL_PROBE_PULSES;
        goal = in->position + level->probe_dir * pulses;
        if (!EnvelopeOk(level, goal)) {

            level->probe_dir = (int8_t)-level->probe_dir;
            goal = in->position + level->probe_dir * pulses;
            if (!EnvelopeOk(level, goal)) {
                Fault(level, LEVEL_FAULT_OUT_OF_RANGE, "probe outside envelope");
                return;
            }
        }
        Enter(level, LEVEL_STATE_PROBE, now);
        CommandGoal(level, in->position, goal, LEVEL_PROBE_PULSE_US, now);
        return;

    case LEVEL_STATE_PROBE:
        if (!in->arrived) {

            if (level->arrival_deadline && now - level->arrival_deadline < 0x80000000u) {
                ++level->probe_attempts;
                level->valid_samples = 0;
                level->arrival_deadline = 0;
                level->goal = in->position;
                level->period_us = LEVEL_PROBE_PULSE_US;
                if (level->probe_attempts < LEVEL_PROBE_ATTEMPTS) {
                    Enter(level, LEVEL_STATE_SAMPLE, now);
                    return;
                }
                Fault(level, LEVEL_FAULT_DIRECTION, "probe never arrived");
            }
            return;
        }
        if (!SettleElapsed(level, now)) return;
        if (!in->imu_valid) return;

        measured = in->pitch_deg - level->probe_before;
        if (measured >= LEVEL_PROBE_MIN_DEG) {
            level->up_cmd = level->probe_dir;
            level->up_known = 1;
        } else if (measured <= -LEVEL_PROBE_MIN_DEG) {
            level->up_cmd = (int8_t)-level->probe_dir;
            level->up_known = 1;
            level->reason = "dir flipped";
        } else {
            ++level->probe_attempts;
            level->valid_samples = 0;
            if (level->probe_attempts < LEVEL_PROBE_ATTEMPTS) {
                Enter(level, LEVEL_STATE_SAMPLE, now);
                return;
            }
            Fault(level, LEVEL_FAULT_DIRECTION, "probe showed no pitch change");
            return;
        }
        level->probe_dir = 0;
        level->previous_error = 1000000.0f;
        level->direction_flips = 0;
        level->no_progress = 0;
        Enter(level, LEVEL_STATE_MOVE, now);
        CommandGoal(level, in->position, level->start_position, LEVEL_MOVE_PULSE_US, now);
        return;

    case LEVEL_STATE_MOVE:
        if (!in->arrived) {

            if (level->arrival_deadline && now - level->arrival_deadline < 0x80000000u)
                Fault(level, LEVEL_FAULT_NO_CONVERGE, "motor stalled");
            return;
        }
        if (!in->imu_valid) {
            level->goal = in->position;
            level->arrival_deadline = 0;
            return;
        }
        if (!SettleElapsed(level, now)) return;

        error = in->pitch_deg;
        if (Absf(error) <= LEVEL_TOLERANCE_DEG) {
            level->valid_passes = 0;
            level->stable_since = now;
            Enter(level, LEVEL_STATE_SETTLE, now);
            return;
        }
        if (++level->corrections > LEVEL_MAX_CORRECTIONS) {
            Fault(level, LEVEL_FAULT_NO_CONVERGE, "no convergence");
            return;
        }

        if (level->previous_error < 1.0e5f && Absf(error) > LEVEL_TOLERANCE_DEG * 3.0f &&
            Absf(error) >= Absf(level->previous_error) - LEVEL_PROGRESS_DEG) {
            if (++level->no_progress >= 2u) {
                if (level->direction_flips) {
                    Fault(level, LEVEL_FAULT_NO_CONVERGE, "error not decreasing");
                    return;
                }
                level->up_cmd = (int8_t)-level->up_cmd;
                level->up_known = 1;
                level->direction_flips = 1;
                level->no_progress = 0;
                level->reason = "move flipped";
            }
        } else {
            level->no_progress = 0;
        }

        step = (int32_t)(error * PITCH_PULSES_PER_TURN / 360.0f);
        if (step == 0) step = 1;

        goal = in->position - level->up_cmd * step;
        if (!EnvelopeOk(level, goal)) {
            Fault(level, LEVEL_FAULT_OUT_OF_RANGE, "correction outside envelope");
            return;
        }
        level->previous_error = error;
        CommandGoal(level, in->position, goal, LEVEL_MOVE_PULSE_US, now);
        return;

    case LEVEL_STATE_SETTLE:
        if (!in->imu_valid) {
            level->stable_since = now;
            level->valid_passes = 0;
            return;
        }
        if (Absf(in->pitch_deg) > LEVEL_TOLERANCE_DEG) {

            if (level->corrections >= LEVEL_MAX_CORRECTIONS) {
                Fault(level, LEVEL_FAULT_NO_CONVERGE, "unstable at horizon");
                return;
            }
            ++level->corrections;
            level->previous_error = in->pitch_deg;
            level->no_progress = 0;
            step = (int32_t)(in->pitch_deg * PITCH_PULSES_PER_TURN / 360.0f);
            if (step == 0) step = 1;
            goal = in->position - level->up_cmd * step;
            if (!EnvelopeOk(level, goal)) {
                Fault(level, LEVEL_FAULT_OUT_OF_RANGE, "correction outside envelope");
                return;
            }
            Enter(level, LEVEL_STATE_MOVE, now);
            CommandGoal(level, in->position, goal, LEVEL_MOVE_PULSE_US, now);
            return;
        }
        if (now - level->stable_since >= LEVEL_STABLE_MS) {
            level->goal = in->position;
            level->period_us = 0;
            level->arrival_deadline = 0;
            level->reason = "leveled";
            Enter(level, LEVEL_STATE_DONE, now);
        }
        return;

    default:
        return;
    }
}

int Level_WantsMotion(const LevelCtrl *level)
{
    return level->state == LEVEL_STATE_PROBE || level->state == LEVEL_STATE_MOVE;
}

int Level_Ready(const LevelCtrl *level)
{
    return level->state == LEVEL_STATE_DONE;
}

int Level_HasFault(const LevelCtrl *level)
{
    return level->state == LEVEL_STATE_FAULT;
}

const char *Level_FaultName(LevelFault fault)
{
    switch (fault) {
    case LEVEL_FAULT_NONE: return "NONE";
    case LEVEL_FAULT_SENSOR: return "IMU";
    case LEVEL_FAULT_DIRECTION: return "DIRECTION";
    case LEVEL_FAULT_TIMEOUT: return "TIMEOUT";
    case LEVEL_FAULT_NO_CONVERGE: return "NO-CONVERGE";
    case LEVEL_FAULT_OUT_OF_RANGE: return "RANGE";
    default: return "?";
    }
}
