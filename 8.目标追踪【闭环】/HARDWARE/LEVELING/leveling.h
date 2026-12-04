#ifndef LEVELING_H
#define LEVELING_H

#include <stdint.h>

typedef enum {
    LEVEL_STATE_IDLE = 0,
    LEVEL_STATE_SAMPLE,
    LEVEL_STATE_PROBE,
    LEVEL_STATE_MOVE,
    LEVEL_STATE_SETTLE,
    LEVEL_STATE_DONE,
    LEVEL_STATE_FAULT
} LevelState;

typedef enum {
    LEVEL_FAULT_NONE = 0,
    LEVEL_FAULT_SENSOR,
    LEVEL_FAULT_DIRECTION,
    LEVEL_FAULT_TIMEOUT,
    LEVEL_FAULT_NO_CONVERGE,
    LEVEL_FAULT_OUT_OF_RANGE
} LevelFault;

typedef struct {
    uint8_t imu_valid;
    float pitch_deg;
    int32_t position;
    uint8_t arrived;
} LevelInput;

typedef struct {
    LevelState state;
    LevelFault fault;
    uint32_t started;
    uint32_t entered;
    uint32_t stable_since;
    uint32_t last_valid;
    uint32_t settle_since;
    uint32_t arrival_deadline;
    int32_t start_position;
    int32_t goal;
    uint16_t period_us;
    float probe_before;
    int8_t probe_dir;
    int8_t up_cmd;
    uint8_t up_known;
    uint8_t probe_attempts;
    uint8_t origin_set;
    uint8_t valid_samples;
    uint8_t ever_valid;
    uint8_t valid_passes;
    uint8_t direction_flips;
    uint8_t no_progress;
    float previous_error;
    uint8_t corrections;
    const char *reason;
} LevelCtrl;

void Level_Init(LevelCtrl *level, uint32_t now);
void Level_Update(LevelCtrl *level, const LevelInput *in, uint32_t now);

int Level_WantsMotion(const LevelCtrl *level);
int Level_Ready(const LevelCtrl *level);
int Level_HasFault(const LevelCtrl *level);
const char *Level_FaultName(LevelFault fault);

#endif
