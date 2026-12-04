#include "app.h"
#include "gpio.h"
#include "usart.h"
#include "oled.h"
#include "motor.h"
#include "stabilizer.h"
#include "contest_config.h"
#include "mpu6050.h"
#include "leveling.h"
#include "diag.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#if CONTEST_MODE != 'A' && CONTEST_MODE != 'B' && CONTEST_MODE != 'C' && CONTEST_MODE != 'D' && CONTEST_MODE != 'F' && CONTEST_MODE != 'J' && CONTEST_MODE != 'M' && CONTEST_MODE != 'T'
#error Invalid internal application mode
#endif
#if CONTEST_TARGET_ID < 0 || CONTEST_TARGET_ID > 9
#error Select a digit from 0 to 9
#endif
#if MOTION_CALIBRATED && (YAW_PULSES_PER_TURN < 360 || YAW_PULSES_PER_TURN > 1000000 || PITCH_PULSES_PER_TURN < 360 || PITCH_PULSES_PER_TURN > 1000000)
#error Invalid measured output-axis pulses per revolution
#endif
#if JOG_AXIS < 0 || JOG_AXIS > 1 || JOG_PULSES < -200 || JOG_PULSES > 200 || JOG_PULSE_US < 8000
#error Calibration jog must be small and slow
#endif
#if SCAN_PULSE_US < 500 || SCAN_PULSE_US > 10000 || TRACK_MIN_PULSE_US < 500 || TRACK_MIN_PULSE_US > 5500
#error Invalid pulse period
#endif
#if PITCH_CMD_UP_SIGN != 1 && PITCH_CMD_UP_SIGN != -1
#error Pitch command direction must be +1 or -1
#endif
#if IMU_PITCH_SIGN != 1 && IMU_PITCH_SIGN != -1
#error IMU pitch sign must be +1 or -1
#endif

TIM_HandleTypeDef htim2;
static MotorCtrl_TypeDef yaw, pitch;
static TrackControl yaw_control, pitch_control;

static const TrackTuning yaw_tuning = {
    TRACK_YAW_MAX_PPS, TRACK_YAW_GAIN_PPS, TRACK_YAW_ACCEL_PPS2
};
static const TrackTuning pitch_tuning = {
    TRACK_PITCH_MAX_PPS, TRACK_PITCH_GAIN_PPS, TRACK_PITCH_ACCEL_PPS2
};
static Contest task;
static VisionFrame frame;
static uint16_t seen_ids;
static uint32_t last_command, last_display, last_update;
static int32_t yaw_limit, pitch_limit;

static int32_t search_pitch_base;
static uint8_t search_base_valid;
static uint8_t jog_active, jog_started;
static volatile uint32_t control_heartbeat;
static volatile uint8_t control_stalled;
static char display_lines[4][17], displayed[4][16];
static uint8_t display_cursor;
static uint32_t last_pixel;
static MPU6050_Data_TypeDef imu_data;
static uint32_t last_imu;
static uint8_t imu_ok;
static float optical_pitch;
static uint32_t last_valid_imu;
static MPU6050_Bias_TypeDef imu_bias;
static LevelCtrl level;
static FollowDiag follow_diag;
static uint8_t level_active;
static uint8_t level_complete;
static int32_t pitch_zero_offset;
static int8_t pitch_track_sign = -PITCH_CMD_UP_SIGN;
static uint32_t level_ok_until;
static uint8_t level_warn;
static uint8_t guard_hold;
static uint32_t last_vision;
static uint32_t last_status;
static uint32_t stall_events;
static uint32_t last_stall_log;
static uint32_t last_bad_report;

static float pitch_hist[LEVEL_PITCH_WINDOW];
static uint8_t pitch_hist_i, pitch_hist_n;
static uint8_t guard_trip;

static float PitchAverage(void);
static const char *const state_names[] = {
    "SYNC", "ARM", "SEARCH", "TRACK", "HOLD", "WAIT LOSS", "OCCLUDED",
    "REARM", "DONE", "TIMEOUT", "FAULT"
};
static const char *const fault_names[] = {
    "NONE", "VISION/RECORD", "SYNC TIMEOUT", "ARM TIMEOUT", "WRONG ID",
    "LINK LOST", "STALE VISION", "UART TX", "CONTROL STALL",
    "LEVEL IMU", "LEVEL DIR", "LEVEL TMO", "LEVEL CONV", "LEVEL RNG",
    "PITCH ANGLE"
};

static void Log(const char *format, ...)
{
    char line[160];
    va_list args;
    va_start(args, format);
    vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    UART_LogLine(line);
}

static void ReportFollowDiag(uint32_t now)
{
    char line[160];
    if (Diag_Report(&follow_diag, now, line, sizeof(line))) UART_LogLine(line);
}

static const char *LevelStateName(LevelState state)
{
    switch (state) {
    case LEVEL_STATE_IDLE: return "IDLE";
    case LEVEL_STATE_SAMPLE: return "SAMPLE";
    case LEVEL_STATE_PROBE: return "PROBE";
    case LEVEL_STATE_MOVE: return "MOVE";
    case LEVEL_STATE_SETTLE: return "SETTLE";
    case LEVEL_STATE_DONE: return "DONE";
    case LEVEL_STATE_FAULT: return "FAULT";
    default: return "?";
    }
}

static void ReportStatus(uint32_t now)
{
    uint32_t bad;
    if (now - last_status < 1000u) return;
    last_status = now;
    bad = K230_BadLines();
    Log("STA,%lu,%s,%s,V=%lu,B=%lu,X=%d,Y=%d,P=%.2f,L=%s,C=%u,ST=%lu,RS=%u\r\n",
        (unsigned long)now, state_names[task.state], fault_names[task.fault],
        (unsigned long)K230_Lines(), (unsigned long)bad,
        frame.x, frame.y, optical_pitch, LevelStateName(level.state),
        (unsigned)level.corrections, (unsigned long)stall_events,
        (unsigned)task.resyncs);
    if (bad && bad != last_bad_report) {
        last_bad_report = bad;
        Log("BAD,%lu,%s\r\n", (unsigned long)now, K230_LastLine());
    }
}

static void InitTimer(void)
{
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 71;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 49;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();
    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK) Error_Handler();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM2) {

        if (control_stalled) return;
        if (HAL_GetTick() - control_heartbeat >= CONTROL_STALL_MS) {
            MotorCtrl_Stop(&yaw);
            MotorCtrl_Stop(&pitch);
            control_stalled = 1;
            return;
        }
        MotorCtrl_Update(&yaw);
        MotorCtrl_Update(&pitch);
    }
}

static int32_t DegreesToPulses(int degrees, int32_t pulses_per_turn)
{
    return (int32_t)degrees * pulses_per_turn / 360;
}

static int32_t ScanPitchGoal(int degrees)
{
    int32_t goal;
    int32_t offset = DegreesToPulses(degrees, PITCH_PULSES_PER_TURN);
    if (SEARCH_RELATIVE_MODE && search_base_valid) {
        goal = search_pitch_base + offset;
    } else {
        goal = offset;
    }
    if (goal > pitch_limit) goal = pitch_limit;
    if (goal < -pitch_limit) goal = -pitch_limit;
    return goal;
}

static void TrackAxis(MotorCtrl_TypeDef *motor, TrackControl *control,
                      int error, int half, int32_t limit, uint32_t now,
                      const TrackTuning *tuning)
{
    int32_t speed = TrackControl_Update(control, error, half, task.sequence, now, tuning);
    int32_t magnitude = speed < 0 ? -speed : speed;
    uint16_t period;
    if (magnitude == 0 || (speed > 0 && motor->position >= limit) ||
        (speed < 0 && motor->position <= -limit)) {
        MotorCtrl_Stop(motor);
        if (magnitude != 0) TrackControl_Reset(control);
        return;
    }

    period = (uint16_t)(1000000u / (uint32_t)magnitude);
    MotorCtrl_Move(motor, speed > 0 ? limit : -limit, period);
}

static void ApplyMotion(uint32_t now)
{
    if (guard_hold || control_stalled) {
        TrackControl_Reset(&yaw_control);
        TrackControl_Reset(&pitch_control);
        MotorCtrl_Stop(&yaw);
        MotorCtrl_Stop(&pitch);
        return;
    }
    if (task.motion != MOTION_TRACK) {
        TrackControl_Reset(&yaw_control);
        TrackControl_Reset(&pitch_control);
    }
    if (task.motion == MOTION_SCAN) {
        MotorCtrl_Move(&yaw, DegreesToPulses(task.yaw_deg, YAW_PULSES_PER_TURN), SCAN_PULSE_US);
        if (task.mode == 'A')

            MotorCtrl_Move(&pitch, DegreesToPulses(task.pitch_deg, PITCH_PULSES_PER_TURN), SCAN_PULSE_US);
        else
            MotorCtrl_Move(&pitch, ScanPitchGoal(task.pitch_deg), SCAN_PULSE_US);
    } else if (task.motion == MOTION_TRACK) {
        TrackAxis(&yaw, &yaw_control, task.frame.x - task.frame.width / 2, task.frame.width / 2, yaw_limit, now, &yaw_tuning);
        TrackAxis(&pitch, &pitch_control,
                  (task.frame.y - task.frame.height / 2) * pitch_track_sign,
                  task.frame.height / 2, pitch_limit, now, &pitch_tuning);
    } else {
        MotorCtrl_Stop(&yaw);
        MotorCtrl_Stop(&pitch);
    }
}

static void Line(uint8_t page, char *line)
{
    unsigned i = 0;
    while (i < 16 && line[i]) ++i;
    while (i < 16) line[i++] = ' ';
    line[16] = 0;
    memcpy(display_lines[page / 2], line, 17);
}

static void DisplayStep(uint32_t now)
{
    unsigned count;
    if (now - last_pixel < 2u) return;
    last_pixel = now;
    for (count = 0; count < 64; ++count) {
        unsigned row = display_cursor / 16u, col = display_cursor % 16u;
        display_cursor = (display_cursor + 1u) % 64u;
        if (displayed[row][col] != display_lines[row][col]) {
            OLED_ShowChar(col * 8u, row * 2u, (uint8_t)display_lines[row][col], 16);
            displayed[row][col] = display_lines[row][col];
            break;
        }
    }
}

#if CONTEST_MODE != 'M'
static void FormatIds(char *line, const char *label, uint16_t ids)
{
    char *first = line + strlen(label);
    char *next = first;
    unsigned id;
    strcpy(line, label);
    for (id = 0; id < 10; ++id) {
        if (ids & (1u << id)) *next++ = (char)('0' + id);
    }
    if (next == first) *next++ = '-';
    *next = '\0';
}
#endif

static void Show(void)
{
    char line[32];
#if CONTEST_MODE == 'M'
    (void)frame.x;
    (void)jog_active;
    sprintf(line, "M MPU %s", imu_ok ? "OK" : "ERROR");
    Line(0, line);
    sprintf(line, "AX:%d", imu_data.acc_x); Line(2, line);
    sprintf(line, "AY:%d", imu_data.acc_y); Line(4, line);
    sprintf(line, "AZ:%d", imu_data.acc_z); Line(6, line);
#else
    const char *state = state_names[task.state];
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - task.started;
    int vision_timed_out = now - last_vision >= 1000u;
    (void)imu_ok;
    if (level_active && !level_complete && !task.fault) {
        sprintf(line, "LEVEL:%s", LevelStateName(level.state));
        Line(0, line);
        sprintf(line, "P:%+.1f V:%s", optical_pitch, imu_ok ? "OK" : "--");
        Line(2, line);
        sprintf(line, "N:%u/%u", level.corrections, (unsigned)LEVEL_MAX_CORRECTIONS);
        Line(4, line);
        sprintf(line, "IMU:%s", imu_ok ? "VALID" : "WAIT");
        Line(6, line);
        return;
    }
    if (task.fault) state = fault_names[task.fault];
    else if (task.mode == 'C' && !Contest_Ended(&task) && task.scoring) state = "MOVE NOW";
    else if (task.mode == 'B' && task.acquire_failed && !Contest_Ended(&task)) state = "LOCK FAILED";

    if ((level_warn || (level_active && level_complete)) && (int32_t)(now - level_ok_until) <= 0) {
        if (level_warn) {
            sprintf(line, "LVL %s", Level_FaultName(level.fault));
            Line(0, line);
            sprintf(line, "P:%+.2f", optical_pitch);
            Line(2, line);
            sprintf(line, "ZERO:%ld", (long)pitch_zero_offset);
            Line(4, line);
            sprintf(line, "RUN ANYWAY");
            Line(6, line);
            return;
        }
        sprintf(line, "LEVEL OK");
        Line(0, line);
        sprintf(line, "P:%+.2f", PitchAverage());
        Line(2, line);
        sprintf(line, "ZERO:%ld", (long)pitch_zero_offset);
        Line(4, line);
        sprintf(line, "WAIT K230");
        Line(6, line);
        return;
    }
    sprintf(line, "%c %s", CONTEST_MODE, CONTEST_MODE == 'J' ?
            (jog_active ? "JOG" : "JOG DONE") : !MOTION_CALIBRATED && CONTEST_MODE != 'T' ?
            "CAL REQUIRED" : state);
    if (CONTEST_MODE == 'F' && MOTION_CALIBRATED) {
        if (!task.fault && task.state == TASK_OCCLUDED) state = "LOST WAIT";
        else if (!task.fault && task.state == TASK_HOLD) state = "CENTER";
        if (strlen(state) <= 11u) sprintf(line, "%s ID:%u", state, task.id);
        else strcpy(line, state);
    }
    Line(0, line);
    if (task.mode != 'F') {
        if (task.mode == 'A') FormatIds(line, "ID:", task.ids);
        else sprintf(line, "ID:%u %s", task.id, task.centered ? "CENTER" : "");
        Line(2, line);
    }
#if TRACK_DIAG_DISPLAY
    if (vision_timed_out)
        sprintf(line, "NO K230 B%u", (unsigned)(K230_BadLines() % 10000u));
    else
        sprintf(line, "X:%d Y:%d F%u", frame.x, frame.y,
                (unsigned)(follow_diag.fps_x10 / 10u));
#else
    sprintf(line, "X:%d Y:%d", frame.x, frame.y);
#endif
    Line(task.mode == 'F' ? 2 : 4, line);
    if (task.mode == 'F') {
        FormatIds(line, "NOW:", vision_timed_out || frame.mode == VISION_FAULT ? 0 : frame.ids);
        Line(4, line);
        FormatIds(line, "SEEN:", seen_ids);
    }
    else if (task.mode == 'B') sprintf(line, "HOLD:%lums", (unsigned long)task.hold_ms);
    else if (task.mode == 'D') sprintf(line, "PASS:%u/%u", task.d_passes, task.d_trials);
    else if (CONTEST_MODE == 'J') sprintf(line, "STEP:%ld", (long)(JOG_AXIS ? pitch.position : yaw.position));
    else if (task.mode == 'C' && task.have_sequence && !Contest_Ended(&task)) {
        uint32_t end = task.scoring ? ACQUIRE_MS + C_SCORE_MS : ACQUIRE_MS;
        sprintf(line, "%s:%lus", task.scoring ? "SCORE" : "READY", (unsigned long)((end - elapsed + 999u) / 1000u));
    } else sprintf(line, "LOCK:%lums", (unsigned long)task.lock_ms);
    Line(6, line);
#endif
}

static void PitchPush(float value)
{
    pitch_hist[pitch_hist_i] = value;
    pitch_hist_i = (uint8_t)((pitch_hist_i + 1u) % LEVEL_PITCH_WINDOW);
    if (pitch_hist_n < LEVEL_PITCH_WINDOW) ++pitch_hist_n;
}

static float PitchAverage(void)
{
    float sum = 0.0f;
    uint8_t i;
    if (!pitch_hist_n) return optical_pitch;
    for (i = 0; i < pitch_hist_n; ++i) sum += pitch_hist[i];
    return sum / (float)pitch_hist_n;
}

static int PollImu(uint32_t now, uint16_t period_ms)
{
    float dt;
    uint8_t status;
    float optical;
    if (now - last_imu < period_ms) return imu_ok;
    dt = (float)(now - last_imu) / 1000.0f;
    last_imu = now;
    status = MPU6050_ReadData(&imu_data, dt);
    if (status == MPU_READ_OK && MPU6050_GetOpticalPitch(&imu_data, &optical) == 0) {
        optical_pitch = optical;
        PitchPush(optical);
        last_valid_imu = now;
        imu_ok = 1;
        return 1;
    }
    imu_ok = 0;
    return 0;
}

static void GuardPitchAngle(uint32_t now)
{
    float optical;
    if (!level_complete) return;
    if (now - last_valid_imu > LEVEL_SENSOR_LOST_MS) {

        MotorCtrl_Stop(&yaw);
        MotorCtrl_Stop(&pitch);
        if (!guard_hold) {
            guard_hold = 1;
            pitch_hist_n = 0;
            Log("GUARD,HOLD,%lu,imu silent\r\n", (unsigned long)now);
        }
        return;
    }
    if (guard_hold) {
        if (!imu_ok) return;
        guard_hold = 0;
        guard_trip = 0;
        Log("GUARD,RESUME,%lu\r\n", (unsigned long)now);
    }
    if (!imu_ok || !pitch_hist_n) return;
    optical = PitchAverage();
    if (optical > (float)PITCH_LIMIT_DEG + GUARD_MARGIN_DEG ||
        optical < -((float)PITCH_LIMIT_DEG + GUARD_MARGIN_DEG)) {
        if (guard_trip < 255u) ++guard_trip;
        if (guard_trip < GUARD_TRIP_SAMPLES) return;
        MotorCtrl_Stop(&yaw);
        MotorCtrl_Stop(&pitch);
        if (task.fault == FAULT_NONE) {
            Contest_Fail(&task, FAULT_PITCH_ANGLE, now);
            Log("FAULT,PITCH_ANGLE,%lu,%.1f\r\n", (unsigned long)now, optical);
        }
        return;
    }
    guard_trip = 0;
}

static void LevelAbortSoft(uint32_t now)
{
    uint8_t imu_dead = (uint8_t)(level.fault == LEVEL_FAULT_SENSOR);
    level_active = 0;
    MotorCtrl_Stop(&yaw);
    MotorCtrl_Stop(&pitch);
    if (level.up_known) pitch_track_sign = (int8_t)(-level.up_cmd);
    if (!imu_dead) {
        pitch_zero_offset = pitch.position;
        MotorCtrl_Rezero(&pitch);
        level_complete = 1;
        guard_trip = 0;
        pitch_hist_n = 0;
    } else {
        level_complete = 0;
    }
    level_warn = 1;
    level_ok_until = now + 3000u;
    Contest_Init(&task, CONTEST_MODE == 'T' ? 'B' : CONTEST_MODE, CONTEST_TARGET_ID, now);
    Log("LEVEL,SOFT,%lu,%s,%s,SIGN=%d,ZERO=%ld,IMU=%u,DIR=%d\r\n", (unsigned long)now,
        Level_FaultName(level.fault), level.reason ? level.reason : "",
        (int)pitch_track_sign, (long)pitch_zero_offset, imu_dead ? 0u : 1u,
        level.up_known ? (int)level.up_cmd : 0);
}

static int RunLevelling(uint32_t now)
{
    LevelInput in;
    if (!level_active || level_complete) return 0;

    in.imu_valid = PollImu(now, LEVEL_SAMPLE_MS);
    in.pitch_deg = PitchAverage();
    in.position = pitch.position;
    in.arrived = (pitch.position == pitch.goal);

    MotorCtrl_Stop(&yaw);
    Level_Update(&level, &in, now);

    if (Level_HasFault(&level)) {
        MotorCtrl_Stop(&pitch);
        LevelAbortSoft(now);
        return 0;
    }
    if (Level_Ready(&level)) {

        MotorCtrl_Stop(&pitch);
        pitch_zero_offset = pitch.position;
        MotorCtrl_Rezero(&pitch);
        level_complete = 1;
        guard_trip = 0;
        pitch_track_sign = (int8_t)(-level.up_cmd);
        level_ok_until = now + 3000u;
        Contest_Init(&task, CONTEST_MODE == 'T' ? 'B' : CONTEST_MODE,
                     CONTEST_TARGET_ID, now);
        Log("LEVEL,OK,%lu,OFFSET=%ld,UP=%d,FLIPS=%u,P=%.2f\r\n", (unsigned long)now,
            (long)pitch_zero_offset, (int)level.up_cmd, level.direction_flips,
            PitchAverage());
        return 0;
    }
    if (Level_WantsMotion(&level))
        MotorCtrl_Move(&pitch, level.goal, level.period_us);
    else
        MotorCtrl_Stop(&pitch);
    return 1;
}

void App_Init(void)
{
    uint32_t now;
    uint8_t level_imu_failed = 0;
    MX_GPIO_Init();
    MX_USART1_UART_Init();
    MotorCtrl_Init(&yaw, &hmotor2, YAW_POSITIVE_CW);
    MotorCtrl_Init(&pitch, &hmotor1, PITCH_POSITIVE_CW);
    OLED_Init();
    OLED_Clear();
    K230_Init();
    now = HAL_GetTick();
    Diag_Init(&follow_diag, now);
    level_active = 0;
    level_complete = 0;
    if (CONTEST_MODE == 'M') {
        if (MPU6050_Init() != 0) imu_ok = 0;
        last_imu = now;
    } else if (CONTEST_MODE != 'J' && CONTEST_MODE != 'T') {
        if (MPU6050_Init() != 0) level_imu_failed = 1;
        else {
            (void)MPU6050_CalibrateGyro(&imu_bias, 32);
            now = HAL_GetTick();
            last_imu = now;
            last_valid_imu = now;
            if (PITCH_AUTO_LEVEL) {
                level_active = 1;
                Level_Init(&level, now);
            } else {
                level_complete = 1;
                guard_hold = 1;
            }
        }
    }
    control_heartbeat = HAL_GetTick();
    InitTimer();
    memset(display_lines, ' ', sizeof(display_lines));
    yaw_limit = DegreesToPulses(YAW_LIMIT_DEG, YAW_PULSES_PER_TURN);
    pitch_limit = DegreesToPulses(PITCH_LIMIT_DEG, PITCH_PULSES_PER_TURN);
    frame.x = frame.y = -1;
    frame.ids = seen_ids = 0;
    last_vision = now;
    last_status = now;
    Contest_Init(&task, CONTEST_MODE == 'T' ? 'B' : CONTEST_MODE, CONTEST_TARGET_ID, now);
    if (level_imu_failed) {
        if (PITCH_AUTO_LEVEL) {
            level.fault = LEVEL_FAULT_SENSOR;
            level.reason = "mpu init failed";
            LevelAbortSoft(now);
        } else {
            Contest_Fail(&task, FAULT_LEVEL_IMU, now);
        }
    }
    Log("BOOT,%c,%d,CAL=%d,ONE_WAY=%d,LEVEL=%d\r\n",
        CONTEST_MODE, CONTEST_TARGET_ID, MOTION_CALIBRATED, VISION_ONE_WAY, level_active);
    Show();
}

void App_Update(void)
{
    uint32_t now = HAL_GetTick();
    VisionFrame received;
    int new_frame = K230_Read(&received);
    enum TaskState previous = task.state;
    uint8_t trials = task.d_trials;
    uint8_t locked = task.locked;
    uint8_t scoring = task.scoring;
    uint16_t sequence = task.sequence;
    int arrived;
    const char *command;
    char id_command[8];

    control_heartbeat = now;
    if (control_stalled) {
        control_stalled = 0;
        ++stall_events;
        TrackControl_Reset(&yaw_control);
        TrackControl_Reset(&pitch_control);
        MotorCtrl_Stop(&yaw);
        MotorCtrl_Stop(&pitch);
        if (now - last_stall_log >= 1000u) {
            last_stall_log = now;
            Log("CTRL,STALL,%lu,%lu\r\n", (unsigned long)now, (unsigned long)stall_events);
        }
    }
    if (new_frame) {
        frame = received;
        if (frame.mode != VISION_FAULT) seen_ids |= frame.ids;
        last_vision = now;
        Diag_OnFrame(&follow_diag, now);
    }
    ReportFollowDiag(now);
    ReportStatus(now);

    if (RunLevelling(now)) {
        if (now - last_display >= 200u) { last_display = now; Show(); }
        UART_LogPoll();
        DisplayStep(now);
        return;
    }
    if (level_complete) {
        PollImu(now, LEVEL_SAMPLE_MS);
        GuardPitchAngle(now);
    }

    if (CONTEST_MODE == 'M') {
        float dt;
        if (now - last_imu >= 100) {
            dt = (float)(now - last_imu) / 1000.0f;
            last_imu = now;
            imu_ok = MPU6050_ReadData(&imu_data, dt) == MPU_READ_OK;
            if (imu_ok) (void)MPU6050_GetOpticalPitch(&imu_data, &optical_pitch);
        }
    } else if (CONTEST_MODE == 'J') {
        if (!jog_started && now >= 1500u) {
            jog_started = jog_active = 1;
            MotorCtrl_Move(JOG_AXIS ? &pitch : &yaw, JOG_PULSES, JOG_PULSE_US);
        }
        if (jog_started && yaw.position == yaw.goal && pitch.position == pitch.goal) jog_active = 0;
    } else if ((MOTION_CALIBRATED || CONTEST_MODE == 'T') && (new_frame || now - last_update >= 10u)) {
        last_update = now;
        arrived = yaw.position == yaw.goal && pitch.position == pitch.goal;
        Contest_Update(&task, new_frame ? &received : 0, now, arrived);

        if (previous != task.state && task.state == TASK_SEARCH) {
            search_pitch_base = pitch.position;
            search_base_valid = 1;
        } else if (task.state != TASK_SEARCH && task.state != TASK_OCCLUDED) {
            search_base_valid = 0;
        }
        if (CONTEST_MODE != 'T') ApplyMotion(now);
        if (task.motion == MOTION_TRACK)
            Diag_OnSpeed(&follow_diag, yaw_control.speed, pitch_control.speed);
        if (previous != task.state)
            Log("STATE,%lu,%s,FAULT=%s\r\n", (unsigned long)now, state_names[task.state], fault_names[task.fault]);
        if (!locked && task.locked)
            Log("LOCK,%lu,%u,%lu\r\n", (unsigned long)now, task.id, (unsigned long)task.lock_ms);
        if (trials != task.d_trials)
            Log("RECAPTURE_EST,%u,%u,%lu\r\n", task.d_trials, task.d_passes, (unsigned long)task.d_last_ms);
        if (!scoring && task.scoring) Log("SCORE_START,%lu\r\n", (unsigned long)now);
        if (new_frame && task.have_sequence && sequence != task.sequence)
            Log("OBS,%lu,%u,%d,%d,%u\r\n", (unsigned long)now, task.sequence, task.frame.x, task.frame.y, task.frame.ids);
        if (previous != task.state && Contest_Ended(&task))
            Log("RESULT,%c,%u,%lu,%lu,%u,%u,%u,DROP=%lu\r\n", task.mode, task.ids,
                   (unsigned long)task.lock_ms, (unsigned long)task.hold_ms,
                   task.left_view, task.d_passes, task.d_trials, (unsigned long)UART_LogDropped());
    }

    if (!VISION_ONE_WAY && CONTEST_MODE != 'M' && now - last_command >= 200u) {
        last_command = now;
        command = (MOTION_CALIBRATED || CONTEST_MODE == 'T') && CONTEST_MODE != 'J' ?
                  Contest_Command(&task) : "STOP\n";
        if (command[0] == 'I') {
            sprintf(id_command, "ID,%u\n", task.id);
            command = id_command;
        }
        if (!K230_Send(command)) {
            Contest_Fail(&task, FAULT_TX, now);
            MotorCtrl_Stop(&yaw);
            MotorCtrl_Stop(&pitch);
        }
    }
    if (now - last_display >= 200u) {
        last_display = now;
        Show();
    }
    UART_LogPoll();
    DisplayStep(now);
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.HSIState = RCC_HSI_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
