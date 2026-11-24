#include "color_track.h"
#include "servo.h"
#include "vision.h"

#define TRACK_CENTER_X          320
#define TRACK_CENTER_Y          240
#define TRACK_DEADBAND_PX       12
#define TRACK_PERIOD_MS         50U
#define TRACK_STALE_MS          250U
#define TRACK_KEEPALIVE_MS      400U
#define TRACK_STABLE_FRAMES     5U
#define TRACK_GAIN_DPS_PER_PX   0.10f
#define TRACK_MAX_RATE_DPS      15.0f
/* 沿用已有 track_control 的方向；实机误差增大时反转相应符号。 */
#define TRACK_X_DIRECTION       (-1.0f)
#define TRACK_Y_DIRECTION       (1.0f)

static ColorTrack_State state = COLOR_TRACK_OFF;
static uint8_t session = 0U;
static uint32_t last_command_tick;
static uint8_t stable_frames = 0U;
static uint8_t last_mask = 0U;
static uint32_t last_step = 0U;
static uint32_t last_target_tick = 0U;

static float Clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

static float Step(int error, float direction)
{
    if (error >= -TRACK_DEADBAND_PX && error <= TRACK_DEADBAND_PX) {
        return 0.0f;
    }
    /* 减去死区，减小临界位置的来回摆动。固定 50 ms 步长，不积累丢帧时间。 */
    error += error > 0 ? -TRACK_DEADBAND_PX : TRACK_DEADBAND_PX;
    return Clamp((float)error * TRACK_GAIN_DPS_PER_PX,
                 -TRACK_MAX_RATE_DPS, TRACK_MAX_RATE_DPS) * direction * (TRACK_PERIOD_MS / 1000.0f);
}

static void LoseTarget(void)
{
    stable_frames = 0U;
    last_mask = 0U;
    if (state == COLOR_TRACK_FOLLOW || state == COLOR_TRACK_LOCKED) {
        state = COLOR_TRACK_LOST;
    }
}

ColorTrack_State ColorTrack_GetState(void)
{
    return state;
}

bool ColorTrack_IsLocked(void)
{
    return state == COLOR_TRACK_LOCKED && HAL_GetTick() - last_target_tick <= TRACK_STALE_MS;
}

static void MoveToward(int error_x, int error_y)
{
    float next_x = Clamp(angle01 + Step(error_x, TRACK_X_DIRECTION), 0.0f, 240.0f);
    float min_y = (next_x >= 80.0f && next_x <= 170.0f) ? 110.0f : 90.0f;
    /* 保留本工程的底座中央区域约束；肩关节过低时拒绝进入该区域。 */
    if (next_x >= 80.0f && next_x <= 170.0f && (angle02 < 110.0f || angle03 < 110.0f)) {
        return;
    }
    float next_y = Clamp(angle03 + Step(error_y, TRACK_Y_DIRECTION), min_y, 130.0f);
    if (next_x != angle01) {
        Servo_Do(1U, next_x, TRACK_PERIOD_MS);
    }
    if (next_y != angle03) {
        Servo_Do(3U, next_y, TRACK_PERIOD_MS);
    }
}

void ColorTrack_Update(bool enabled)
{
    if (!enabled) {
        if (state != COLOR_TRACK_OFF) {
            state = COLOR_TRACK_OFF;
            (void)Vision_SetColorSession(0U);
            Vision_DiscardPending();
        }
        return;
    }
    uint32_t now = HAL_GetTick();
    if (state == COLOR_TRACK_OFF) {
        session = session == UINT8_MAX ? 1U : session + 1U;
        Vision_DiscardPending();
        stable_frames = 0U;
        last_mask = 0U;
        state = COLOR_TRACK_SEARCH;
        last_step = last_command_tick = now;
        (void)Vision_SetColorSession(session);
        return;
    }
    if (now - last_command_tick >= TRACK_KEEPALIVE_MS) {
        last_command_tick = now;
        (void)Vision_SetColorSession(session); /* 支持 K230 后开机或单独重启。 */
    }
    Vision_ColorPair pair;
    bool received = Vision_ReadColors(&pair);
    now = HAL_GetTick(); /* 必须晚于串口接收时间戳，包括读取期间发生的中断。 */
    if ((state == COLOR_TRACK_FOLLOW || state == COLOR_TRACK_LOCKED) &&
        now - last_target_tick > TRACK_STALE_MS) {
        LoseTarget();
    }
    if (!received || pair.session != session) {
        return;
    }
    uint8_t mask = pair.visible;
    if (pair.red.x >= 640U || pair.red.y >= 480U) mask &= ~VISION_RED_VISIBLE;
    if (pair.orange.x >= 640U || pair.orange.y >= 480U) mask &= ~VISION_ORANGE_VISIBLE;
    if (!mask || now - pair.received_ms > TRACK_STALE_MS) {
        LoseTarget();
        return;
    }
    last_target_tick = pair.received_ms;
    if (mask != last_mask) {
        stable_frames = 0U;
        last_mask = mask;
    }
    Vision_Point aim;
    switch (mask) {
    case VISION_RED_VISIBLE:    aim = pair.red; break;
    case VISION_ORANGE_VISIBLE: aim = pair.orange; break;
    default:
        /* 单臂只有一个指向；双色同时可见时，两者同等影响运动。 */
        aim.x = (pair.red.x + pair.orange.x) / 2U;
        aim.y = (pair.red.y + pair.orange.y) / 2U;
        break;
    }
    int error_x = (int)aim.x - TRACK_CENTER_X;
    int error_y = (int)aim.y - TRACK_CENTER_Y;
    if (error_x >= -TRACK_DEADBAND_PX && error_x <= TRACK_DEADBAND_PX &&
        error_y >= -TRACK_DEADBAND_PX && error_y <= TRACK_DEADBAND_PX) {
        if (stable_frames < TRACK_STABLE_FRAMES) {
            stable_frames++;
        }
        state = stable_frames == TRACK_STABLE_FRAMES ? COLOR_TRACK_LOCKED : COLOR_TRACK_FOLLOW;
        return;
    }
    state = COLOR_TRACK_FOLLOW;
    stable_frames = 0U;
    if (now - last_step >= TRACK_PERIOD_MS) {
        last_step = now;
        MoveToward(error_x, error_y);
    }
}
