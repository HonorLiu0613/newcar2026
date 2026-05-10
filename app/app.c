#include "app.h"

#include "crsf.h"
#include "main.h"
#include "servo.h"
#include <stdbool.h>
#include <stdint.h>

#define APP_SERVO_STICK_MAX          1000.0f
#define APP_SERVO_DEADZONE           20
#define APP_SERVO_MAX_RATE_DPS       30.0f
#define APP_SERVO_UPDATE_PERIOD_MS   20U
#define APP_SERVO_MAX_STEP_MS        100U

#define APP_SERVO1_MIN_DEG           0.0f
#define APP_SERVO1_MAX_DEG           240.0f
#define APP_SERVO2_MIN_DEG           50.0f
#define APP_SERVO2_MAX_DEG           220.0f
#define APP_SERVO3_MIN_DEG           30.0f
#define APP_SERVO3_MAX_DEG           180.0f

static uint32_t servo_last_tick = 0U;

static float App_ClampFloat(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static bool App_AngleChanged(float a, float b)
{
    float diff = a - b;

    if (diff < 0.0f) {
        diff = -diff;
    }

    return diff >= 0.01f;
}

static float App_ApplyStickDelta(float angle, int16_t stick, float min_angle,
                                 float max_angle, float dt_sec)
{
    float normalized;

    if ((stick > -APP_SERVO_DEADZONE) && (stick < APP_SERVO_DEADZONE)) {
        return angle;
    }

    normalized = (float)stick / APP_SERVO_STICK_MAX;
    normalized = App_ClampFloat(normalized, -1.0f, 1.0f);

    angle += normalized * APP_SERVO_MAX_RATE_DPS * dt_sec;
    return App_ClampFloat(angle, min_angle, max_angle);
}

static void App_UpdateManualServo(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt_ms;
    uint16_t move_time;
    float dt_sec;
    float next_angle01;
    float next_angle02;
    float next_angle03;

    if (servo_last_tick == 0U) {
        servo_last_tick = now;
        return;
    }

    if (rc.SB_mode != 0) {
        servo_last_tick = now;
        return;
    }

    dt_ms = now - servo_last_tick;
    if (dt_ms < APP_SERVO_UPDATE_PERIOD_MS) {
        return;
    }
    servo_last_tick = now;

    if (dt_ms > APP_SERVO_MAX_STEP_MS) {
        dt_ms = APP_SERVO_MAX_STEP_MS;
    }

    move_time = (uint16_t)dt_ms;
    dt_sec = (float)dt_ms / 1000.0f;

    next_angle01 = App_ApplyStickDelta(angle01, rc.left_x,
                                       APP_SERVO1_MIN_DEG,
                                       APP_SERVO1_MAX_DEG,
                                       dt_sec);
    next_angle02 = App_ApplyStickDelta(angle02, rc.right_x,
                                       APP_SERVO2_MIN_DEG,
                                       APP_SERVO2_MAX_DEG,
                                       dt_sec);
    next_angle03 = App_ApplyStickDelta(angle03, rc.right_y,
                                       APP_SERVO3_MIN_DEG,
                                       APP_SERVO3_MAX_DEG,
                                       dt_sec);

    if (App_AngleChanged(next_angle01, angle01)) {
        Servo_Do(1, next_angle01, move_time);
    }
    if (App_AngleChanged(next_angle02, angle02)) {
        Servo_Do(2, next_angle02, move_time);
    }
    if (App_AngleChanged(next_angle03, angle03)) {
        Servo_Do(3, next_angle03, move_time);
    }
}

void app_loop_once(void)
{
    if (rc.ready) {
        rc.ready = 0U;
        App_UpdateManualServo();
    }
}

void app_entry(void)
{
    while (1) {
        app_loop_once();
    }
}
