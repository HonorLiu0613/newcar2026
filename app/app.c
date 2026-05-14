#include "app.h"

#include "chassis.h"
#include "crsf.h"
#include "main.h"
#include "servo.h"
#include "vision.h"
#include <stdbool.h>
#include <stdint.h>

#define APP_SERVO_STICK_MAX          1000.0f
#define APP_SERVO_DEADZONE           20
#define APP_SERVO_MAX_RATE_DPS       30.0f
#define APP_SERVO_UPDATE_PERIOD_MS   20U
#define APP_SERVO_MAX_STEP_MS        100U

#define APP_SERVO1_MIN_DEG           0.0f
#define APP_SERVO1_MAX_DEG           240.0f
#define APP_SERVO2_MIN_DEG           40.0f
#define APP_SERVO2_MAX_DEG           200.0f
#define APP_SERVO3_INIT_DEG          120.0f
#define APP_SERVO3_MIN_DEG           90.0f
#define APP_SERVO3_MAX_DEG           (APP_SERVO3_INIT_DEG + 10.0f)
#define APP_SERVO5_MIN_DEG           110.0f
#define APP_SERVO5_MAX_DEG           150.0f

#define APP_SERVO1_LIMIT_ZONE_MIN    80.0f
#define APP_SERVO1_LIMIT_ZONE_MAX    170.0f
#define APP_SERVO23_ZONE_MIN_DEG     110.0f

#define APP_VISION_TARGET_ID         VISION_TARGET_ANY

static uint32_t servo_last_tick = 0U;
static int16_t auto_collect_last_sd = 0;
static int16_t collector_last_sc = -1;
static bool app_initialized = false;

/* 限制浮点数范围，避免目标角度越过舵机允许行程。 */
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

/* 判断目标角度与当前角度是否存在需要下发的新变化。 */
static bool App_AngleChanged(float a, float b)
{
    float diff = a - b;

    if (diff < 0.0f) {
        diff = -diff;
    }

    return diff >= 0.01f;
}

static bool App_Servo1InLimitZone(float angle)
{
    return (angle >= APP_SERVO1_LIMIT_ZONE_MIN) && (angle <= APP_SERVO1_LIMIT_ZONE_MAX);
}

/* 底盘控制优先级最高：SA 解锁时本帧只执行底盘，避免摇杆同时驱动机械臂。 */
static bool App_UpdateChassisControl(void)
{
    chassis_update(&rc);

    if (rc.SA_mode == SA_mode_unlock_chassis) {
        servo_last_tick = HAL_GetTick();
        return true;
    }

    return false;
}

/* 即使自动采摘被高优先级功能阻塞，也持续跟踪 SD 复位状态。 */
static void App_UpdateAutoCollectSwitchState(void)
{
    if (rc.SD_mode == 0) {
        auto_collect_last_sd = 0;
    }
}

static void App_UpdateCollectorServo(void)
{
    int16_t collector_state = (rc.SC_mode == 0) ? 0 : 1;

    if (collector_state == collector_last_sc) {
        return;
    }

    if (collector_state == 0) {
        Servo_SetCollectorUpper();
    } else {
        Servo_SetCollectorLower();
    }

    collector_last_sc = collector_state;
}

/* 初始化应用层控制，使机械臂先进入原工程自动采集使用的安全初始姿态。 */
static void App_Init(void)
{
    if (app_initialized) {
        return;
    }

    Servo_initialization();
    (void)Vision_StartModeA();
    servo_last_tick = HAL_GetTick();
    app_initialized = true;
}

/* 根据摇杆偏移、时间间隔和舵机限位计算下一次目标角度。 */
static float App_ApplyStickDelta(float angle, int16_t stick, float min_angle,
                                 float max_angle, float dt_sec)
{
    float normalized;

    /* 自复位摇杆接近中点时保持当前角度不变。 */
    if ((stick > -APP_SERVO_DEADZONE) && (stick < APP_SERVO_DEADZONE)) {
        return angle;
    }

    /* 摇杆偏移量线性映射为舵机速度，最大不超过 30 度/秒。 */
    normalized = (float)stick / APP_SERVO_STICK_MAX;
    normalized = App_ClampFloat(normalized, -1.0f, 1.0f);

    angle += normalized * APP_SERVO_MAX_RATE_DPS * dt_sec;
    return App_ClampFloat(angle, min_angle, max_angle);
}

/* 根据 SB 开关状态和摇杆输入更新 1/2/3 号舵机。 */
static void App_UpdateManualServo(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt_ms;
    uint16_t move_time;
    float dt_sec;
    float next_angle01;
    float next_angle02;
    float next_angle03;
    float next_angle05;

    /* 第一帧只用于建立限速计算的时间基准。 */
    if (servo_last_tick == 0U) {
        servo_last_tick = now;
        return;
    }

    /* SB=0 时启用手动舵机微调，其余档位均锁定该功能。 */
    if ((rc.SB_mode != 0) && (rc.SB_mode != 2)) {
        servo_last_tick = now;
        return;
    }

    /* 限制指令刷新频率，保证每次角度增量有稳定的时间间隔。 */
    dt_ms = now - servo_last_tick;
    if (dt_ms < APP_SERVO_UPDATE_PERIOD_MS) {
        return;
    }
    servo_last_tick = now;

    if (dt_ms > APP_SERVO_MAX_STEP_MS) {
        dt_ms = APP_SERVO_MAX_STEP_MS;
    }

    /* 舵机运动时间跟随本次控制周期。 */
    move_time = (uint16_t)dt_ms;
    dt_sec = (float)dt_ms / 1000.0f;

    if (rc.SB_mode == 2) {
        next_angle05 = App_ApplyStickDelta(angle05, rc.right_y,
                                           APP_SERVO5_MIN_DEG,
                                           APP_SERVO5_MAX_DEG,
                                           dt_sec);
        if (App_AngleChanged(next_angle05, angle05)) {
            Servo_Do(5, next_angle05, move_time);
        }
        return;
    }

    /* 1/2/3 号舵机限位与 servo.c 中的限制保持一致。 */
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
    if (App_Servo1InLimitZone(next_angle01)) {
        if (next_angle02 < APP_SERVO23_ZONE_MIN_DEG) {
            next_angle02 = APP_SERVO23_ZONE_MIN_DEG;
        }
        if (next_angle03 < APP_SERVO23_ZONE_MIN_DEG) {
            next_angle03 = APP_SERVO23_ZONE_MIN_DEG;
        }
    }

    /* 实际舵机运动统一通过 servo 模块下发。 */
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

/* SD=0 时只消费视觉数据，更新 common_id/x_sxt/y_sxt/l_sxt，不驱动舵机。 */
static void App_UpdateVisionOnly(void)
{
    if (rc.SD_mode == 0) {
        Vision_Target target;

        (void)Vision_ProcessData(APP_VISION_TARGET_ID, &target);
    }
}

/* 检测 SD 开关上升沿，锁定手动控制并执行一次通用采集。 */
static bool App_HandleAutoCollect(void)
{
    if (rc.SD_mode == 0) {
        auto_collect_last_sd = 0;
        return false;
    }

    if (auto_collect_last_sd == 0) {
        auto_collect_last_sd = rc.SD_mode;

        Servo_RunSdSequence();
        (void)Vision_StartModeA();

        /* 采集期间会阻塞一段时间，结束后重置手动舵机限速基准。 */
        servo_last_tick = HAL_GetTick();
    }

    return true;
}

void app_loop_once(void)
{
    App_Init();
    App_UpdateVisionOnly();

    /* 消费一帧已解码的 CRSF 数据，并执行一次应用层控制。 */
    if (rc.ready) {
        rc.ready = 0U;
        App_UpdateAutoCollectSwitchState();
        App_UpdateCollectorServo();

        if (rc.SB_mode == 2) {
            App_UpdateManualServo();
            return;
        }

        if (App_UpdateChassisControl()) {
            return;
        }

        App_UpdateManualServo();
        if ((rc.SB_mode == 0) || (rc.SB_mode == 2)) {
            return;
        }

        (void)App_HandleAutoCollect();
    }
}

void app_entry(void)
{
    App_Init();

    /* 应用层拥有的无限循环入口。 */
    while (1) {
        app_loop_once();
    }
}
