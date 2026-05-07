/**
 * 麦克纳姆轮底盘控制
 *
 * 手柄映射:
 *   right_y  [-1000,1000]  前进 / 后退
 *   right_x  [-1000, 1000]   右移 / 左移
 *   left_x   [-1000,1000]  逆时针 / 顺时针 旋转
 *   left_y   [-1000,1000]  油门 (仅用正值, 0=停 1000=满速)
 * speed [0,1000] → CCR = 4000 - speed*4
 */

#include "main.h"
#include "chassis.h"
#include "tim.h"

struct chassis_data chassis;

/* ---- 常量 ---- */
#define DEADZONE    20
#define STICK_MAX   1000
#define PWM_MAX     4000

/* 方向引脚 */
#define DIR_PORT    GPIOE
#define DIR_FR_PIN  GPIO_PIN_0   /* 右前: RESET=前进, SET=后退 */
#define DIR_FL_PIN  GPIO_PIN_1   /* 左前: SET=前进,   RESET=后退 */
#define DIR_RL_PIN  GPIO_PIN_2   /* 左后: SET=前进,   RESET=后退 */
#define DIR_RR_PIN  GPIO_PIN_3   /* 右后: RESET=前进, SET=后退 */

/* ---- 辅助 ---- */
static inline int16_t deadzone(int16_t val, int16_t dz)
{
    if (val > dz)  return val - dz;
    if (val < -dz) return val + dz;
    return 0;
}

static inline int16_t abs16(int16_t x) { return x < 0 ? -x : x; }
static inline int16_t max16(int16_t a, int16_t b) { return a > b ? a : b; }

/* ---- 初始化 ---- */
void chassis_init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    /* 全部停止: CCR = 4000 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM_MAX);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, PWM_MAX);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, PWM_MAX);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, PWM_MAX);
}

/* ---- 单个电机驱动 ---- */
static void motor_drive(int16_t speed, uint32_t channel,
                        uint16_t dir_pin, uint8_t fwd_level)
{
    if (speed > 0) {
        /* 前进 */
        HAL_GPIO_WritePin(DIR_PORT, dir_pin, fwd_level);
    } else if (speed < 0) {
        /* 后退: 方向取反 */
        HAL_GPIO_WritePin(DIR_PORT, dir_pin, fwd_level ^ 1);
    } else {
        /* 停止 */
        __HAL_TIM_SET_COMPARE(&htim1, channel, PWM_MAX);
        return;
    }

    uint16_t s = (uint16_t)abs16(speed);

    uint16_t ccr = PWM_MAX - s * (PWM_MAX / STICK_MAX);
    __HAL_TIM_SET_COMPARE(&htim1, channel, ccr);
}

/* ---- 麦轮运动学更新 ---- */
void chassis_update(const struct rc_data *rc)
{
    if(rc->SA_mode == SA_mode_lock_chassis)
    return;
    /* 提取摇杆 */
    int16_t fwd    = deadzone(rc->right_y, DEADZONE);  /* 前后 */
    int16_t strafe = deadzone(rc->right_x, DEADZONE);  /* 左右平移 */
    int16_t rotate = deadzone(rc->left_x,  DEADZONE);  /* 自旋 */
    int16_t thr    = rc->left_y;                        /* 油门 */
    if (thr < 0) thr = 0; //负值不要

    /* 麦轮混合: X型辊子布局 */
    int16_t fl = fwd + strafe + rotate;
    int16_t fr = fwd - strafe - rotate;
    int16_t rl = fwd - strafe + rotate;
    int16_t rr = fwd + strafe - rotate;

    /* 等比限幅 */
    int16_t m = max16(abs16(fl),
                max16(abs16(fr),
                max16(abs16(rl), abs16(rr))));
    if (m > STICK_MAX) {
        fl = (int32_t)fl * STICK_MAX / m;
        fr = (int32_t)fr * STICK_MAX / m;
        rl = (int32_t)rl * STICK_MAX / m;
        rr = (int32_t)rr * STICK_MAX / m;
    }

    /* 油门缩放 */
    fl = (int32_t)fl * thr / STICK_MAX;
    fr = (int32_t)fr * thr / STICK_MAX;
    rl = (int32_t)rl * thr / STICK_MAX;
    rr = (int32_t)rr * thr / STICK_MAX;
    /* 方便后续调用 */
    chassis.fl_speed = fl;
    chassis.fr_speed = fr;
    chassis.rl_speed = rl;
    chassis.rr_speed = rr;

    /* 驱动四轮 */
    motor_drive(fl, TIM_CHANNEL_2, DIR_FL_PIN, GPIO_PIN_SET);   /* 左前 */
    motor_drive(fr, TIM_CHANNEL_1, DIR_FR_PIN, GPIO_PIN_RESET); /* 右前 */
    motor_drive(rl, TIM_CHANNEL_3, DIR_RL_PIN, GPIO_PIN_SET);   /* 左后 */
    motor_drive(rr, TIM_CHANNEL_4, DIR_RR_PIN, GPIO_PIN_RESET); /* 右后 */
}
