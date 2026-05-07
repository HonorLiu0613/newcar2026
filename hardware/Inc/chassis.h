#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#include <stdint.h>
#include "crsf.h"

#define SA_mode_lock_chassis 0
#define SA_mode_unlock_chassis 1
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
/*
 * 麦轮底盘数据结构
 *
 * 硬件映射:
 *   TIM1_CH1 (PE9)  → 右前 FR, 方向 PE0 (RESET=前进)
 *   TIM1_CH2 (PE11) → 左前 FL, 方向 PE1 (SET=前进)
 *   TIM1_CH3 (PE13) → 左后 RL, 方向 PE2 (SET=前进)
 *   TIM1_CH4 (PE14) → 右后 RR, 方向 PE3 (RESET=前进)
 *
 *   PWM 经反相器: CCR=4000 停止, CCR=0 全速
 *   电机阈值 800 → CCR=3200 以下才转动
 */
struct chassis_data {
    int16_t fl_speed;
    int16_t fr_speed;
    int16_t rl_speed;
    int16_t rr_speed;
};

extern struct chassis_data chassis;

void chassis_init(void);
void chassis_update(const struct rc_data *rc);
void motor_drive(int16_t speed, uint32_t channel,
                        uint16_t dir_pin, uint8_t fwd_level);
#endif
