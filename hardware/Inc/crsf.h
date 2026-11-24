#ifndef __CRSF_H__
#define __CRSF_H__

#include <stdint.h>
#include <stdbool.h>

/* 接收机数据结构 */
struct rc_data {
    /* 16 通道原始值 (172~1811, 中位 992) */
    volatile uint16_t ch[16];

    /* 摇杆映射值 */
    volatile int16_t right_x;   /* CH0 右摇杆 X */
    volatile int16_t right_y;  /* CH1 右摇杆 Y */
    volatile int16_t left_y;    /* CH2 左摇杆 Y */
    volatile int16_t left_x;   /* CH3 左摇杆 X */
    /* 开关变量 */
    volatile int16_t  SA_mode, SB_mode;
    volatile int16_t  SC_mode, SD_mode;

    /* 新帧标志 主循环读完后手动清 0 */
    volatile uint8_t ready;
    volatile uint32_t received_ms; /* 最近一次完整、CRC 校验通过的通道帧 */
};

/* 全局接收机数据 */
extern struct rc_data rc;

/* API */
void rc_init(void);
void rc_rx_callback(uint16_t size);
bool rc_take_latest(struct rc_data *sample);

#endif
