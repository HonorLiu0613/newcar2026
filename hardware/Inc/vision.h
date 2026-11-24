#ifndef __VISION_H__
#define __VISION_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "usart.h"
#include <stdbool.h>
#include <stdint.h>

#define RX_SIZE                 44U
#define VISION_FRAME_HEAD       0xAFU
#define VISION_FRAME_TAIL       0xFAU
#define VISION_TARGET_FRAME     0x07U
#define VISION_COLOR_PAIR_FRAME 0x08U
#define VISION_RED_VISIBLE      0x01U
#define VISION_ORANGE_VISIBLE   0x02U
/* 通用识别时不筛选类别，接收 K230 返回的任意模型 ID。 */
#define VISION_TARGET_ANY       0xFFU

typedef struct {
    uint8_t id;        /* 视觉识别出的目标类别 ID */
    uint16_t x;        /* 目标中心点 X 坐标 */
    uint16_t y;        /* 目标中心点 Y 坐标 */
    uint8_t area;      /* 目标面积/大小字段，沿用源工程 l_sxt 含义 */
    bool valid;        /* 当前结构体内的数据是否有效 */
    uint32_t received_ms; /* STM32 接收时间，用于拒绝过期视觉数据 */
    uint8_t session;   /* 双色模式回传的会话号；旧版视觉帧为 0 */
} Vision_Target;

typedef struct {
    uint16_t x, y;
} Vision_Point;

typedef struct {
    Vision_Point red, orange;
    uint8_t visible;         /* 两位分别描述这一张图中红、橙目标是否可用 */
    uint8_t session;
    uint32_t received_ms;
} Vision_ColorPair;

/* 消费一份经过校验的 08 号双目标报告，两种颜色来自同一次拍摄。 */
bool Vision_ReadColors(Vision_ColorPair *pair);

extern uint8_t start_QRB[10];
extern uint8_t start_QRC[10];
extern uint8_t start_MODA[10];
extern uint8_t start_MODB[10];
extern uint8_t stop_camera[10];

extern uint8_t rxbuffer_cam[RX_SIZE];
extern uint8_t data_buffer[RX_SIZE];
extern volatile bool resv_camera;
extern volatile uint32_t resv_times;
extern volatile uint32_t errortime;

extern uint8_t common_id;
extern uint16_t x_sxt;
extern uint16_t y_sxt;
extern uint8_t l_sxt;

/* 初始化视觉模块：绑定视觉串口、清空缓存，并启动一次空闲中断接收。 */
void Vision_Init(UART_HandleTypeDef *huart);

/* 设置/读取视觉模块使用的 UART 句柄，默认使用源工程的 USART1。 */
void Vision_SetUart(UART_HandleTypeDef *huart);
UART_HandleTypeDef *Vision_GetUart(void);

/* 启动视觉串口空闲中断接收，接收缓冲区为 rxbuffer_cam。 */
HAL_StatusTypeDef Vision_StartReceive(void);

/* 向视觉模块发送原始命令帧，供自定义模式命令复用。 */
HAL_StatusTypeDef Vision_SendCommand(const uint8_t *command, uint16_t size);

/* 启动二维码 B/C 区识别命令，保留源工程 start_QRB/start_QRC 接口。 */
HAL_StatusTypeDef Vision_StartQRB(void);
HAL_StatusTypeDef Vision_StartQRC(void);

/* 启动通用目标识别模式；MODA/MODB 仅保留旧命令入口，K230 端不再按分区过滤类别。 */
HAL_StatusTypeDef Vision_StartModeA(void);
HAL_StatusTypeDef Vision_StartModeB(void);

/* 停止视觉模块识别。 */
HAL_StatusTypeDef Vision_Stop(void);
/* AA 55 04 session 开启双色识别；session=0 时发送 AA 55 01 00。 */
HAL_StatusTypeDef Vision_SetColorSession(uint8_t session);
/* 切换手柄模式时清除完整帧和未收齐的帧。 */
void Vision_DiscardPending(void);

/* 接续上次的半帧，保留最近的完整帧，然后重新挂起接收。 */
void Vision_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size);

/* HAL_UART_ErrorCallback 中调用：串口错误后重新启动视觉接收。 */
void Vision_OnError(UART_HandleTypeDef *huart);

/* 解析最新一帧视觉数据；成功后会同步更新 common_id/x_sxt/y_sxt/l_sxt。 */
bool Vision_ParseLatest(Vision_Target *target);

/* 解析并判断目标 ID 是否匹配；target_id 可传 VISION_TARGET_ANY 表示不筛选。 */
bool Vision_ProcessData(uint8_t target_id, Vision_Target *target);

/* 兼容源工程接口：旧代码调用 processing_data() 时仍可触发视觉解析。 */
void processing_data(uint8_t target_id);

#ifdef __cplusplus
}
#endif

#endif
