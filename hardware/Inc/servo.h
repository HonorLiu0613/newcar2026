#ifndef __SERVO_H__
#define __SERVO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "usart.h"
#include <stdint.h>

#define SERVO_FRAME_HEAD              0x55U
#define SERVO_CMD_MOVE_TIME_WRITE     1U
#define SERVO_CMD_MOVE_STOP           12U
#define SERVO_CMD_LOAD_OR_UNLOAD      31U

#define SERVO_LOGICAL_ANGLE_MAX       240.0f
#define SERVO_RAW_POSITION_MAX        1000U
#define SERVO_UART_TIMEOUT            0xFFFFU

#define GET_LOW_BYTE(A)               ((uint8_t)(A))
#define GET_HIGH_BYTE(A)              ((uint8_t)((A) >> 8))

extern float angle01;
extern float angle02;
extern float angle03;
extern float angle04;
extern float angle05;
extern float angle06;

void Servo_SetUart(UART_HandleTypeDef *huart);
UART_HandleTypeDef *Servo_GetUart(void);

HAL_StatusTypeDef Servo_SendFrame(const uint8_t *frame, uint16_t size);
HAL_StatusTypeDef Servo_MoveRaw(uint8_t servoID, uint16_t position, uint16_t time);

void Servo_Do(uint8_t servoID, float position, uint16_t time);
void Servo_ELC(uint8_t servoID, uint8_t elc);
void Servo_Stop(uint8_t servoID);

#ifdef __cplusplus
}
#endif

#endif
