#include "servo.h"

float angle01 = 0.0f;
float angle02 = 0.0f;
float angle03 = 0.0f;
float angle04 = 0.0f;
float angle05 = 0.0f;
float angle06 = 0.0f;

static UART_HandleTypeDef *servo_uart = &huart5;

static uint8_t Servo_Checksum(const uint8_t *frame, uint16_t first, uint16_t last)
{
    uint8_t sum = 0;

    for (uint16_t i = first; i <= last; i++) {
        sum += frame[i];
    }

    return (uint8_t)(~sum);
}

static float Servo_ClampAngle(uint8_t servoID, float position)
{
    switch (servoID) {
    case 1:
        if (position < 0.0f) {
            position = 0.0f;
        } else if (position > 240.0f) {
            position = 240.0f;
        }
        angle01 = position;
        break;
    case 2:
        if (position < 50.0f) {
            position = 50.0f;
        } else if (position > 220.0f) {
            position = 220.0f;
        }
        angle02 = position;
        break;
    case 3:
        if (position < 30.0f) {
            position = 30.0f;
        } else if (position > 180.0f) {
            position = 180.0f;
        }
        angle03 = position;
        break;
    case 4:
        if (position < 30.0f) {
            position = 30.0f;
        } else if (position > 235.0f) {
            position = 235.0f;
        }
        angle04 = position;
        break;
    case 5:
        angle05 = position;
        break;
    case 6:
        angle06 = position;
        break;
    default:
        break;
    }

    return position;
}

void Servo_SetUart(UART_HandleTypeDef *huart)/*设置舵机urat*/
{
    if (huart != NULL) {
        servo_uart = huart;
    }
}

UART_HandleTypeDef *Servo_GetUart(void)
{
    return servo_uart;
}

HAL_StatusTypeDef Servo_SendFrame(const uint8_t *frame, uint16_t size)/*DataTransmission*/
{
    if ((servo_uart == NULL) || (frame == NULL) || (size == 0U)) {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit(servo_uart, (uint8_t *)frame, size, SERVO_UART_TIMEOUT);
}

HAL_StatusTypeDef Servo_MoveRaw(uint8_t servoID, uint16_t position, uint16_t time)/*初始化*/
{
    uint8_t frame[10];

    if (position > SERVO_RAW_POSITION_MAX) {
        position = SERVO_RAW_POSITION_MAX;
    }

    frame[0] = SERVO_FRAME_HEAD;
    frame[1] = SERVO_FRAME_HEAD;
    frame[2] = servoID;
    frame[3] = 7U;
    frame[4] = SERVO_CMD_MOVE_TIME_WRITE;
    frame[5] = GET_LOW_BYTE(position);
    frame[6] = GET_HIGH_BYTE(position);
    frame[7] = GET_LOW_BYTE(time);
    frame[8] = GET_HIGH_BYTE(time);
    frame[9] = Servo_Checksum(frame, 2U, 8U);

    return Servo_SendFrame(frame, sizeof(frame));
}

void Servo_Do(uint8_t servoID, float position, uint16_t time)
{
    uint16_t raw_position;

    position = Servo_ClampAngle(servoID, position);
    raw_position = (uint16_t)((position * (float)SERVO_RAW_POSITION_MAX) / SERVO_LOGICAL_ANGLE_MAX);

    (void)Servo_MoveRaw(servoID, raw_position, time);
}

void Servo_ELC(uint8_t servoID, uint8_t elc)
{
    uint8_t frame[7];

    frame[0] = SERVO_FRAME_HEAD;
    frame[1] = SERVO_FRAME_HEAD;
    frame[2] = servoID;
    frame[3] = 4U;
    frame[4] = SERVO_CMD_LOAD_OR_UNLOAD;
    frame[5] = elc;
    frame[6] = Servo_Checksum(frame, 2U, 5U);

    (void)Servo_SendFrame(frame, sizeof(frame));
}

void Servo_Stop(uint8_t servoID)
{
    uint8_t frame[6];

    frame[0] = SERVO_FRAME_HEAD;
    frame[1] = SERVO_FRAME_HEAD;
    frame[2] = servoID;
    frame[3] = 3U;
    frame[4] = SERVO_CMD_MOVE_STOP;
    frame[5] = Servo_Checksum(frame, 2U, 4U);

    (void)Servo_SendFrame(frame, sizeof(frame));
}
