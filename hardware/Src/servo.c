#include "servo.h"

float angle01 = 0.0f;
float angle02 = 0.0f;
float angle03 = 0.0f;
float angle04 = 0.0f;
float angle05 = 0.0f;
float angle06 = 0.0f;

static UART_HandleTypeDef *servo_uart = &huart5;

#define SERVO_GROUND_WRIST_COMPENSATION 10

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

void Servo_SetUart(UART_HandleTypeDef *huart)
{
    if (huart != NULL) {
        servo_uart = huart;
    }
}

UART_HandleTypeDef *Servo_GetUart(void)
{
    return servo_uart;
}

HAL_StatusTypeDef Servo_SendFrame(const uint8_t *frame, uint16_t size)
{
    if ((servo_uart == NULL) || (frame == NULL) || (size == 0U)) {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit(servo_uart, (uint8_t *)frame, size, SERVO_UART_TIMEOUT);
}

HAL_StatusTypeDef Servo_MoveRaw(uint8_t servoID, uint16_t position, uint16_t time)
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

void Servo_initialization(void)
{
    /* 抓取前先让机械臂收回到安全初始姿态。 */
    Servo_Do(3, 95.0f, 800);
    Servo_Do(2, 100.0f, 800);
    Servo_Do(4, 170.0f, 800);
    HAL_Delay(800);
    /* 竖直方向关节先避让，再把底座转回中位。 */
    Servo_Do(1, 120.0f, 800);
    HAL_Delay(800);
    /* 收集机构和夹爪回到待机位置。 */
    Servo_Do(6, 120.0f, 500);
    HAL_Delay(500);
    Servo_Do(5, 120.0f, 300);
    HAL_Delay(300);
}

void Servo_ReturnHome(void)
{
    /* 每次抓取后统一回到初始姿态。 */
    Servo_initialization();
}

void Servo_UnloadBasket(void)
{
    /* 6 号舵机先倾倒收集机构，再恢复原位。 */
    Servo_Do(6, 50.0f, 800);
    Servo_Do(6, 120.0f, 1000);
    HAL_Delay(1000);
}

void Servo_PrepareNearGrab(void)
{
    /* 近距离目标使用固定下探姿态，便于后续夹取。 */
    Servo_Do(2, 115.0f, 1000);
    Servo_Do(3, 115.0f, 1000);
    Servo_Do(4, 230.0f, 1000);
    HAL_Delay(1000);
}

void Servo_GrabGround(bool is_near)
{
    if (!is_near) {
        /* 远距离低位目标：手腕下压，机械臂前伸，然后闭合夹爪。 */
        Servo_Do(4, angle04 - 58.0f, 600);
        Servo_Do(3, angle03 + 5.0f, 1000);
        Servo_Do(2, angle02 + 15.0f, 1000);
        HAL_Delay(1000);
        /* 回拉时补偿手腕角度，使夹爪更贴近目标。 */
        Servo_Do(4, angle04 + 5.0f + SERVO_GROUND_WRIST_COMPENSATION * 2.0f, 1000);
        Servo_Do(3, angle03 - 52.0f, 1500);
        Servo_Do(2, angle02 + 19.0f, 1600);
        HAL_Delay(1600);
        /* 最后做小幅姿态修正，然后用 5 号舵机闭合夹爪。 */
        Servo_Do(4, angle04 + 7.0f, 500);
        Servo_Do(2, angle02 + 2.0f, 500);
        HAL_Delay(600);
        Servo_Do(5, 79.0f, 500);
        HAL_Delay(500);
    } else {
        /* 近距离低位目标：直接使用紧凑抓取姿态。 */
        Servo_Do(4, 225.0f, 1000);
        Servo_Do(3, 118.0f, 1000);
        Servo_Do(2, 175.0f, 1000);
        HAL_Delay(1000);
        Servo_Do(5, 79.0f, 500);
        HAL_Delay(500);
    }
}

static uint8_t Servo_FixFromAngle(float angle, float reference)
{
    /* 1 号舵机偏离参考角越多，3 号舵机补偿越大。 */
    float diff = angle - reference;

    if (diff < 0.0f) {
        diff = -diff;
    }
    if (diff > 255.0f) {
        diff = 255.0f;
    }

    return (uint8_t)diff;
}

void Servo_GrabTree(uint8_t pose_index)
{
    switch (pose_index) {
    case 0:
        /* 高位姿态 0：较低目标路径，底座做小幅内收修正。 */
        Servo_Do(4, angle04 - 50.0f, 700);
        Servo_Do(1, angle01 - 3.0f, 700);
        HAL_Delay(1000);
        /* 前伸夹取，然后回撤。 */
        Servo_Do(2, angle02 + 25.0f, 1000);
        Servo_Do(3, angle03 - 16.0f, 1000);
        HAL_Delay(2000);
        Servo_Do(5, 79.0f, 500);
        HAL_Delay(2000);
        Servo_Do(2, angle02 - 8.0f, 2000);
        HAL_Delay(3000);
        Servo_Do(3, angle03 + 30.0f, 1500);
        Servo_Do(2, angle02 - 50.0f, 2000);
        HAL_Delay(2000);
        break;
    case 1:
        /* 高位姿态 1：较高目标路径，根据底座偏角修正 3 号舵机。 */
        if (angle01 < 120.0f) {
            uint8_t fix = Servo_FixFromAngle(angle01, 30.0f);
            Servo_Do(3, angle03 - fix / 3.0f, 1000);
        } else {
            uint8_t fix = Servo_FixFromAngle(angle01, 210.0f);
            Servo_Do(3, angle03 - fix / 3.0f, 1000);
        }
        /* 前伸夹取，然后抬升回撤，避开目标。 */
        Servo_Do(1, angle01 - 3.0f, 700);
        Servo_Do(4, angle04 - 10.0f, 1000);
        Servo_Do(2, angle02 + 18.0f, 1000);
        Servo_Do(3, angle03 - 18.0f, 1000);
        HAL_Delay(2000);
        Servo_Do(5, 79.0f, 500);
        HAL_Delay(2000);
        Servo_Do(2, angle02 - 8.0f, 2000);
        Servo_Do(3, angle03 + 3.0f, 1000);
        Servo_Do(4, angle04 - 5.0f, 1000);
        HAL_Delay(3000);
        Servo_Do(4, angle04 + 30.0f, 1000);
        Servo_Do(3, angle03 + 60.0f, 1500);
        Servo_Do(2, angle02 - 50.0f, 2000);
        HAL_Delay(2000);
        break;
    case 2:
        /* 高位姿态 2：与姿态 0 镜像，底座修正方向相反。 */
        Servo_Do(4, angle04 - 50.0f, 700);
        Servo_Do(1, angle01 + 3.0f, 700);
        HAL_Delay(1000);
        /* 前伸夹取，然后回撤。 */
        Servo_Do(2, angle02 + 25.0f, 1000);
        Servo_Do(3, angle03 - 16.0f, 1000);
        HAL_Delay(2000);
        Servo_Do(5, 79.0f, 500);
        HAL_Delay(2000);
        Servo_Do(2, angle02 - 8.0f, 2000);
        HAL_Delay(3000);
        Servo_Do(3, angle03 + 30.0f, 1500);
        Servo_Do(2, angle02 - 50.0f, 2000);
        HAL_Delay(2000);
        break;
    case 3:
        /* 高位姿态 3：与姿态 1 镜像，底座修正方向相反。 */
        if (angle01 < 120.0f) {
            uint8_t fix = Servo_FixFromAngle(angle01, 30.0f);
            Servo_Do(3, angle03 - fix / 3.0f, 1000);
        } else {
            uint8_t fix = Servo_FixFromAngle(angle01, 210.0f);
            Servo_Do(3, angle03 - fix / 3.0f, 1000);
        }
        /* 前伸夹取，然后抬升回撤，避开目标。 */
        Servo_Do(1, angle01 + 3.0f, 700);
        Servo_Do(4, angle04 - 10.0f, 1000);
        Servo_Do(2, angle02 + 18.0f, 1000);
        Servo_Do(3, angle03 - 18.0f, 1000);
        HAL_Delay(2000);
        Servo_Do(5, 79.0f, 500);
        HAL_Delay(2000);
        Servo_Do(2, angle02 - 8.0f, 2000);
        Servo_Do(3, angle03 + 3.0f, 1000);
        Servo_Do(4, angle04 - 5.0f, 1000);
        HAL_Delay(3000);
        Servo_Do(4, angle04 + 30.0f, 1000);
        Servo_Do(3, angle03 + 60.0f, 1500);
        Servo_Do(2, angle02 - 50.0f, 2000);
        HAL_Delay(2000);
        break;
    default:
        break;
    }

    /* 每次高位抓取后回到初始姿态。 */
    Servo_ReturnHome();
}
