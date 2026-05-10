#include "vision.h"
#include <string.h>

#define VISION_START_MODE_LEN   4U
#define VISION_QR_COMMAND_LEN   10U
#define VISION_STOP_LEN         10U

uint8_t start_QRB[10] = {0xaa, 0x55, 0x02, 0x0b};
uint8_t start_QRC[10] = {0xaa, 0x55, 0x02, 0x0c};
uint8_t start_MODA[10] = {0xaa, 0x55, 0x03, 0x0a};
uint8_t start_MODB[10] = {0xaa, 0x55, 0x03, 0x0b};
uint8_t stop_camera[10] = {0xaa, 0x55, 0x01, 0x0b};

uint8_t rxbuffer_cam[RX_SIZE];
uint8_t data_buffer[RX_SIZE];
volatile bool resv_camera = false;
volatile uint32_t resv_times = 0U;
volatile uint32_t errortime = 0U;

uint8_t common_id = 13U;
uint16_t x_sxt = 0U;
uint16_t y_sxt = 0U;
uint8_t l_sxt = 0U;

static UART_HandleTypeDef *vision_uart = &huart1;
static volatile uint16_t vision_rx_size = 0U;

/* 在接收缓存中查找视觉目标帧：AF 07 id xH xL yH yL area ... FA。 */
static bool Vision_ParseTargetFrame(const uint8_t *buffer, uint16_t size, Vision_Target *target)
{
    if ((buffer == NULL) || (size < 11U)) {
        return false;
    }

    for (uint16_t i = 0U; (i + 10U) < size; i++) {
        if ((buffer[i] == VISION_FRAME_HEAD) &&
            (buffer[i + 1U] == VISION_TARGET_FRAME) &&
            (buffer[i + 10U] == VISION_FRAME_TAIL)) {
            common_id = buffer[i + 2U];
            x_sxt = ((uint16_t)buffer[i + 3U] << 8) | buffer[i + 4U];
            y_sxt = ((uint16_t)buffer[i + 5U] << 8) | buffer[i + 6U];
            l_sxt = buffer[i + 7U];

            if (target != NULL) {
                target->id = common_id;
                target->x = x_sxt;
                target->y = y_sxt;
                target->area = l_sxt;
                target->valid = true;
            }

            return true;
        }
    }

    if (target != NULL) {
        target->valid = false;
    }

    return false;
}

void Vision_Init(UART_HandleTypeDef *huart)
{
    /* 初始化时清空旧数据，避免上电后第一次解析拿到残留缓存。 */
    Vision_SetUart(huart);
    memset(rxbuffer_cam, 0, sizeof(rxbuffer_cam));
    memset(data_buffer, 0, sizeof(data_buffer));
    resv_camera = false;
    vision_rx_size = 0U;
    common_id = 13U;
    x_sxt = 0U;
    y_sxt = 0U;
    l_sxt = 0U;
    (void)Vision_StartReceive();
}

void Vision_SetUart(UART_HandleTypeDef *huart)
{
    if (huart != NULL) {
        vision_uart = huart;
    }
}

UART_HandleTypeDef *Vision_GetUart(void)
{
    return vision_uart;
}

HAL_StatusTypeDef Vision_StartReceive(void)
{
    if (vision_uart == NULL) {
        return HAL_ERROR;
    }

    /* 使用空闲中断接收变长视觉帧，收到一包后进入 Vision_OnRxEvent。 */
    return HAL_UARTEx_ReceiveToIdle_IT(vision_uart, rxbuffer_cam, RX_SIZE);
}

HAL_StatusTypeDef Vision_SendCommand(const uint8_t *command, uint16_t size)
{
    if ((vision_uart == NULL) || (command == NULL) || (size == 0U)) {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit(vision_uart, (uint8_t *)command, size, 1000U);
}

HAL_StatusTypeDef Vision_StartQRB(void)
{
    return Vision_SendCommand(start_QRB, VISION_QR_COMMAND_LEN);
}

HAL_StatusTypeDef Vision_StartQRC(void)
{
    return Vision_SendCommand(start_QRC, VISION_QR_COMMAND_LEN);
}

HAL_StatusTypeDef Vision_StartModeA(void)
{
    return Vision_SendCommand(start_MODA, VISION_START_MODE_LEN);
}

HAL_StatusTypeDef Vision_StartModeB(void)
{
    return Vision_SendCommand(start_MODB, VISION_START_MODE_LEN);
}

HAL_StatusTypeDef Vision_Stop(void)
{
    return Vision_SendCommand(stop_camera, VISION_STOP_LEN);
}

void Vision_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
    if ((vision_uart == NULL) || (huart != vision_uart)) {
        return;
    }

    if (size > RX_SIZE) {
        size = RX_SIZE;
    }

    /* 中断回调里只做轻量搬运和置位，协议解析放到业务循环中处理。 */
    resv_times++;
    vision_rx_size = size;
    memcpy(data_buffer, rxbuffer_cam, size);
    resv_camera = true;
    (void)Vision_StartReceive();
}

void Vision_OnError(UART_HandleTypeDef *huart)
{
    if ((vision_uart == NULL) || (huart != vision_uart)) {
        return;
    }

    /* 视觉串口出错后立即重新挂起接收，避免后续帧丢失。 */
    errortime++;
    (void)Vision_StartReceive();
}

bool Vision_ParseLatest(Vision_Target *target)
{
    uint8_t snapshot[RX_SIZE];
    uint16_t size;

    if (!resv_camera) {
        if (target != NULL) {
            target->valid = false;
        }
        return false;
    }

    /* 拷贝快照后再解析，避免业务解析时被新的 UART 中断改写缓存。 */
    __disable_irq();
    size = vision_rx_size;
    if (size > RX_SIZE) {
        size = RX_SIZE;
    }
    memcpy(snapshot, data_buffer, size);
    resv_camera = false;
    __enable_irq();

    return Vision_ParseTargetFrame(snapshot, size, target);
}

bool Vision_ProcessData(uint8_t target_id, Vision_Target *target)
{
    Vision_Target parsed;

    if (!Vision_ParseLatest(&parsed)) {
        if (target != NULL) {
            target->valid = false;
        }
        return false;
    }

    if (target != NULL) {
        *target = parsed;
    }

    /* 返回值表示“解析成功且目标匹配”，target 仍会带回本次解析到的目标。 */
    return (target_id == VISION_TARGET_ANY) || (parsed.id == target_id);
}

void processing_data(uint8_t target_id)
{
    (void)Vision_ProcessData(target_id, NULL);
}
