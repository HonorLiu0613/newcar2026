#include "vision.h"
#include <string.h>

#define VISION_START_MODE_LEN   4U
#define VISION_QR_COMMAND_LEN   10U
#define VISION_STOP_LEN         10U
#define TARGET_FRAME_LEN        11U
#define COLOR_PAIR_LEN          14U
#define FRAME_FRAGMENT_GAP_MS   50U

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
static volatile uint32_t vision_rx_tick = 0U;
static uint8_t stream_buffer[RX_SIZE + COLOR_PAIR_LEN - 1U];
static uint16_t partial_size;
static uint32_t last_batch_tick;
static volatile bool colors_pending;
static Vision_ColorPair latest_colors;

static bool Vision_IsFrame(const uint8_t *frame)
{
    if (frame[0] != VISION_FRAME_HEAD || frame[1] != VISION_TARGET_FRAME ||
        frame[10] != VISION_FRAME_TAIL) {
        return false;
    }
    if (frame[8] == 0U) {
        return frame[9] == 0U; /* 原工程的模型/采摘脚本预留两字节均为零。 */
    }
    uint8_t sum = 0U;
    for (uint8_t i = 1U; i <= 8U; i++) {
        sum += frame[i];
    }
    return sum == frame[9];
}

static uint16_t ReadU16BE(const uint8_t *p)
{
    return ((uint16_t)p[0] << 8) | p[1];
}

static bool Vision_StoreColors(const uint8_t *frame, uint32_t now)
{
    if (!frame[2] || frame[3] > (VISION_RED_VISIBLE | VISION_ORANGE_VISIBLE) ||
        frame[13] != VISION_FRAME_TAIL) {
        return false;
    }
    uint8_t sum = 0U;
    for (uint8_t i = 1; i < 12; i++) sum += frame[i];
    if (sum != frame[12]) return false;

    latest_colors = (Vision_ColorPair){
        .red = {ReadU16BE(frame + 4), ReadU16BE(frame + 6)},
        .orange = {ReadU16BE(frame + 8), ReadU16BE(frame + 10)},
        .visible = frame[3], .session = frame[2], .received_ms = now
    };
    colors_pending = true;
    return true;
}

bool Vision_ReadColors(Vision_ColorPair *pair)
{
    if (!colors_pending) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool received = colors_pending;
    if (received) {
        *pair = latest_colors;
        colors_pending = false;
    }
    __set_PRIMASK(primask);
    return received;
}

void Vision_Init(UART_HandleTypeDef *huart)
{
    /* 初始化时清空旧数据，避免上电后第一次解析拿到残留缓存。 */
    Vision_SetUart(huart);
    memset(rxbuffer_cam, 0, sizeof(rxbuffer_cam));
    memset(data_buffer, 0, sizeof(data_buffer));
    resv_camera = false;
    colors_pending = false;
    partial_size = 0U;
    vision_rx_tick = 0U;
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

HAL_StatusTypeDef Vision_SetColorSession(uint8_t session)
{
    uint8_t command[] = {0xAA, 0x55, session ? 0x04 : 0x01, session};
    /* 115200 下 4 字节约 0.35 ms，控制循环不应被掉线的 UART 长时间阻塞。 */
    return HAL_UART_Transmit(vision_uart, command, sizeof(command), 5U);
}

void Vision_DiscardPending(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    resv_camera = false;
    colors_pending = false;
    partial_size = 0U;
    __set_PRIMASK(primask);
}

void Vision_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
    if ((vision_uart == NULL) || (huart != vision_uart)) {
        return;
    }

    if (size > RX_SIZE) {
        size = RX_SIZE;
    }

    /* 空闲中断不代表协议边界。保留半帧；07 为旧单目标，08 为同图双目标。 */
    uint32_t now = HAL_GetTick();
    if (now - last_batch_tick > FRAME_FRAGMENT_GAP_MS) {
        partial_size = 0U;
    }
    last_batch_tick = now;
    resv_times++;
    memcpy(stream_buffer + partial_size, rxbuffer_cam, size);
    uint16_t end = partial_size + size;
    uint16_t pos = 0U;
    while (pos + 2U <= end) {
        const uint8_t *frame = stream_buffer + pos;
        if (frame[0] != VISION_FRAME_HEAD ||
            (frame[1] != VISION_COLOR_PAIR_FRAME && frame[1] != VISION_TARGET_FRAME)) {
            pos++;
            continue;
        }
        uint16_t length = frame[1] == VISION_COLOR_PAIR_FRAME ? COLOR_PAIR_LEN : TARGET_FRAME_LEN;
        if (end - pos < length) break;
        bool valid;
        if (frame[1] == VISION_COLOR_PAIR_FRAME) {
            valid = Vision_StoreColors(frame, now);
        } else {
            valid = Vision_IsFrame(frame);
            if (valid) {
                memcpy(data_buffer, frame, TARGET_FRAME_LEN);
                vision_rx_tick = now;
                resv_camera = true;
            }
        }
        pos += valid ? length : 1U;
    }
    partial_size = end - pos;
    memmove(stream_buffer, stream_buffer + pos, partial_size);
    (void)Vision_StartReceive();
}

void Vision_OnError(UART_HandleTypeDef *huart)
{
    if ((vision_uart == NULL) || (huart != vision_uart)) {
        return;
    }

    /* 视觉串口出错后立即重新挂起接收，避免后续帧丢失。 */
    errortime++;
    Vision_DiscardPending();
    (void)Vision_StartReceive();
}

bool Vision_ParseLatest(Vision_Target *target)
{
    uint8_t frame[TARGET_FRAME_LEN];
    uint32_t received_ms;

    if (!resv_camera) {
        if (target != NULL) {
            target->valid = false;
        }
        return false;
    }

    /* 拷贝快照后再解析，避免业务解析时被新的 UART 中断改写缓存。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!resv_camera) { /* 串口错误中断可能刚撤销了待取的帧。 */
        __set_PRIMASK(primask);
        if (target != NULL) {
            target->valid = false;
        }
        return false;
    }
    received_ms = vision_rx_tick;
    memcpy(frame, data_buffer, sizeof(frame));
    resv_camera = false;
    __set_PRIMASK(primask);

    common_id = frame[2];
    x_sxt = ((uint16_t)frame[3] << 8) | frame[4];
    y_sxt = ((uint16_t)frame[5] << 8) | frame[6];
    l_sxt = frame[7];
    if (target != NULL) {
        *target = (Vision_Target){.id = common_id, .x = x_sxt, .y = y_sxt,
            .area = l_sxt, .valid = true, .received_ms = received_ms, .session = frame[8]};
    }
    return true;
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
