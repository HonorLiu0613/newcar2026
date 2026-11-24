/**
 * CRSF 接收机模块?
 *
 * 外部依赖: HAL库：crsf.h
 */

#include "main.h"
#include "usart.h"
#include "crsf.h"
#include <string.h>

/* ==================== CRC8 查表 ==================== */

static uint8_t crc8_lut[256];

static void crc8_init(void)
{
    for (int i = 0; i < 256; i++) {
        uint8_t crc = (uint8_t)i;
        for (int j = 0; j < 8; j++)
            crc = (crc << 1) ^ ((crc & 0x80) ? 0xD5 : 0);
        crc8_lut[i] = crc;
    }
}

static uint8_t crc8_calc(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    while (len--) crc = crc8_lut[crc ^ *data++];
    return crc;
}

/* ==================== 通道解包 (11bit × 16ch) ==================== */

static void unpack_channels(const uint8_t *data, uint16_t ch[16])
{
    ch[0]  = ((uint16_t)data[0]  | ((uint16_t)data[1]  << 8)) & 0x07FF;
    ch[1]  = ((uint16_t)data[1]  >> 3 | ((uint16_t)data[2]  << 5)) & 0x07FF;
    ch[2]  = ((uint16_t)data[2]  >> 6 | ((uint16_t)data[3]  << 2) |
              ((uint16_t)data[4]  << 10)) & 0x07FF;
    ch[3]  = ((uint16_t)data[4]  >> 1 | ((uint16_t)data[5]  << 7)) & 0x07FF;
    ch[4]  = ((uint16_t)data[5]  >> 4 | ((uint16_t)data[6]  << 4)) & 0x07FF;
    ch[5]  = ((uint16_t)data[6]  >> 7 | ((uint16_t)data[7]  << 1) |
              ((uint16_t)data[8]  << 9)) & 0x07FF;
    ch[6]  = ((uint16_t)data[8]  >> 2 | ((uint16_t)data[9]  << 6)) & 0x07FF;
    ch[7]  = ((uint16_t)data[9]  >> 5 | ((uint16_t)data[10] << 3)) & 0x07FF;
    ch[8]  = ((uint16_t)data[11] | ((uint16_t)data[12] << 8)) & 0x07FF;
    ch[9]  = ((uint16_t)data[12] >> 3 | ((uint16_t)data[13] << 5)) & 0x07FF;
    ch[10] = ((uint16_t)data[13] >> 6 | ((uint16_t)data[14] << 2) |
              ((uint16_t)data[15] << 10)) & 0x07FF;
    ch[11] = ((uint16_t)data[15] >> 1 | ((uint16_t)data[16] << 7)) & 0x07FF;
    ch[12] = ((uint16_t)data[16] >> 4 | ((uint16_t)data[17] << 4)) & 0x07FF;
    ch[13] = ((uint16_t)data[17] >> 7 | ((uint16_t)data[18] << 1) |
              ((uint16_t)data[19] << 9)) & 0x07FF;
    ch[14] = ((uint16_t)data[19] >> 2 | ((uint16_t)data[20] << 6)) & 0x07FF;
    ch[15] = ((uint16_t)data[20] >> 5 | ((uint16_t)data[21] << 3)) & 0x07FF;
}

/* ==================== 摇杆映射 ==================== */

static int16_t map_stick(uint16_t x, int16_t out_min, int16_t out_max)
{
    const uint16_t MID = 992;
    if (x < 172) x = 172;
    if (x > 1811) x = 1811;

    if (x < MID)
        return out_min + (int16_t)(((int32_t)(x - 172) * (-out_min)) / (MID - 172));
    else
        return (int16_t)(((int32_t)(x - MID) * out_max) / (1811 - MID));
}

static int16_t map_stick_positive(uint16_t x, int16_t out_max)
{
    if (x < 172) x = 172;
    if (x > 1811) x = 1811;

    return (int16_t)(((int32_t)(x - 172) * out_max) / (1811 - 172));
}

/* ==================== 二段开关解码 ==================== */
static int16_t decode_2pos(uint16_t raw)
{
    if (raw < 600)  return 0;   /* 低位 (~191)  */
    return 1;                    /* 高位 (~1792) */
}
/* ==================== 三段开关解码 ==================== */
static int16_t decode_3pos(uint16_t raw)
{
    if (raw < 600)  return 0;   /* 低位 (~191)  */
    if (raw < 1400) return 1;   /* 中位 (~997)  */
    return 2;                    /* 高位 (~1792) */
}

/* ==================== DMA 接收 ==================== */

static uint8_t rx_buf[36];
extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef  hdma_usart3_rx;

#define HDMA_CRSF_UART_RX   hdma_usart3_rx
#define HUART_CRSF          huart3
struct rc_data rc;


void rc_init(void)
{
    crc8_init();

    HDMA_CRSF_UART_RX.Init.Mode = DMA_NORMAL;
    __HAL_DMA_DISABLE(&HDMA_CRSF_UART_RX);
    HAL_DMA_Init(&HDMA_CRSF_UART_RX);

    memset(rx_buf, 0, sizeof(rx_buf));
    HAL_UARTEx_ReceiveToIdle_DMA(&HUART_CRSF, rx_buf, sizeof(rx_buf));
    __HAL_DMA_DISABLE_IT(&HDMA_CRSF_UART_RX, DMA_IT_HT);
}

void rc_rx_callback(uint16_t size)
{
    /* RC_CHANNELS_PACKED: C8 18 16 + 22 字节通道值 + CRC。先核实长度再读通道。 */
    if (size < 26U || size > sizeof(rx_buf) || rx_buf[0] != 0xC8 ||
        rx_buf[1] != 24U || rx_buf[2] != 0x16 ||
        crc8_calc(&rx_buf[2], 23U) != rx_buf[25]) goto restart;

    /* 解包 16 通道 */
    unpack_channels(&rx_buf[3], (uint16_t *)rc.ch);

    /* ---- 摇杆映射 ---- */
    rc.right_x  = map_stick(rc.ch[0], -1000, 1000);  /* CH0 右摇�?X */
    rc.right_y = map_stick(rc.ch[1], -1000, 1000);  /* CH1 右摇�?Y */
    rc.left_y   = map_stick_positive(rc.ch[2], 1000); /* CH2 left stick Y, non-centering: 0..1000 */
    rc.left_x  = map_stick(rc.ch[3], -1000, 1000);  /* CH3 左摇�?X */

    /* ---- 开关解码---- */
    rc.SA_mode  = decode_2pos(rc.ch[4]);  /* CH4 SA 二段 */
    rc.SB_mode = decode_3pos(rc.ch[5]);  /* CH5 SB 三段 */
    rc.SC_mode  = decode_3pos(rc.ch[6]);  /* CH6 SC 原始码*/
    rc.SD_mode  = decode_2pos(rc.ch[7]);     
              /* CH7 SD 原始码*/
    rc.received_ms = HAL_GetTick();
    rc.ready = 1;

restart:
    memset(rx_buf, 0, sizeof(rx_buf));
    HAL_UARTEx_ReceiveToIdle_DMA(&HUART_CRSF, rx_buf, sizeof(rx_buf));
    __HAL_DMA_DISABLE_IT(&HDMA_CRSF_UART_RX, DMA_IT_HT);
}

bool rc_take_latest(struct rc_data *sample)
{
    if (!rc.ready) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *sample = rc;
    rc.ready = 0U;
    __set_PRIMASK(primask);
    return true;
}
