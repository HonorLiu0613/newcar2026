/* 在电脑端编译实际 vision/color_track/app 源码，模拟串口、时钟和舵机。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "color_track.h"
#include "servo.h"
#include "crsf.h"
#include "chassis.h"
#include "app.h"

UART_HandleTypeDef huart1 = {1};
UART_HandleTypeDef huart3 = {3};
DMA_HandleTypeDef hdma_usart3_rx;
float angle01, angle02, angle03, angle04, angle05, angle06;
static uint32_t tick = 1000;
static unsigned moves, collections, starts, stops;
static uint8_t session;
static uint8_t *remote_buffer;

uint32_t HAL_GetTick(void) { return tick; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *u, uint8_t *b, uint16_t n)
{ (void)u; (void)b; (void)n; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u, uint8_t *b, uint16_t n, uint32_t t)
{
    assert(u == &huart1 && n == 4 && t <= 10 && b[0] == 0xAA && b[1] == 0x55);
    session = b[3];
    if (b[2] == 0x04) { assert(session != 0); starts++; }
    else { assert(b[2] == 0x01 && session == 0); stops++; }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *d) { (void)d; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u, uint8_t *b, uint16_t n)
{ assert(u == &huart3 && n >= 26); remote_buffer = b; return HAL_OK; }
void Servo_Do(uint8_t id, float angle, uint16_t duration)
{
    assert(duration == 50);
    float *previous = id == 1 ? &angle01 : &angle03;
    assert(id == 1 || id == 3);
    float delta = angle - *previous;
    assert(delta >= -0.751f && delta <= 0.751f);
    *previous = angle;
    moves++;
}
void Servo_initialization(void) { angle01 = 131; angle02 = angle03 = 120; }
void Servo_SetCollectorUpper(void) {}
void Servo_SetCollectorLower(void) {}
void Servo_RunSdSequence(void) { collections++; }
void chassis_update(const struct rc_data *r) { (void)r; }

static void Feed(const uint8_t *bytes, uint16_t size)
{
    assert(size <= RX_SIZE);
    memcpy(rxbuffer_cam, bytes, size);
    Vision_OnRxEvent(&huart1, size);
}

static void ReceivePair(uint8_t mask, uint16_t rx, uint16_t ry, uint16_t ox, uint16_t oy)
{
    uint8_t frame[14] = {0xAF, 8, session, mask, rx >> 8, rx & 255, ry >> 8, ry & 255,
                         ox >> 8, ox & 255, oy >> 8, oy & 255, 0, 0xFA};
    for (int i = 1; i <= 11; i++) frame[12] += frame[i];
    Feed(frame, sizeof(frame));
}

static void Receive(uint8_t mask, uint16_t x, uint16_t y)
{
    ReceivePair(mask, mask & 1 ? x : 0, mask & 1 ? y : 0, mask & 2 ? x : 0, mask & 2 ? y : 0);
}

/* 构造真正的 16 通道 CRSF 数据，由工程自身的 DMA 回调解码开关。 */
static void Remote(unsigned sa, unsigned sb, unsigned sd)
{
    unsigned channels[16] = {992, 992, 172, 992, sa ? 1811 : 172,
                             sb == 1 ? 992 : (sb ? 1811 : 172), 172, sd ? 1811 : 172};
    uint8_t frame[26] = {0xC8, 24, 0x16};
    for (int ch = 0; ch < 16; ch++) {
        for (int bit = 0; bit < 11; bit++) {
            int pos = 11 * ch + bit;
            if (channels[ch] & (1U << bit)) frame[3 + pos / 8] |= 1U << (pos % 8);
        }
    }
    uint8_t crc = 0;
    for (int i = 2; i < 25; i++) {
        crc ^= frame[i];
        for (int bit = 0; bit < 8; bit++) crc = (crc << 1) ^ (crc & 0x80 ? 0xD5 : 0);
    }
    frame[25] = crc;
    memcpy(remote_buffer, frame, sizeof(frame));
    rc_rx_callback(sizeof(frame));
}

static void Reset(void)
{
    Vision_Init(&huart1);
    ColorTrack_Update(false);
    tick += 1000;
    angle01 = 131; angle02 = angle03 = 120;
    moves = 0;
    ColorTrack_Update(true);
}

static void Step(uint8_t id, uint16_t x, uint16_t y)
{
    tick += 50;
    Receive(id, x, y);
    ColorTrack_Update(true);
}

/* 将实际 K230 main.py 的串口输出接到底板入口（由 Python 测试调用）。 */
static void Replay(const char *path)
{
    FILE *capture = fopen(path, "rb");
    assert(capture != NULL);
    Vision_Init(&huart1);
    Remote(0, 1, 0);
    app_loop_once();
    assert(session == 1 && ColorTrack_GetState() == COLOR_TRACK_SEARCH);
    uint8_t frame[14];
    bool red = false, orange = false, both_locked = false, both_resumed = false, lost = false;
    size_t count;
    while ((count = fread(frame, 1, sizeof(frame), capture)) != 0) {
        assert(count == sizeof(frame));
        tick += 50;
        Remote(0, 1, 0);
        app_loop_once();
        float before_x = angle01, before_y = angle03;
        Feed(frame, 3);
        app_loop_once();
        assert(angle01 == before_x && angle03 == before_y);
        Feed(frame + 3, sizeof(frame) - 3);
        app_loop_once();
        if (frame[3] == 1) {
            assert(angle01 < before_x && angle03 > before_y); /* 红块在右上。 */
            assert(ColorTrack_GetState() == COLOR_TRACK_FOLLOW);
            red = true;
        } else if (frame[3] == 2) {
            assert(angle01 > before_x && angle03 < before_y); /* 橙块在左下。 */
            assert(ColorTrack_GetState() == COLOR_TRACK_FOLLOW);
            orange = true;
        } else if (frame[3] == 3) {
            /* 两块起初关于中心对称；只把橙块向右下移动后，中点也向右下移动。 */
            if (frame[9] == 90) {
                assert(angle01 == before_x && angle03 == before_y);
                both_locked |= ColorTrack_IsLocked();
            } else {
                assert(both_locked && angle01 < before_x && angle03 < before_y);
                assert(ColorTrack_GetState() == COLOR_TRACK_FOLLOW);
                both_resumed = true;
            }
        } else {
            assert(angle01 == before_x && angle03 == before_y);
            lost |= red && ColorTrack_GetState() == COLOR_TRACK_LOST;
        }
    }
    assert(!ferror(capture) && red && lost && orange && both_locked && both_resumed && collections == 0);
    fclose(capture);
}

int main(int argc, char **argv)
{
    rc_init();
    if (argc == 2) { Replay(argv[1]); return 0; }
    Reset();
    Step(1, 639, 479);
    assert(moves == 2 && angle01 < 131 && angle03 > 120);
    for (int i = 0; i < 10; i++) { tick += 50; ColorTrack_Update(true); }
    assert(moves == 2); /* 无新图时不重复动作。 */
    Step(0, 0, 0);
    assert(moves == 2 && !ColorTrack_IsLocked());

    Reset();
    for (int i = 0; i < 5; i++) Step(1, 320, 240);
    assert(moves == 0 && ColorTrack_IsLocked());
    Step(2, 320, 240);
    assert(!ColorTrack_IsLocked()); /* 切色必须重新累计。 */
    for (int i = 0; i < 4; i++) Step(2, 320, 240);
    assert(ColorTrack_IsLocked());
    tick += 251;
    assert(!ColorTrack_IsLocked());
    ColorTrack_Update(true);
    assert(ColorTrack_GetState() == COLOR_TRACK_LOST);

    Reset();
    Receive(1, 600, 400);
    tick += 251;
    ColorTrack_Update(true);
    assert(moves == 0); /* 串口缓存时间过期。 */
    Step(4, 100, 100);
    Step(1, 640, 240);
    Step(2, 320, 480);
    assert(moves == 0);

    Reset();
    angle01 = 0; angle03 = 130;
    Step(1, 639, 479);
    assert(moves == 0); /* 两个方向均到限位。 */
    angle01 = 79.8f; angle02 = 100; angle03 = 120;
    Step(1, 0, 240);
    assert(moves == 0); /* 拒绝从低肩姿态进入中央区。 */

    Reset();
    Receive(1, 0, 0);
    uint8_t batch[28];
    memcpy(batch, rxbuffer_cam, 14);
    Receive(0, 0, 0);
    memcpy(batch + 14, rxbuffer_cam, 14);
    tick += 50;
    Feed(batch, sizeof(batch));
    ColorTrack_Update(true);
    assert(moves == 0); /* 同批最后一帧为丢失，不能采用前面的目标。 */

    /* 从噪声和坏校验恢复。两次中断均先于主循环，半帧不得丢失。 */
    Receive(2, 600, 400);
    uint8_t valid[14];
    memcpy(valid, rxbuffer_cam, sizeof(valid));
    Vision_DiscardPending();
    valid[12] ^= 1U;
    Feed(valid, sizeof(valid));
    ColorTrack_Update(true);
    assert(moves == 0);
    valid[12] ^= 1U;
    const uint8_t noise[] = {0xFF, 0xAF, 7};
    Feed(noise, sizeof(noise));
    Feed(valid, 6);
    Feed(valid + 6, sizeof(valid) - 6);
    ColorTrack_Update(true);
    assert(moves == 2);

    Reset();
    ColorTrack_Update(false);
    app_loop_once();
    assert(ColorTrack_GetState() == COLOR_TRACK_OFF);
    Remote(0, 1, 0);
    app_loop_once();
    assert(ColorTrack_GetState() == COLOR_TRACK_SEARCH);
    uint8_t first_session = session;
    tick += 50; Receive(1, 600, 400);
    app_loop_once();
    assert(moves == 2 && collections == 0); /* 两个手柄包之间也消费新视觉帧。 */
    memcpy(valid, rxbuffer_cam, sizeof(valid));
    tick += 251;
    remote_buffer[0] = 0xC8; remote_buffer[1] = 24;
    rc_rx_callback(2); /* 残缺手柄帧不能刷新超时。 */
    Receive(1, 600, 400);
    app_loop_once();
    assert(moves == 2 && session == 0 && ColorTrack_GetState() == COLOR_TRACK_OFF);
    Remote(0, 1, 0);
    app_loop_once();
    assert(session != 0 && session != first_session);
    tick += 60;
    Feed(valid, sizeof(valid)); /* 上一轮延迟到达，校验正确也不得执行。 */
    app_loop_once();
    assert(moves == 2 && ColorTrack_GetState() == COLOR_TRACK_SEARCH);
    unsigned prior_starts = starts;
    for (int i = 0; i < 8; i++) { tick += 50; Remote(0, 1, 0); app_loop_once(); }
    assert(starts == prior_starts + 1);
    Receive(2, 100, 100); app_loop_once();
    assert(moves == 4 && ColorTrack_GetState() == COLOR_TRACK_FOLLOW);
    unsigned prior_stops = stops;
    Receive(2, 100, 100); Remote(1, 1, 0); app_loop_once();
    assert(moves == 4 && stops == prior_stops + 1 && session == 0);
    Remote(0, 0, 0); app_loop_once();
    Remote(0, 2, 0); app_loop_once();
    assert(moves == 4 && stops == prior_stops + 1 && collections == 0);
    Remote(0, 1, 1);
    app_loop_once();
    assert(collections == 1 && moves == 4);
    Remote(0, 1, 1); app_loop_once();
    assert(collections == 1); /* 原有采集仅触发一次。 */
    puts("PASS: tracking, freshness, bounds, newest-frame and RC mode integration");
    return 0;
}
