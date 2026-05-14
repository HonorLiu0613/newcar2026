#ifndef __SERVO_H__
#define __SERVO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "usart.h"
#include "vision.h"
#include <stdbool.h>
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
void Servo_SetCollectorUpper(void);
void Servo_SetCollectorLower(void);
void Servo_RunSdSequence(void);


void Servo_initialization(void);/* 机械臂回到安全初始姿态*/
void Servo_ReturnHome(void);/* 机械臂回到初始姿态*/
void Servo_PrepareNearGrab(void);/* 近距离目标抓取前的固定下探姿态*/
void Servo_GrabGround(bool is_near);/* 低位目标抓取动作，is_near 用于选择近距离或远距离动作*/
void Servo_GrabTree(uint8_t pose_index);/* 高位目标抓取动作，pose_index 选择 0~3 四套抓取姿态*/
void Servo_UnloadBasket(void);/* 仅使用 6 号舵机执行卸载动作*/

/* 通用采集动作：人工对正后执行，不区分高低位、成熟度和区域。 */
void Servo_CollectGeneric(void);

/* 视觉识别低位目标并抓取：target_id 可传 VISION_TARGET_ANY，表示任意类别都可追踪。 */
bool Servo_GrabGroundWithVision(uint8_t target_id, bool is_near, uint32_t timeout_ms);

/* 视觉识别高位树上目标并抓取：target_id 可传 VISION_TARGET_ANY，pose_index 复用 0~3 姿态。 */
bool Servo_GrabTreeWithVision(uint8_t target_id, uint8_t pose_index, uint32_t timeout_ms);

/* 统一视觉识别抓取入口：tree_target 为 true 走高位抓取，否则走低位抓取。 */
bool Servo_TrackAndGrabWithVision(uint8_t target_id, bool tree_target, uint8_t pose_index,
                                  bool ground_is_near, uint32_t timeout_ms);

/* 根据视觉坐标微调舵机，使目标逐步靠近设定中心和面积阈值。 */
void track_control(int tag_x, int tag_y, int tag_l, float px, float py, float pl, float ph,
                   bool allow_limit);

#ifdef __cplusplus
}
#endif

#endif
