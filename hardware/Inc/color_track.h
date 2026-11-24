#ifndef COLOR_TRACK_H
#define COLOR_TRACK_H

#include <stdbool.h>

typedef enum {
    COLOR_TRACK_OFF,       /* 手柄未选中追踪或手柄超时 */
    COLOR_TRACK_SEARCH,    /* 已请求 K230 开始识别，等待首个有效目标 */
    COLOR_TRACK_FOLLOW,    /* 只根据本轮新色块坐标微调舵机 */
    COLOR_TRACK_LOCKED,    /* 连续 5 帧已居中，保持姿态 */
    COLOR_TRACK_LOST       /* 跟丢或视觉中断，等待重新确认 */
} ColorTrack_State;

/* 主循环每轮调用；enabled 来自最近的有效手柄快照。 */
void ColorTrack_Update(bool enabled);
ColorTrack_State ColorTrack_GetState(void);
/* 连续 5 帧位于中心死区内为锁定；不表示已测量距离或可以抓取。 */
bool ColorTrack_IsLocked(void);

#endif
