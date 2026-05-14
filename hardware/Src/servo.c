#include "servo.h"

float angle01 = 0.0f;
float angle02 = 0.0f;
float angle03 = 0.0f;
float angle04 = 0.0f;
float angle05 = 0.0f;
float angle06 = 0.0f;

static UART_HandleTypeDef *servo_uart = &huart5;

#define SERVO_GROUND_WRIST_COMPENSATION 10
#define SERVO_VISION_CENTER_X           320
#define SERVO_VISION_GROUND_Y           350
#define SERVO_VISION_TREE_LOW_Y         320
#define SERVO_VISION_TREE_HIGH_Y        280
#define SERVO_VISION_STABLE_COUNT       3U

#define SERVO3_HOME_DEG                 120.0f
#define SERVO3_MAX_DEG                  (SERVO3_HOME_DEG + 10.0f)
#define SERVO_BASE_HOME_DEG             131.0f
#define SERVO2_HOME_DEG                 120.0f
#define SERVO4_HOME_DEG                 213.0f
#define SERVO_SHOULDER_CLEAR_DEG        125.0f
#define SERVO_GRIPPER_MIN_DEG           110.0f
#define SERVO_GRIPPER_HOME_DEG          125.0f
#define SERVO_GRIPPER_MAX_DEG           150.0f
#define SERVO_GRIPPER_OPEN_DEG          SERVO_GRIPPER_MAX_DEG
#define SERVO_GRIPPER_CLOSED_DEG        SERVO_GRIPPER_MIN_DEG
#define SERVO_COLLECTOR_UP_DEG          120.0f
#define SERVO_COLLECTOR_DOWN_DEG        50.0f
#define SERVO_GRIPPER_SEQUENCE_MOVE_MS  1500U
#define SERVO_GRIPPER_SEQUENCE_HOLD_MS  2000U
#define SERVO_SEQUENCE_DELAY_MS         1000U
#define SERVO_BASE_HOME_MOVE_MS         2000U
#define SERVO_SEQUENCE_UNLOAD_HOLD_MS   5000U

static uint8_t vision_track_judge_times = 0U;
static bool vision_track_reached = false;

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
        if (position < 40.0f) {
            position = 40.0f;
        } else if (position > 200.0f) {
            position = 200.0f;
        }
        angle02 = position;
        break;
    case 3:
        if (position < 90.0f) {
            position = 90.0f;
        } else if (position > SERVO3_MAX_DEG) {
            position = SERVO3_MAX_DEG;
        }
        angle03 = position;
        break;
    case 4:
        if (position < 110.0f) {
            position = 110.0f;
        } else if (position > 240.0f) {
            position = 240.0f;
        }
        angle04 = position;
        break;
    case 5:
        if (position < SERVO_GRIPPER_MIN_DEG) {
            position = SERVO_GRIPPER_MIN_DEG;
        } else if (position > SERVO_GRIPPER_MAX_DEG) {
            position = SERVO_GRIPPER_MAX_DEG;
        }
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

static void Servo_InitializeArmHome(void)
{
    Servo_Do(3, SERVO3_HOME_DEG, 800);
    Servo_Do(2, SERVO2_HOME_DEG, 800);
    Servo_Do(4, SERVO4_HOME_DEG, 800);
    HAL_Delay(800);

    Servo_Do(1, SERVO_BASE_HOME_DEG, 800);
    HAL_Delay(800);

    Servo_Do(5, SERVO_GRIPPER_HOME_DEG, 300);
    HAL_Delay(300);
}

void Servo_SetCollectorUpper(void)
{
    Servo_Do(6, SERVO_COLLECTOR_UP_DEG, 500);
}

void Servo_SetCollectorLower(void)
{
    Servo_Do(6, SERVO_COLLECTOR_DOWN_DEG, 500);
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
    Servo_Do(3, SERVO3_HOME_DEG, 800);
    Servo_Do(2, SERVO2_HOME_DEG, 800);
    Servo_Do(4, SERVO4_HOME_DEG, 800);
    HAL_Delay(800);
    /* 竖直方向关节先避让，再把底座转回中位。 */
    Servo_Do(1, SERVO_BASE_HOME_DEG, 800);
    HAL_Delay(800);
    /* 收集机构和夹爪回到待机位置。 */
    Servo_SetCollectorUpper();
    HAL_Delay(500);
    Servo_Do(5, SERVO_GRIPPER_HOME_DEG, 300);
    HAL_Delay(300);
}

void Servo_ReturnHome(void)
{
    /* 每次抓取后统一回到初始姿态。 */
    Servo_Do(2, SERVO_SHOULDER_CLEAR_DEG, 800);
    HAL_Delay(800);

    Servo_Do(1, SERVO_BASE_HOME_DEG, 1000);
    HAL_Delay(1000);

    Servo_Do(5, SERVO_GRIPPER_OPEN_DEG, 500);
    HAL_Delay(2000);

    Servo_InitializeArmHome();
}

void Servo_UnloadBasket(void)
{
    /* 6 号舵机先倾倒收集机构，再恢复原位。 */
    Servo_Do(6, SERVO_COLLECTOR_DOWN_DEG, 800);
    Servo_Do(6, SERVO_COLLECTOR_UP_DEG, 1000);
    HAL_Delay(1000);
}

void Servo_RunSdSequence(void)
{
    Servo_Do(5, SERVO_GRIPPER_MIN_DEG, SERVO_GRIPPER_SEQUENCE_MOVE_MS);
    HAL_Delay(SERVO_GRIPPER_SEQUENCE_HOLD_MS);

    Servo_Do(5, SERVO_GRIPPER_MAX_DEG, SERVO_GRIPPER_SEQUENCE_MOVE_MS);
    HAL_Delay(SERVO_GRIPPER_SEQUENCE_HOLD_MS);

    Servo_Do(2, SERVO2_HOME_DEG, 500);
    HAL_Delay(SERVO_SEQUENCE_DELAY_MS);

    Servo_Do(3, SERVO3_HOME_DEG, 500);
    HAL_Delay(SERVO_SEQUENCE_DELAY_MS);

    Servo_Do(1, SERVO_BASE_HOME_DEG, SERVO_BASE_HOME_MOVE_MS);
    HAL_Delay(SERVO_SEQUENCE_DELAY_MS);

    Servo_Do(2, 140.0f, 500);
    HAL_Delay(SERVO_SEQUENCE_DELAY_MS);

    Servo_Do(4, angle04 - 65.0f, 500);
    HAL_Delay(SERVO_SEQUENCE_DELAY_MS);

    Servo_Do(5, SERVO_GRIPPER_MIN_DEG, SERVO_GRIPPER_SEQUENCE_MOVE_MS);
    HAL_Delay(SERVO_GRIPPER_SEQUENCE_HOLD_MS);

    Servo_Do(1, SERVO_BASE_HOME_DEG, 800);
    Servo_Do(2, SERVO2_HOME_DEG, 800);
    Servo_Do(3, SERVO3_HOME_DEG, 800);
    Servo_Do(4, SERVO4_HOME_DEG, 800);
    Servo_Do(5, SERVO_GRIPPER_HOME_DEG, 800);
    Servo_Do(6, SERVO_COLLECTOR_UP_DEG, 800);
    HAL_Delay(SERVO_SEQUENCE_DELAY_MS);

    Servo_Do(6, SERVO_COLLECTOR_DOWN_DEG, 800);
    HAL_Delay(SERVO_SEQUENCE_UNLOAD_HOLD_MS);
    Servo_Do(6, SERVO_COLLECTOR_UP_DEG, 800);
}

void Servo_PrepareNearGrab(void)
{
    /* 近距离目标使用固定下探姿态，便于后续夹取。 */
    Servo_Do(2, 115.0f, 1000);
    Servo_Do(3, 115.0f, 1000);
    Servo_Do(4, 230.0f, 1000);
    HAL_Delay(1000);
}

static void Servo_PrepareGroundVision(bool is_near)
{
    if (is_near) {
        Servo_PrepareNearGrab();
        return;
    }

    /* 复用原工程 AC_Find() 的低位远距离搜索起始姿态。 */
    Servo_Do(2, 125.0f, 800);
    Servo_Do(4, 128.0f, 300);
    Servo_Do(3, 150.0f, 800);
    HAL_Delay(800);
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
        Servo_Do(5, SERVO_GRIPPER_CLOSED_DEG, 500);
        HAL_Delay(500);
    } else {
        /* 近距离低位目标：直接使用紧凑抓取姿态。 */
        Servo_Do(4, 225.0f, 1000);
        Servo_Do(3, 118.0f, 1000);
        Servo_Do(2, 175.0f, 1000);
        HAL_Delay(1000);
        Servo_Do(5, SERVO_GRIPPER_CLOSED_DEG, 500);
        HAL_Delay(500);
    }
}

void Servo_CollectGeneric(void)
{
    /* 通用采集：人工先用遥控器完成对正，SD=1 后从当前姿态执行完整夹取并回初始位。 */
    Servo_Do(4, angle04 - 58.0f, 600);
    Servo_Do(3, angle03 + 5.0f, 1000);
    Servo_Do(2, angle02 + 15.0f, 1000);
    HAL_Delay(1000);

    Servo_Do(4, angle04 + 5.0f + SERVO_GROUND_WRIST_COMPENSATION * 2.0f, 1000);
    Servo_Do(3, angle03 - 52.0f, 1500);
    Servo_Do(2, angle02 + 19.0f, 1600);
    HAL_Delay(1600);

    Servo_Do(4, angle04 + 7.0f, 500);
    Servo_Do(2, angle02 + 2.0f, 500);
    HAL_Delay(600);
    Servo_Do(5, SERVO_GRIPPER_CLOSED_DEG, 500);
    HAL_Delay(500);

    Servo_ReturnHome();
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
        Servo_Do(5, SERVO_GRIPPER_CLOSED_DEG, 500);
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
        Servo_Do(5, SERVO_GRIPPER_CLOSED_DEG, 500);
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
        Servo_Do(5, SERVO_GRIPPER_CLOSED_DEG, 500);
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
        Servo_Do(5, SERVO_GRIPPER_CLOSED_DEG, 500);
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

void track_control(int tag_x, int tag_y, int tag_l, float px, float py, float pl, float ph,
                   bool allow_limit)
{
    (void)allow_limit;

    /* 不同果蔬的面积读数略有差异，沿用源工程对阈值的补偿。 */
    if (common_id == 7U) {
        tag_l -= 10;
    } else if (common_id == 9U) {
        tag_l += 30;
    }

    /* 目标还不够近时，根据视觉坐标偏差微调底座和机械臂姿态。 */
    if ((tag_l > 0) && ((int)l_sxt < tag_l)) {
        if ((x_sxt < (uint16_t)(tag_x - 20)) && ((int)l_sxt < (tag_l - 2))) {
            angle01 += px;
            Servo_Do(1, angle01, 1);
        }

        if ((x_sxt > (uint16_t)(tag_x + 20)) && ((int)l_sxt < (tag_l - 2))) {
            angle01 -= px;
            Servo_Do(1, angle01, 1);
        }

        if ((y_sxt < (uint16_t)(tag_y - 40)) && ((int)l_sxt < tag_l)) {
            angle03 -= py;
            Servo_Do(3, angle03, 1);
        }

        if ((y_sxt > (uint16_t)(tag_y + 40)) && ((int)l_sxt < tag_l)) {
            angle03 += py;
            Servo_Do(3, angle03, 1);
        }

        angle04 -= ph;
        angle02 += pl;
        Servo_Do(2, angle02, 1);
        Servo_Do(4, angle04, 1);
        vision_track_judge_times = 0U;
    } else {
        /* 连续多次达到面积阈值后才认为追踪完成，减少单帧抖动误判。 */
        if (vision_track_judge_times < SERVO_VISION_STABLE_COUNT) {
            vision_track_judge_times++;
        }
        if (vision_track_judge_times >= SERVO_VISION_STABLE_COUNT) {
            vision_track_reached = true;
        }
    }
}

static bool Servo_RunVisionTracking(uint8_t target_id, int tag_y, int tag_l, float px,
                                    float py, float pl, float ph, uint32_t timeout_ms)
{
    uint32_t start_time = HAL_GetTick();

    vision_track_judge_times = 0U;
    vision_track_reached = false;
    (void)Vision_StartReceive();

    /* 在超时时间内持续消费视觉帧，识别到指定目标后执行一次追踪控制。 */
    while ((HAL_GetTick() - start_time) < timeout_ms) {
        Vision_Target target;

        if (Vision_ProcessData(target_id, &target) && (target.area > 0U)) {
            track_control(SERVO_VISION_CENTER_X, tag_y, tag_l, px, py, pl, ph, true);
            if (vision_track_reached) {
                return true;
            }
        }

        HAL_Delay(20U);
    }

    return false;
}

bool Servo_GrabGroundWithVision(uint8_t target_id, bool is_near, uint32_t timeout_ms)
{
    bool tracked;

    /* 近距离目标先进入固定下探姿态，再启动视觉 A 模式进行追踪。 */
    Servo_PrepareGroundVision(is_near);

    (void)Vision_StartModeA();
    tracked = Servo_RunVisionTracking(target_id, SERVO_VISION_GROUND_Y,
                                      is_near ? -100 : 90,
                                      is_near ? 0.0f : 0.5f,
                                      is_near ? 0.0f : 2.0f,
                                      is_near ? 0.0f : 1.0f,
                                      0.0f,
                                      timeout_ms);
    (void)Vision_Stop();

    /* 追踪完成后复用现有低位抓取动作，保持机械臂动作接口不变。 */
    Servo_GrabGround(is_near);

    Servo_ReturnHome();

    return tracked;
}

bool Servo_GrabTreeWithVision(uint8_t target_id, uint8_t pose_index, uint32_t timeout_ms)
{
    int tag_y = SERVO_VISION_TREE_HIGH_Y;
    int tag_l = 75;
    float px = 1.0f;
    float ph = 1.0f;
    bool tracked;

    /* 树上四个姿态对应不同视觉目标面积和横向追踪增益。 */
    switch (pose_index) {
    case 0:
        tag_y = SERVO_VISION_TREE_LOW_Y;
        tag_l = 100;
        px = 0.5f;
        ph = 0.5f;
        break;
    case 2:
        tag_l = 120;
        px = 0.5f;
        ph = 0.5f;
        break;
    case 1:
    case 3:
    default:
        break;
    }

    (void)Vision_StartModeB();
    tracked = Servo_RunVisionTracking(target_id, tag_y, tag_l, px, 2.0f, 1.0f, ph,
                                      timeout_ms);
    (void)Vision_Stop();

    /* 追踪完成后复用现有高位抓取动作。 */
    if (tracked) {
        Servo_GrabTree(pose_index);
    } else {
        Servo_ReturnHome();
    }

    return tracked;
}

bool Servo_TrackAndGrabWithVision(uint8_t target_id, bool tree_target, uint8_t pose_index,
                                  bool ground_is_near, uint32_t timeout_ms)
{
    /* 统一业务入口，方便上层按目标类型选择低位或高位视觉抓取流程。 */
    if (tree_target) {
        return Servo_GrabTreeWithVision(target_id, pose_index, timeout_ms);
    }

    return Servo_GrabGroundWithVision(target_id, ground_is_near, timeout_ms);
}
