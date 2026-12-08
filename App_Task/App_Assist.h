//
// Created by gaoxu on 2026/11/22.
//

#ifndef INTELLIGENT_RESCUE_APP_ASSIST_H
#define INTELLIGENT_RESCUE_APP_ASSIST_H

#include <stdint.h>

#include "App_Task.h"

#define SAFE_SIDE_SETTLE_MS 500U // 下发右视舵机角度后等待舵机稳定的时间，单位 ms。
#define SAFE_ANGLE_X_CENTER 680.0f // 右侧视时，安全区中心对准物资放置区所对应的目标 X，单位 px。
#define SAFE_ANGLE_X_CENTER_R 380.0f // 右侧视时，安全区中心对准伤员放置区所对应的目标 X，单位 px

#define GREEN_CAPTURE_FRONT_VIEW_ID 1U // 开机正视及首次捕捉、复检的视角编号。

#define ALIGN_TEST_X_KP         0.4f   // X 每偏差 1 像素，对应 0.5 cm/s 的前后速度修正
#define ALIGN_TEST_X_TOL_PX    5.0f   // X 偏差绝对值 ≤ 5 像素时到位

#define ALIGN_TEST_RED_CENTER_X_PX      530   // 红色安全区的目标中心 X，单位 px
#define ALIGN_TEST_DIVIDER_CENTER_X_PX  590   // 黑色分割线的目标中心 X，单位 px

typedef enum {
    SAFE_ALIGN_TEST_IDLE,
    SAFE_ALIGN_TEST_SEARCHING,
    SAFE_ALIGN_TEST_ALIGNING,
    SAFE_ALIGN_TEST_ALIGNED,
} SafeAlignTestStatus;

/* KEY2 单击后搜索红区并正视靠近，X、Y 到位停车。 */
void App_Key2_Turn_Test_Pro(void);
extern volatile float turn_test_approach_y_kp; // 红区测试的 Y 比例系数，单位 (cm/s)/px。

extern volatile uint8_t repeat_align_done;
extern volatile uint16_t repeat_divider_x_px;
void App_Key2_Repeat_Turn_Test_Pro(void);
void App_Green_Align_Test_Pro(void);

typedef enum {
    GREEN_SELECT_TEST_WAIT_KEY,
    GREEN_SELECT_TEST_SEARCH,
    GREEN_SELECT_TEST_OBSERVE,
    GREEN_SELECT_TEST_CAPTURE_APPROACH,
    GREEN_SELECT_TEST_WAIT_FRAME_UP,
    GREEN_SELECT_TEST_IMPACT = 5, // 沿用 Ozone 的打乱状态编号。
    GREEN_SELECT_TEST_WAIT_RESTART,
    GREEN_SELECT_TEST_CHECK,
    GREEN_SELECT_TEST_WAIT_FRONT,
    GREEN_SELECT_TEST_PASSED,
    GREEN_SELECT_TEST_WAIT_FRAME_DOWN,
    GREEN_SELECT_TEST_RECHECK_REVERSE,
    GREEN_SELECT_TEST_CHECK_AFTER_REVERSE,
    GREEN_SELECT_TEST_SIMULATE_PLACE,
} GreenSelectTestState;

extern volatile GreenSelectTestState green_select_test_state;
extern volatile uint8_t green_select_test_count;
extern volatile AppTransferDestination green_select_test_destination;

void App_Green_Capture_Start(void);
GreenSelectTestState App_Green_Capture_Pro(uint32_t *front_ready_ms);
GreenSelectTestState App_Followup_Capture_Pro(uint16_t front_view_id, uint32_t *front_ready_ms,
                                            AppTransferDestination *destination);
void App_Green_Select_Test_Init(void);
void App_Green_Select_Test_Pro(void);

/* 读取最近一轮正视测试的状态，供 OLED 显示。 */
SafeAlignTestStatus App_Get_Safe_Align_Test_Status(void);

/* 每轮搜索红色安全区并原地对准中心 X，停车到位返回 1。 */
uint8_t App_Align_Safe_X_Pro(void);

/* 每轮搜索红色安全区，先对准 X，再靠近至 XY 到位。丢失后从 X 重新开始，停车到位返回 1。 */
uint8_t App_Align_Safe_XY_Pro(void);

void App_Search_Safe_Zone(void);

/*
 * 从原地搜索到横向对准，每轮推进一步。返回 0 表示仍在处理，1 表示已对准并停车。
 * start_yaw_deg 为 KEY2 按下时的校准航向，单位度。target_type 为视觉协议中的目标安全区类别。
 * front_view_id 为抓块时记录的视角编号。front_ready_ms 为相机回正稳定时刻，单位 ms。
 * side_target_x 为右视红区和分割线共用的对准目标 X，单位 px。
 * side_servo_deg 为镜头朝车身右侧时的偏航舵机设定角，单位度。side_settle_ms 为舵机稳定等待，单位 ms。
 */
uint8_t App_Align_Safe_Pro(float start_yaw_deg, uint8_t target_type, uint16_t front_view_id,
                           uint32_t front_ready_ms, float side_target_x, float side_servo_deg,
                           uint32_t side_settle_ms);

#endif //INTELLIGENT_RESCUE_APP_ASSIST_H
