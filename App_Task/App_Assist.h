//
// Created by gaoxu on 2026/11/22.
//

#ifndef INTELLIGENT_RESCUE_APP_ASSIST_H
#define INTELLIGENT_RESCUE_APP_ASSIST_H

#include <stdint.h>

#include "App_Task.h"

#define SAFE_SIDE_SETTLE_MS 500U // 下发右视舵机角度后等待舵机稳定的时间，单位 ms。
#define SAFE_TURN_SETTLE_MS 50U // 车身转向安全区到位后的停车等待时间，单位 ms。
#define SAFE_RECHECK_CAMERA_SETTLE_MS 0U // 转向后复检通过、镜头俯仰回正的等待时间，单位 ms。
#define SAFE_ANGLE_X_CENTER 680.0f // 右侧视时，安全区中心对准物资放置区所对应的目标 X，单位 px。
#define SAFE_ANGLE_X_CENTER_R 490.0f // 右侧视时，安全区中心对准伤员放置区所对应的目标 X，单位 px

#define GREEN_CAPTURE_FRONT_VIEW_ID 1U // 开机正视及首次捕捉、复检的视角编号。

#define ALIGN_TEST_X_KP         0.45f   // X 每偏差 1 像素，对应 0.5 cm/s 的前后速度修正
#define ALIGN_TEST_X_TOL_PX    5.0f   // X 偏差绝对值 ≤ 5 像素时到位

#define ALIGN_TEST_RED_CENTER_X_PX      530   // 红色安全区的目标中心 X，单位 px
#define ALIGN_TEST_DIVIDER_CENTER_X_PX  590   // 黑色分割线的目标中心 X，单位 px

/* 正式任务与 RESCUE_MODE_TURN_TEST 共用的正视找区参数。 */
#define TURN_TEST_DRIVE_SPEED_CM_S 50.0f // 搜索直行的航向闭环基础速度，单位 cm/s。
#define TURN_TEST_DRIVE_LIMIT_MM 450.0f // 每段搜索直行的最大距离，单位 mm（45 cm）。
#define TURN_TEST_SWEEP_HALF_DEG 45.0f // 相对按下时航向 x 的单侧扫描角度，单位度。
#define TURN_TEST_TARGET_LOST_MS 250U // 从最后一张有效目标画面收完起算的判丢时限，单位 ms。
#define TURN_TEST_LOST_DRIVE_SPEED_CM_S 30.0f // 判丢后沿当前航向找目标的基础速度，单位 cm/s。
#define TURN_TEST_LOST_DRIVE_MS 1000U // 判丢后从开始前进起算的找区时限，单位 ms。
#define TURN_TEST_MIN_DETECT_Y_PX 180U // 进入正视粗对准所需的最小目标中心 Y，单位 px，含下界。
#define TURN_TEST_CONFIRM_FRAME_COUNT 0U // 进入粗对准需要连续检出合格目标的新画面数。
#define TURN_TEST_APPROACH_WINDOW_FRAMES 10U // 粗靠近到位统计的滑动窗口帧数。
#define TURN_TEST_APPROACH_PASS_FRAMES 4U // 窗口内判成功所需的最少 X、Y 同时到位帧数。

/* KEY2 按下后以当时航向为基准搜索，优先粗对准黑框，其次红区，X、Y 到位停车。 */
void App_Key2_Turn_Test_Pro(void);

extern volatile uint8_t repeat_align_done;
extern volatile uint16_t repeat_divider_x_px;
void App_Key2_Repeat_Turn_Test_Pro(void);
extern volatile int32_t green_align_target_y_px; // 绿块对准测试的 Ozone 目标 Y，单位 px。
void App_Green_Align_Test_Pro(void);

typedef enum {
    GREEN_SELECT_TEST_WAIT_KEY,
    GREEN_SELECT_TEST_SEARCH,
    GREEN_SELECT_TEST_OBSERVE,
    GREEN_SELECT_TEST_CAPTURE_APPROACH,
    GREEN_SELECT_TEST_WAIT_FRAME_UP,
    GREEN_SELECT_TEST_IMPACT = 5, // 沿用 Ozone 的打乱状态编号。
    GREEN_SELECT_TEST_WAIT_RESTART,
    GREEN_SELECT_TEST_WAIT_CAPTURE_FRAME_DOWN, // 捕捉到位落框后停车等舵机稳定。
    GREEN_SELECT_TEST_WAIT_FRONT,
    GREEN_SELECT_TEST_PASSED,
    GREEN_SELECT_TEST_WAIT_FRAME_DOWN,
    GREEN_SELECT_TEST_RECHECK_REVERSE,
    GREEN_SELECT_TEST_CHECK_AFTER_REVERSE,
    GREEN_SELECT_TEST_SIMULATE_PLACE,
    GREEN_SELECT_TEST_WAIT_FRAME_DOWN_TO_SEARCH,
    GREEN_SELECT_TEST_TURN_TO_SEARCH, // 独立筛选测试第一次复检后转向安全区。
    GREEN_SELECT_TEST_WAIT_BEFORE_RECHECK,
    GREEN_SELECT_TEST_CHECK_AFTER_TURN,
    GREEN_SELECT_TEST_WAIT_FRONT_AFTER_TURN,
    GREEN_SELECT_TEST_WAIT_ORANGE_POST_REVERSE, // 橙块后退停车后等待前框恢复到正常落框角。
    GREEN_SELECT_TEST_CAPTURE_TIMEOUT_REVERSE, // 捕捉超时后退。
    GREEN_SELECT_TEST_CAPTURE_TIMEOUT_WAIT_DOWN, // 超时后退完成，停车等待前框落下。
} GreenSelectTestState;

extern volatile GreenSelectTestState green_select_test_state;
extern volatile uint8_t green_select_test_count;
extern volatile AppTransferDestination green_select_test_destination;

void App_Green_Capture_Reset_Timeouts(void);
void App_Green_Capture_Start(void);
void App_Green_Capture_Record_Result(uint8_t passed);
GreenSelectTestState App_Green_Capture_Pro(uint32_t *front_ready_ms);
GreenSelectTestState App_Followup_Capture_Pro(uint16_t front_view_id, uint32_t *front_ready_ms,
                                            AppTransferDestination *destination);
void App_Green_Select_Test_Init(void);
void App_Green_Select_Test_Pro(void);

/* 每轮搜索红色安全区并原地对准中心 X，停车到位返回 1。 */
uint8_t App_Align_Safe_X_Pro(void);

/* 每轮搜索红色安全区，先对准 X，再靠近至 XY 到位。丢失后从 X 重新开始，停车到位返回 1。 */
uint8_t App_Align_Safe_XY_Pro(void);

void App_Align_Safe_Init(float search_yaw_deg);
uint8_t App_Align_Safe_Turn_Pro(float start_yaw_deg, uint8_t *turn_started);

/*
 * 转向后复检通过且镜头回正稳定后，搜索、粗对准和右视对准。每轮推进一步。
 * 返回 0 表示仍在处理，1 表示已对准并停车。
 * start_yaw_deg 为 KEY2 按下时的校准航向，单位度。target_type 为视觉协议中的目标安全区类别。
 * front_view_id 为抓块时记录的视角编号。front_ready_ms 为相机回正稳定时刻，单位 ms。
 * side_target_x 为右视红区和分割线共用的对准目标 X，单位 px。
 * side_servo_deg 为镜头朝车身右侧时的偏航舵机设定角，单位度。side_settle_ms 为舵机稳定等待，单位 ms。
 */
uint8_t App_Align_Safe_Pro(float start_yaw_deg, uint8_t target_type, uint16_t front_view_id,
                           uint32_t front_ready_ms, float side_target_x, float side_servo_deg,
                           uint32_t side_settle_ms);

#endif //INTELLIGENT_RESCUE_APP_ASSIST_H
