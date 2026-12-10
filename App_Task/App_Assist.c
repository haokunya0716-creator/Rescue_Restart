//
// Created by gaoxu on 2026/11/22.
//

#include "App_Assist.h"

#include <math.h>
#include <stddef.h>

#include "App_Task.h"
#include "App_BlockCrowd.h"
#include "App_BlockTrack.h"
#include "JY901S.h"
#include "app_button.h"
#include "app_encoder.h"
#include "app_line_pid.h"
#include "app_motor.h"
#include "app_servo.h"
#include "app_speed.h"
#include "task.h"

#define SAFE_LEFT_OFFSET_DEG 90.0f // 场地左侧航向相对起始航向的角度，逆时针为正，单位度。
#define SAFE_SEARCH_SPEED 20.0f // 正视未检出目标时原地搜索的单轮速度绝对值，单位 cm/s。
#define SAFE_FRONT_FRAME_MAX_AGE_MS 250U // 正视找区可用画面的接收年龄上限，单位 ms。
#define SAFE_ALIGN_FRONT_SETTLE_MS 400U // 正式任务转到找区基准航向后开始看正视画面前的等待时间。
#define SAFE_APPROACH_Y_KP 0.4f // 正式任务和重复测试的安全区粗靠近 Y 比例系数，单位 (cm/s)/px。
#define SAFE_APPROACH_MAX_SPEED_CM_S 40.0f // 正式任务和重复测试的安全区粗靠近基础速度上限。
#define REPEAT_SAFE_BLUE_TARGET_Y_PX 150.0f // 重复测试正视粗对准蓝区时的检测框中心 Y 目标，单位 px。
#define SAFE_LEGACY_APPROACH_MAX_SPEED_CM_S 25.0f // 旧红区和独立正视 XY 测试的基础速度上限。
#define SAFE_DIVIDER_X_TOL_PX 3.0f // 右视黑线的 X 到位容差，单位 px。
#define SAFE_SIDE_VIEW_ID 2U // 开机正视编号为 1，转横并右看后使用编号 2 区分侧视帧。
#define SAFE_SIDE_VIEW_YAW (-900) // 协议里的侧视目标，相对车头向右 90°，单位 0.1°。

#define GREEN_SELECT_TRACK_X_TOL_PX 120.0f // 首趟和后续相对上一次成功关联中心的 X 容差，单位 px。
#define GREEN_SELECT_TRACK_Y_TOL_PX 80.0f // 首趟和后续相对上一次成功关联中心的 Y 容差，单位 px。
#define GREEN_SELECT_SERVO_SETTLE_MS 500U // 前框抬落及复检后镜头回正的稳定等待时间，单位 ms。
#define GREEN_SELECT_GREEN_SCORE 5U
#define GREEN_SELECT_INJURED_SCORE 15U
#define GREEN_SELECT_RECHECK_REVERSE_SPEED_CM_S 30.0f
#define GREEN_SELECT_RECHECK_REVERSE_MS 600U
#define GREEN_SELECT_SIMULATE_PLACE_MS 3000U

/* 安全区对准的子状态，任务函数在主循环中逐轮推进。 */
typedef enum {
    SAFE_ALIGN_START_FRONT,    // 本趟复检通过后下发正视找区的基准航向。
    SAFE_ALIGN_TURN_FRONT,     // 仅用 IMU 转到起始航向的对面。
    SAFE_ALIGN_WAIT_FRONT,     // 停车等满 400 ms 后使用到位后的同视角画面。
    SAFE_ALIGN_FRONT,          // 推进共用正视找区和粗对准。
    SAFE_ALIGN_TURN_LEFT,      // 执行 IMU 角度闭环，转到场地左侧的绝对航向。
    SAFE_ALIGN_WAIT_SIDE_VIEW, // 车身停住，等待右看舵机稳定和相机回传新视角。
    SAFE_ALIGN_LATERAL_RED,    // 保持侧向航向，先使用右视红区中心 X 对准。
    SAFE_ALIGN_LATERAL_DIVIDER // 红区到位后使用右视分割线中心 X 对准。
} SafeAlignState;

/*
 * 从 scene 的当前检测列表选择 target_type 对应的安全区。
 * target_cx 为本阶段目标 X，单位 px。同类目标取横向误差最小者，同距保留靠前者。
 * 返回指向 scene 中所选条目的指针，无匹配目标返回 NULL，条目只供本轮读取。
 */
static const RescueObject *App_Select_Safe_Zone(const RescueScene *scene, uint8_t target_type, float target_cx) {
    const RescueObject *selected = NULL; // 本轮选中的目标，NULL 表示没有匹配目标。
    float best_error = 0.0f; // 当前候选与目标 X 的最小绝对偏差，单位 px。

    for (uint8_t i = 0U; i < scene->object_count; ++i) { // i 对应场景检测列表下标。
        const RescueObject *zone = &scene->objects[i]; // 当前正在比较的检测条目。
        if (zone->type != target_type) {
            continue;
        }

        const float error = fabsf(target_cx - zone->cx); // 本条检测中心到目标 X 的绝对偏差，单位 px。
        if (selected == NULL || error < best_error) {
            selected = zone;
            best_error = error;
        }
    }

    return selected;
}

static SafeAlignTestStatus safe_align_test_status = SAFE_ALIGN_TEST_IDLE;

/**
 * @brief 按指定的 X 容差对准右视目标，移动时保持侧向航向。
 * @param object_cx 当前有效目标的中心 X，单位 px。
 * @param target_x 目标中心 X，单位 px。
 * @param tolerance_px X 的双向到位容差，单位 px，包含边界。
 * @return 0 表示仍在对准，1 表示到位并已停车。
 */
static uint8_t App_Align_Safe_Side_X_Pro(uint16_t object_cx, float target_x, float tolerance_px) {
    const float error_px = object_cx - target_x;
    if (fabsf(error_px) <= tolerance_px) {
        App_Speed_Set(0.0f, 0.0f);
        return 1U;
    }

    PERIODIC_START(SAFE_X_HEADING, 15U)
        // 目标中心偏左时倒车，偏右时前进。航向环保持粗靠近结束时设置的侧向目标。
        const float speed = fminf(60.0f, fmaxf(-60.0f, ALIGN_TEST_X_KP * error_px));
        App_Heading_Pro(speed);
        return 0U;
    PERIODIC_END
    App_Speed_Pro();
    return 0U;
}

#if defined(ALIGN_TEST_RED_CENTER_X_PX) && defined(ALIGN_TEST_DIVIDER_CENTER_X_PX)
static uint8_t App_Test_Align_X_With_Tolerance(uint8_t type, float target_x, float tolerance_px) {
    const AppVisionObject *target = App_Select_Find_Target(&app_vision, type, target_x);
    if (target == NULL) {
        App_Speed_Set(0.0f, 0.0f);
        return 0U;
    }
    return App_Align_Safe_Side_X_Pro(target->cx, target_x, tolerance_px);
}

static uint8_t App_Test_Align_X_With_Heading(uint8_t type, float target_x) {
    return App_Test_Align_X_With_Tolerance(type, target_x, ALIGN_TEST_X_TOL_PX);
}
#endif

volatile float turn_test_approach_y_kp = APPROACH_DEFAULT_Y_KP; // 正视粗靠近的 Y 比例系数，单位 (cm/s)/px。

typedef enum {
    SAFE_FRONT_CHECK,
    SAFE_FRONT_TURN_RIGHT,
    SAFE_FRONT_SWEEP_LEFT,
    SAFE_FRONT_TURN_TO_DRIVE,
    SAFE_FRONT_DRIVE,
    SAFE_FRONT_ALIGN_X,
    SAFE_FRONT_APPROACH,
    SAFE_FRONT_LOST_DRIVE,
    SAFE_FRONT_RESTART_SEARCH,
    SAFE_FRONT_DONE
} SafeFrontSearchState;

typedef struct {
    SafeFrontSearchState state;
    float search_yaw_deg; // 本趟面向安全区的基准航向，单位度。
    float sweep_last_yaw_deg;
    float sweep_progress_deg; // 自右端目标起算的有符号左扫角度。
    int64_t drive_start_left, drive_start_right;
    uint32_t last_red_received_ms;
    uint32_t lost_drive_start_ms;
    uint32_t red_confirm_count;
    uint8_t has_last_confirm_frame;
    uint16_t last_confirm_frame_id;
    uint32_t last_confirm_capture_ms;
    uint8_t approach_frame_results[TURN_TEST_APPROACH_WINDOW_FRAMES];
    uint32_t approach_frame_count, approach_pass_count, approach_next_index;
    uint16_t last_approach_frame_id;
    uint32_t last_approach_capture_ms;
} SafeFrontSearch;

static SafeFrontSearch safe_front_search;

/**
 * @brief 开始一趟正视安全区搜索，清空上一趟的搜索和统计数据。
 * @param search_yaw_deg 本趟面向安全区的绝对航向，单位度。
 * @note 由独立测试按键启动时或正式任务复检通过后调用。
 */
static void App_Safe_Front_Search_Init(float search_yaw_deg) {
    safe_front_search = (SafeFrontSearch){
        .state = SAFE_FRONT_CHECK,
        .search_yaw_deg = search_yaw_deg
    };
    safe_align_test_status = SAFE_ALIGN_TEST_SEARCHING;
}

/**
 * @brief 推进本趟的正视搜索、原地对 X 和粗靠近。
 * @param target_type 安全区目标在视觉协议中的类别。
 * @param front_view_id 本趟使用的正视视角编号。
 * @param front_ready_ms 正式任务接收正视场景的最早时间，单位 ms。独立测试传 NULL。
 * @param approach_y_kp 粗靠近的 Y 比例系数，单位 (cm/s)/px。
 * @param approach_max_speed 粗靠近的基础轮速上限，单位 cm/s。
 * @return 仍在搜索或粗对准返回 0，粗对准到位且已停车返回 1。
 */
static uint8_t App_Safe_Front_Search_Pro(uint8_t target_type, uint16_t front_view_id,
                                        const uint32_t *front_ready_ms, float approach_y_kp,
                                        float approach_max_speed) {
    SafeFrontSearch *search = &safe_front_search;
    if (search->state == SAFE_FRONT_DONE) {
        return 1U;
    }

    const uint8_t turning_with_angle_loop = search->state == SAFE_FRONT_TURN_RIGHT ||
        search->state == SAFE_FRONT_TURN_TO_DRIVE || search->state == SAFE_FRONT_RESTART_SEARCH;
    const uint32_t now_ms = HAL_GetTick();
    RescueScene scene;
    const uint8_t scene_valid = turning_with_angle_loop == 0U &&
        Rescue_Usart2_GetScene(&scene) != 0U &&
        scene.view_id == front_view_id && now_ms - scene.received_ms < SAFE_FRONT_FRAME_MAX_AGE_MS &&
        (front_ready_ms == NULL || now_ms - scene.received_ms <= now_ms - *front_ready_ms);
    const RescueObject *zone = scene_valid != 0U
        ? App_Select_Safe_Zone(&scene, target_type, FIND_SAFE_X)
        : NULL;

    const uint8_t aligning = search->state == SAFE_FRONT_ALIGN_X || search->state == SAFE_FRONT_APPROACH;
    if (aligning == 0U && zone != NULL && zone->cy < TURN_TEST_MIN_DETECT_Y_PX) {
        zone = NULL;
    }

    if (zone == NULL) {
        search->red_confirm_count = 0U;
    } else if (aligning != 0U) {
        search->last_red_received_ms = scene.received_ms;
    } else if ((search->state != SAFE_FRONT_LOST_DRIVE ||
                scene.received_ms - search->lost_drive_start_ms <= TURN_TEST_LOST_DRIVE_MS) &&
               (search->has_last_confirm_frame == 0U || scene.frame_id != search->last_confirm_frame_id ||
                scene.capture_ms != search->last_confirm_capture_ms)) {
        search->has_last_confirm_frame = 1U;
        search->last_confirm_frame_id = scene.frame_id;
        search->last_confirm_capture_ms = scene.capture_ms;
        ++search->red_confirm_count;
        if (search->red_confirm_count >= TURN_TEST_CONFIRM_FRAME_COUNT) {
            search->red_confirm_count = 0U;
            search->last_red_received_ms = scene.received_ms;
            App_Speed_Set(0.0f, 0.0f);
            App_LinePID_Reset();
            search->state = SAFE_FRONT_ALIGN_X;
            safe_align_test_status = SAFE_ALIGN_TEST_ALIGNING;
            return 0U;
        }
    }

    if (search->state == SAFE_FRONT_LOST_DRIVE && now_ms - search->lost_drive_start_ms >= TURN_TEST_LOST_DRIVE_MS) {
        App_Speed_Set(0.0f, 0.0f);
        search->state = SAFE_FRONT_RESTART_SEARCH;
        return 0U;
    }

    float yaw_deg;
    if (IMU_GetFreshYaw(&yaw_deg, APP_KEY2_YAW_MAX_AGE_MS) == 0U) {
        App_Speed_Set(0.0f, 0.0f);
        return 0U;
    }

    if (search->state == SAFE_FRONT_APPROACH && scene_valid != 0U &&
        (scene.frame_id != search->last_approach_frame_id || scene.capture_ms != search->last_approach_capture_ms)) {
        search->last_approach_frame_id = scene.frame_id;
        search->last_approach_capture_ms = scene.capture_ms;
        const uint8_t frame_passed = zone != NULL &&
            fabsf(FIND_SAFE_X - zone->cx) <= FIND_SAFE_ERR_MAX_X &&
            fabsf(FIND_SAFE_Y - zone->cy) <= FIND_SAFE_ERR_MIN_Y;
        if (search->approach_frame_count < TURN_TEST_APPROACH_WINDOW_FRAMES) {
            ++search->approach_frame_count;
        } else {
            search->approach_pass_count -= search->approach_frame_results[search->approach_next_index];
        }
        search->approach_frame_results[search->approach_next_index] = frame_passed;
        search->approach_pass_count += frame_passed;
        search->approach_next_index = (search->approach_next_index + 1U) % TURN_TEST_APPROACH_WINDOW_FRAMES;
        if (search->approach_frame_count == TURN_TEST_APPROACH_WINDOW_FRAMES &&
            search->approach_pass_count >= TURN_TEST_APPROACH_PASS_FRAMES && zone != NULL) {
            App_Speed_Set(0.0f, 0.0f);
            App_LinePID_Reset();
            search->state = SAFE_FRONT_DONE;
            safe_align_test_status = SAFE_ALIGN_TEST_ALIGNED;
            return 1U;
        }
    }

    if (aligning != 0U && zone == NULL) {
        // 短时漏检时保留轮速目标，主循环持续运行轮速闭环。
        if (now_ms - search->last_red_received_ms >= TURN_TEST_TARGET_LOST_MS) {
            App_LinePID_Reset();
            Set_Angle_Target(yaw_deg);
            search->lost_drive_start_ms = HAL_GetTick();
            search->state = SAFE_FRONT_LOST_DRIVE;
            safe_align_test_status = SAFE_ALIGN_TEST_SEARCHING;
            App_Heading_Pro(TURN_TEST_LOST_DRIVE_SPEED_CM_S);
        }
        return 0U;
    }

    switch (search->state) {
        case SAFE_FRONT_CHECK:
            if (zone == NULL && (front_ready_ms == NULL ||
                (scene_valid != 0U && (scene.flags & RESCUE_SCENE_TRUNCATED) == 0U))) {
                Set_Angle_Target(search->search_yaw_deg - TURN_TEST_SWEEP_HALF_DEG);
                search->state = SAFE_FRONT_TURN_RIGHT;
            }
            break;

        case SAFE_FRONT_TURN_RIGHT:
            if (App_Angle_Pro() == 1U) {
                search->sweep_last_yaw_deg = yaw_deg;
                search->sweep_progress_deg = remainderf(
                    yaw_deg - (search->search_yaw_deg - TURN_TEST_SWEEP_HALF_DEG), 360.0f);
                search->state = SAFE_FRONT_SWEEP_LEFT;
            }
            break;

        case SAFE_FRONT_SWEEP_LEFT:
            // 红区确认够帧已转入粗对准。画面不可用时留在本段，恢复后沿用扫描进度。
            if (scene_valid == 0U || (scene.flags & RESCUE_SCENE_TRUNCATED) != 0U) {
                App_Speed_Set(0.0f, 0.0f);
                break;
            }
            search->sweep_progress_deg += remainderf(yaw_deg - search->sweep_last_yaw_deg, 360.0f);
            search->sweep_last_yaw_deg = yaw_deg;
            if (search->sweep_progress_deg >= 2.0f * TURN_TEST_SWEEP_HALF_DEG) {
                App_Speed_Set(0.0f, 0.0f);
                Set_Angle_Target(search->search_yaw_deg);
                search->state = SAFE_FRONT_TURN_TO_DRIVE;
            } else {
                App_Speed_Set(-SAFE_SEARCH_SPEED, SAFE_SEARCH_SPEED);
                App_Speed_Pro();
            }
            break;

        case SAFE_FRONT_LOST_DRIVE:
            App_Heading_Pro(TURN_TEST_LOST_DRIVE_SPEED_CM_S);
            break;

        case SAFE_FRONT_RESTART_SEARCH:
            Set_Angle_Target(search->search_yaw_deg);
            search->state = SAFE_FRONT_TURN_TO_DRIVE;
            break;

        case SAFE_FRONT_TURN_TO_DRIVE:
            if (App_Angle_Pro() == 1U) {
                App_Encoder_GetCounts(&search->drive_start_left, &search->drive_start_right);
                search->state = SAFE_FRONT_DRIVE;
            }
            break;

        case SAFE_FRONT_DRIVE: {
            int64_t left, right;
            App_Encoder_GetCounts(&left, &right);
            const float traveled_mm = ((float)(left - search->drive_start_left) +
                                       (float)(right - search->drive_start_right)) *
                                      (0.5f * PULSE_TO_DISTANCE_RATIO);
            if (traveled_mm < TURN_TEST_DRIVE_LIMIT_MM) {
                App_Heading_Pro(TURN_TEST_DRIVE_SPEED_CM_S);
                break;
            }
            App_Speed_Set(0.0f, 0.0f);
            Set_Angle_Target(search->search_yaw_deg - TURN_TEST_SWEEP_HALF_DEG);
            search->state = SAFE_FRONT_TURN_RIGHT;
            break;
        }

        case SAFE_FRONT_ALIGN_X:
            if (App_LinePID_WithTarget_Pro(zone->cx, FIND_SAFE_X, FIND_SAFE_ERR_MAX_X) == 1U) {
                search->approach_frame_count = 0U;
                search->approach_pass_count = 0U;
                search->approach_next_index = 0U;
                search->last_approach_frame_id = scene.frame_id;
                search->last_approach_capture_ms = scene.capture_ms;
                search->state = SAFE_FRONT_APPROACH;
            }
            break;

        case SAFE_FRONT_APPROACH:
            (void)App_Approach_WithTarget_Pro(zone->cx, zone->cy, FIND_SAFE_X, FIND_SAFE_Y,
                                            FIND_SAFE_ERR_MAX_X, FIND_SAFE_ERR_MIN_Y,
                                            approach_y_kp, approach_max_speed);
            break;

        case SAFE_FRONT_DONE:
            break;
    }

    return 0U;
}

/**
 * @brief 按 KEY2 启动独立测试，用按下时的航向搜索并正视粗对准红区。
 * @note 主循环更新视觉后调用，对准完成时保持停车。
 */
void App_Key2_Turn_Test_Pro(void) {
    static uint8_t started;
    const uint8_t pressed = App_Button_TakeKey2Press();
    key2_flag = 0;
    if (started == 0U) {
        if (pressed == 0U) {
            return;
        }
        if (App_Button_Key2PressedYawIsValid() == 0U) {
            App_Speed_Set(0.0f, 0.0f);
            return;
        }
        App_Safe_Front_Search_Init(App_Button_Key2PressedYaw());
        started = 1U;
    }
    (void)App_Safe_Front_Search_Pro(SAFE_ALIGN_TARGET_TYPE, GREEN_CAPTURE_FRONT_VIEW_ID, NULL,
                                   turn_test_approach_y_kp, SAFE_LEGACY_APPROACH_MAX_SPEED_CM_S);
}

volatile uint8_t repeat_align_done = 0U; // 横向对准到位后置 1，停车后由 Ozone 写 0 开始下一轮。
volatile uint16_t repeat_divider_x_px = ALIGN_TEST_DIVIDER_CENTER_X_PX; // 重复测试右视红区和黑线共用的目标 X，单位 px。

static uint8_t App_Repeat_Turn_Test_Approach_Pro(uint8_t allow_blue);

/**
 * @brief 推进 KEY2 两次单击启动的重复横向对准和转向测试。
 *
 * 在主循环更新视觉数据后调用。第一次单击保存按下时的航向，第二次启动搜索。
 * 停车观察时由 repeat_align_done 的值决定是否开始下一轮。
 */
void App_Key2_Repeat_Turn_Test_Pro(void) {
    static enum {
        WAIT_CAPTURE_YAW, WAIT_START, APPROACH_SAFE_ZONE, TURN_FROM_BLUE, APPROACH_RED, TURN_TO_SIDE,
        ALIGN_RED, ALIGN_DIVIDER, TURN_TO_OPPOSITE, WAIT_REPEAT
    } state = WAIT_CAPTURE_YAW;
    static float start_yaw_deg;

    switch (state) {
        case WAIT_CAPTURE_YAW:
            if (key2_flag == 1) {
                key2_flag = 0;
                start_yaw_deg = App_Button_Key2PressedYaw();
                state = WAIT_START;
            }
            break;
        case WAIT_START:
            if (key2_flag != 1) {
                break;
            }
            key2_flag = 0;
            App_Servo_SetAngle(&servo_3, BASIC_SERVO_3_DEG);
            state = APPROACH_SAFE_ZONE;
            /* fall through */
        case APPROACH_SAFE_ZONE:
        case APPROACH_RED: {
            const uint8_t aligned_type = App_Repeat_Turn_Test_Approach_Pro(state == APPROACH_SAFE_ZONE);
            if (aligned_type == RESCUE_OBJECT_BLUE_SAFE_ZONE) {
                Set_Angle_Target(start_yaw_deg + 180.0f);
                state = TURN_FROM_BLUE;
            } else if (aligned_type == SAFE_ALIGN_TARGET_TYPE) {
                App_Servo_SetAngle(&servo_1, 20.0f);
                App_Servo_SetAngle(&servo_3, SAFE_SIDE_SERVO_DEG);
                Set_Angle_Target(start_yaw_deg + SAFE_LEFT_OFFSET_DEG);
                state = TURN_TO_SIDE;
            }
            break;
        }
        case TURN_FROM_BLUE:
            if (App_Angle_Pro() == 1U) {
                state = APPROACH_RED;
            }
            break;
        case TURN_TO_SIDE:
            if (App_Angle_Pro() != 1U) {
                break;
            }
            state = ALIGN_RED;
            /* fall through */
        case ALIGN_RED:
        case ALIGN_DIVIDER: {
            const float target_x = repeat_divider_x_px;
            if (state == ALIGN_RED) {
                if (App_Test_Align_X_With_Heading(RESCUE_OBJECT_RED_SAFE_ZONE, target_x) == 0U) {
                    break;
                }
                state = ALIGN_DIVIDER;
            }
            if (App_Test_Align_X_With_Tolerance(RESCUE_OBJECT_SAFE_ZONE_DIVIDER, target_x,
                                               SAFE_DIVIDER_X_TOL_PX) == 0U) {
                break;
            }
            repeat_align_done = 1U;
            Set_Angle_Target(start_yaw_deg + 180.0f);
            state = TURN_TO_OPPOSITE;
            break;
        }
        case TURN_TO_OPPOSITE:
            if (App_Angle_Pro() == 1U) {
                state = WAIT_REPEAT;
            }
            break;
        case WAIT_REPEAT:
            if (repeat_align_done == 0U) {
                Set_Angle_Target(start_yaw_deg + SAFE_LEFT_OFFSET_DEG);
                state = TURN_TO_SIDE;
            }
            break;
    }
}

volatile int32_t green_align_target_y_px = (int32_t)Y_CENTER;

/**
 * @brief 原地对准区外绿块，再按 Ozone 设定的目标 Y 调节车距。
 * @note 主循环更新视觉后调用。目标 Y 的单位为 px，可用范围为 0 到图像高度减 1。
 *       设定越界或没有可用绿块时停车并清除视觉 PID 历史。重见或上次到位后先对准 X。
 */
void App_Green_Align_Test_Pro(void) {
    static FindState state = FIND_ROTATE_SEARCH;
    const int32_t target_y_px = green_align_target_y_px;
    RescueScene scene;
    const RescueObject *selected = NULL;

    if (Rescue_Usart2_GetScene(&scene) != 0U && target_y_px >= 0 && target_y_px < scene.image_height) {
        float best_error = 0.0f;
        for (uint8_t i = 0U; i < scene.object_count; ++i) {
            const RescueObject *block = &scene.objects[i];
            if (block->type != RESCUE_OBJECT_SUPPLY || App_BlockCrowd_Is_In_Safe_Zone(&scene, block) != 0U) {
                continue;
            }

            const float error = fabsf(X_CENTER - block->cx);
            if (selected == NULL || error < best_error) {
                selected = block;
                best_error = error;
            }
        }
    }

    if (selected == NULL) {
        App_Speed_Set(0.0f, 0.0f);
        App_LinePID_Reset();
        state = FIND_ROTATE_SEARCH;
        return;
    }

    const AppVisionObject green = {
        .type = selected->type,
        .cx = selected->cx,
        .cy = selected->cy,
        .width = selected->width,
        .height = selected->height,
    };
    if (App_Find_Target_XY_Pro(&state, &green, X_CENTER, (float)target_y_px, ERR_MAX_X, ERR_MAX_Y,
                               APPROACH_DEFAULT_Y_KP, BLOCK_APPROACH_MAX_SPEED_CM_S) == 1U) {
        state = FIND_ROTATE_SEARCH;
    }
}

volatile GreenSelectTestState green_select_test_state;
volatile uint8_t green_select_test_count;
volatile AppVisionObject green_select_test_target;
volatile AppTransferDestination green_select_test_destination;

typedef enum {
    GREEN_CAPTURE_FORMAL,
    GREEN_CAPTURE_TEST_FOLLOWUP,
    GREEN_CAPTURE_FORMAL_FOLLOWUP,
} GreenCaptureMode;

static uint32_t green_select_start_ms;
static uint16_t green_select_last_frame_id;
static uint32_t green_select_last_capture_ms;
static uint8_t green_select_has_last_frame;
static AppBlockTrack green_select_track;
static uint32_t green_select_phase_start_ms;
static FindState green_select_find_state;
static uint32_t green_select_impact_forward_ms; // 正视判定当帧算出的直行时长，跨落框等待保留。

static enum {
    OBSERVE_ALIGN_X,
    OBSERVE_ADJUST_Y,
    OBSERVE_WAIT_FRAME,
} green_observe_phase;
static uint16_t green_observe_stopped_frame_id;
static uint32_t green_observe_stopped_capture_ms;

/**
 * @brief 判断捕捉模式是否使用后续批次的多类别筛选、跟踪和复检规则。
 * @param mode 当前正式任务或筛选测试的捕捉模式。
 * @return 正式或测试的后续批次返回 1，首趟返回 0。
 */
static uint8_t App_Green_Capture_Is_Followup(GreenCaptureMode mode) {
    return mode == GREEN_CAPTURE_FORMAL_FOLLOWUP || mode == GREEN_CAPTURE_TEST_FOLLOWUP;
}

/**
 * @brief 清空本轮目标、帧记录和靠近阶段。
 */
static void App_Green_Select_Clear_Target(void) {
    green_select_test_count = 0U;
    green_select_test_target = (AppVisionObject){0};
    App_BlockTrack_Init(&green_select_track);
    green_select_has_last_frame = 0U;
    green_select_find_state = FIND_ROTATE_SEARCH;
    green_observe_phase = OBSERVE_ALIGN_X;
}

/**
 * @brief 清除旧目标和帧记录，复位视觉 PID，再下发左 +20、右 -20 cm/s 的原地搜索轮速。
 */
static void App_Green_Select_Start_Search(void) {
    App_Green_Select_Clear_Target();
    App_Speed_Set(0.0f, 0.0f);
    App_LinePID_Reset();
    green_select_start_ms = HAL_GetTick();
    green_select_test_state = GREEN_SELECT_TEST_SEARCH;
    App_Find_Target_X_Pro(NULL, X_CENTER, ERR_MAX_X);
}

/**
 * @brief 正式首趟优先选区外不拥挤绿块，其次按全部区外绿块选取。
 * @param scene 本轮收到的完整正视帧，检测框中心坐标单位为 px。
 * @return 选中条目只在本轮帧内有效，无候选返回 NULL。
 * @note 两组都取 cy 最大者，同 cy 取帧内靠前者。表外绿块只参加后备排序。
 */
static const RescueObject *App_Green_Select_Choose(const RescueScene *scene) {
    const RescueObject *selected = NULL;
    const RescueObject *clear = NULL;
    uint8_t green_count = 0U;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if (block->type != RESCUE_OBJECT_SUPPLY || App_BlockCrowd_Is_In_Safe_Zone(scene, block) != 0U) {
            continue;
        }

        ++green_count;
        if (selected == NULL || block->cy > selected->cy) {
            selected = block;
        }
        if ((clear == NULL || block->cy > clear->cy) &&
            App_BlockCrowd_Check_Center_Neighbors(scene, block) == APP_BLOCK_CROWD_CLEAR) {
            clear = block;
        }
    }

    green_select_test_count = green_count;
    return clear != NULL ? clear : selected;
}

/**
 * @brief 判断正式后续和筛选测试在观察位发现的邻块组合是否需要打乱。
 * @param scene 观察位当前完整正视帧。
 * @param selected 指向同帧的锁定物块，检测框坐标及宽高单位为 px。
 * @param thresholds 按目标实际 cy 查出的中心 X、Y 差上限，单位 px，含边界。
 * @return 拥挤组合需要打乱时返回 1，独立目标或可拼抓组合返回 0。
 */
static uint8_t App_Green_Select_Should_Impact(const RescueScene *scene, const RescueObject *selected,
                                             const AppBlockCrowdCenterThresholds *thresholds) {
    uint8_t supply_neighbor_count = 0U;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if (block == selected || block->type < RESCUE_OBJECT_SUPPLY || block->type > RESCUE_OBJECT_DANGER) {
            continue;
        }
        if (App_BlockCrowd_Is_In_Safe_Zone(scene, block) != 0U) {
            continue;
        }
        if (App_BlockCrowd_Is_Center_Pair_Crowded(selected, block, thresholds) == 0U) {
            continue;
        }
        if (selected->type > RESCUE_OBJECT_CORE_SUPPLY || block->type > RESCUE_OBJECT_CORE_SUPPLY) {
            return 1U;
        }
        ++supply_neighbor_count;
        if (supply_neighbor_count > 2U) {
            return 1U;
        }
    }
    return 0U;
}

/**
 * @brief 前框已落下时启动现有打乱动作，从下一轮开始推进打乱状态。
 */
static void App_Green_Select_Start_Impact(void) {
    App_BlockCrowd_Impact_Init_With_Forward_Time(green_select_impact_forward_ms);
    green_select_test_state = GREEN_SELECT_TEST_IMPACT;
}

/**
 * @brief 按正视判定结果启动打乱或捕捉，并在需要时等待前框舵机。
 * @param should_impact 为 1 时打乱，为 0 时进入捕捉。
 * @param target_cy 判定当帧的实际目标中心 Y，单位 px，用于计算本轮打乱的直行时长。
 */
static void App_Green_Select_Finish_Observation(uint8_t should_impact, uint16_t target_cy) {
    if (should_impact != 0U) {
        green_select_impact_forward_ms = App_BlockCrowd_Impact_Forward_Time_Ms(target_cy);
        if (servo_1.Angle == SERVO1_FALL) {
            App_Green_Select_Start_Impact();
        } else {
            App_Servo_SetAngle(&servo_1, SERVO1_FALL);
            green_select_phase_start_ms = HAL_GetTick();
            green_select_test_state = GREEN_SELECT_TEST_WAIT_FRAME_DOWN;
        }
    } else if (servo_1.Angle == SERVO1_UP) {
        green_select_test_state = GREEN_SELECT_TEST_CAPTURE_APPROACH;
    } else {
        App_Servo_SetAngle(&servo_1, SERVO1_UP);
        green_select_phase_start_ms = HAL_GetTick();
        green_select_test_state = GREEN_SELECT_TEST_WAIT_FRAME_UP;
    }
}

/**
 * @brief 正式首趟对准锁定的绿块，停车后用下一张匹配帧查表复判拥挤。
 * @param scene 本轮有效完整正视帧，用于记录帧身份和查表复判。
 * @param selected 现有跟踪流程关联到的同帧区外目标。
 * @param target 同一目标的视觉控制坐标，单位 px。
 * @note Y 在标定范围外时才前后调距。失去目标时由调用方处理停车等待或重搜。
 */
static void App_Green_Select_Observe_Pro(const RescueScene *scene, const RescueObject *selected,
                                        const AppVisionObject *target) {
    const uint16_t cy = target->cy;
    const uint8_t calibrated = cy >= BLOCK_CROWD_MIN_CY_PX && cy <= BLOCK_CROWD_MAX_CY_PX;

    if (green_observe_phase == OBSERVE_WAIT_FRAME) {
        if (scene->frame_id == green_observe_stopped_frame_id &&
            scene->capture_ms == green_observe_stopped_capture_ms) {
            return;
        }
        if (calibrated != 0U && fabsf(X_CENTER - target->cx) <= ERR_MAX_X) {
            const uint8_t should_impact =
                App_BlockCrowd_Check_Center_Neighbors(scene, selected) == APP_BLOCK_CROWD_PRESENT;
            green_select_find_state = FIND_APPROACH;
            App_Green_Select_Finish_Observation(should_impact, cy);
            return;
        }
        green_observe_phase = OBSERVE_ALIGN_X;
    }

    if (green_observe_phase == OBSERVE_ADJUST_Y) {
        if (calibrated == 0U) {
            const float target_y = cy < BLOCK_CROWD_MIN_CY_PX
                ? BLOCK_CROWD_MIN_CY_PX + ERR_MAX_Y : BLOCK_CROWD_MAX_CY_PX - ERR_MAX_Y;
            App_Approach_WithTarget_Pro(target->cx, cy, X_CENTER, target_y, ERR_MAX_X, ERR_MAX_Y,
                                       APPROACH_DEFAULT_Y_KP, BLOCK_APPROACH_MAX_SPEED_CM_S);
            return;
        }
        App_Speed_Set(0.0f, 0.0f);
        green_observe_phase = OBSERVE_ALIGN_X;
    }

    if (App_Find_Target_X_Pro(target, X_CENTER, ERR_MAX_X) == 0U) {
        return;
    }
    if (calibrated == 0U) {
        green_observe_phase = OBSERVE_ADJUST_Y;
        return;
    }

    green_observe_stopped_frame_id = scene->frame_id;
    green_observe_stopped_capture_ms = scene->capture_ms;
    green_observe_phase = OBSERVE_WAIT_FRAME;
}

/**
 * @brief 处理搜索帧或靠近帧，并在目标到位时启动打乱或捕捉。
 * @param mode 本轮捕捉模式，决定初选目标类别和观察位允许的组合。
 * @param front_view_id 本趟已使用的正视编号，搜索和跟踪均只读取该编号的画面。
 * @note 搜索只用本轮启动后的完整新正视帧。短时漏检停车保留目标，判丢后落框再重搜。
 */
static void App_Green_Select_Move_Pro(GreenCaptureMode mode, uint16_t front_view_id) {
    RescueScene scene;
    const uint32_t now_ms = HAL_GetTick();
    const uint8_t followup = App_Green_Capture_Is_Followup(mode);
    const RescueScene *track_scene = NULL;
    if (Rescue_Usart2_GetScene(&scene) != 0U && scene.view_id == front_view_id &&
        (scene.flags & RESCUE_SCENE_TRUNCATED) == 0U &&
        now_ms - scene.received_ms < now_ms - green_select_start_ms) {
        track_scene = &scene;
    }

    if (green_select_test_state == GREEN_SELECT_TEST_SEARCH) {
        if (track_scene == NULL || (followup != 0U && now_ms - scene.received_ms >= BLOCK_TRACK_HOLD_MS) ||
            (green_select_has_last_frame != 0U &&
             green_select_last_frame_id == scene.frame_id && green_select_last_capture_ms == scene.capture_ms)) {
            App_Speed_Pro();
            return;
        }

        green_select_has_last_frame = 1U;
        green_select_last_frame_id = scene.frame_id;
        green_select_last_capture_ms = scene.capture_ms;
        const RescueObject *initial_target;
        if (followup != 0U) {
            initial_target = App_BlockCrowd_Select_Target(&scene, GREEN_SELECT_GREEN_SCORE, GREEN_SELECT_INJURED_SCORE);
        } else {
            initial_target = App_Green_Select_Choose(&scene);
        }
        if (initial_target == NULL) {
            App_Speed_Pro();
            return;
        }

        App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(&green_select_track, &scene, initial_target,
                                                     GREEN_SELECT_TRACK_X_TOL_PX, GREEN_SELECT_TRACK_Y_TOL_PX);
        App_Speed_Set(0.0f, 0.0f);
        green_select_test_state = GREEN_SELECT_TEST_OBSERVE;
    }

    const RescueObject *selected;
    const AppBlockTrackResult result = App_BlockTrack_Pro(&green_select_track, track_scene, now_ms, &selected);
    if (result == BLOCK_TRACK_HOLD) {
        App_Speed_Set(0.0f, 0.0f);
        return;
    }
    if (result == BLOCK_TRACK_LOST) {
        if (servo_1.Angle != SERVO1_FALL) {
            App_Speed_Set(0.0f, 0.0f);
            App_Servo_SetAngle(&servo_1, SERVO1_FALL);
            green_select_phase_start_ms = HAL_GetTick();
            green_select_test_state = GREEN_SELECT_TEST_WAIT_FRAME_DOWN_TO_SEARCH;
        } else {
            App_Green_Select_Start_Search();
        }
        return;
    }

    const AppVisionObject target = {
        .type = selected->type,
        .cx = selected->cx,
        .cy = selected->cy,
        .width = selected->width,
        .height = selected->height,
    };
    green_select_test_target = target;
    const uint8_t observing = green_select_test_state == GREEN_SELECT_TEST_OBSERVE;
    if (observing != 0U && followup == 0U) {
        App_Green_Select_Observe_Pro(&scene, selected, &target);
        return;
    }

    const float target_y = observing != 0U ? JUDGE_CROWD_Y : Y_CENTER;
    const uint8_t aligned = App_Find_Target_XY_Pro(&green_select_find_state, &target, X_CENTER, target_y,
                                                  ERR_MAX_X, ERR_MAX_Y, APPROACH_DEFAULT_Y_KP,
                                                  BLOCK_APPROACH_MAX_SPEED_CM_S);
    if (aligned == 0U) {
        return;
    }
    if (observing != 0U) {
        AppBlockCrowdCenterThresholds thresholds;
        if (App_BlockCrowd_Get_Center_Thresholds(target.cy, &thresholds) == 0U) {
            return;
        }
        const uint8_t should_impact = App_Green_Select_Should_Impact(&scene, selected, &thresholds);
        App_Green_Select_Finish_Observation(should_impact, target.cy);
        return;
    }

    App_Servo_SetAngle(&servo_1, SERVO1_FALL);
    green_select_phase_start_ms = HAL_GetTick();
    green_select_test_state = GREEN_SELECT_TEST_WAIT_CAPTURE_FRAME_DOWN;
}

/**
 * @brief 初始化独立筛选测试，清空结果并停车等待 KEY2 按下。
 * @note 在底层硬件和 PWM 初始化后调用，下发测试的落框角。
 */
void App_Green_Select_Test_Init(void) {
    App_Green_Select_Clear_Target();
    App_Speed_Set(0.0f, 0.0f);
    App_Servo_SetAngle(&servo_1, SERVO1_FALL);
    green_select_test_destination = APP_TRANSFER_NO_DESTINATION;
    green_select_test_state = GREEN_SELECT_TEST_WAIT_KEY;
}

/**
 * @brief 开始一趟正式捕捉，清空目标并立即下发原地搜索轮速。
 * @note 正式任务在起步完成或放置后退完成时调用，前框沿用进入搜索前的姿态。
 */
void App_Green_Capture_Start(void) {
    App_Green_Select_Start_Search();
}

/**
 * @brief 在主循环视觉更新后推进捕捉、复检及失败恢复。
 * @param mode 当前捕捉模式，决定复检的载荷判定及复检通过后的流程。
 * @param front_view_id 本趟正视编号，用于搜索、跟踪和低头复检。
 * @param front_ready_ms 正式任务可传非空指针，在成功终态输出镜头回正稳定时刻，单位 ms。
 * @param transfer_destination 正式后续传非空指针，复检通过后输出红区去向。
 * @return 本轮完成后的捕捉阶段。测试通过后进入模拟放置，正式任务通过后等待镜头回正。
 */
static GreenSelectTestState App_Green_Capture_Run_Pro(GreenCaptureMode mode, uint16_t front_view_id,
                                                    uint32_t *front_ready_ms,
                                                    AppTransferDestination *transfer_destination) {
    switch (green_select_test_state) {
        case GREEN_SELECT_TEST_SEARCH:
        case GREEN_SELECT_TEST_OBSERVE:
        case GREEN_SELECT_TEST_CAPTURE_APPROACH:
            App_Green_Select_Move_Pro(mode, front_view_id);
            break;
        case GREEN_SELECT_TEST_WAIT_FRAME_UP:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SERVO_SETTLE_MS) {
                green_select_test_state = GREEN_SELECT_TEST_CAPTURE_APPROACH;
                App_Green_Select_Move_Pro(mode, front_view_id);
            }
            break;
        case GREEN_SELECT_TEST_WAIT_FRAME_DOWN:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SERVO_SETTLE_MS) {
                App_Green_Select_Start_Impact();
            }
            break;
        case GREEN_SELECT_TEST_WAIT_FRAME_DOWN_TO_SEARCH:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SERVO_SETTLE_MS) {
                App_Green_Select_Start_Search();
            }
            break;
        case GREEN_SELECT_TEST_IMPACT:
            if (App_BlockCrowd_Impact_Pro() != 0U) {
                App_Green_Select_Start_Search();
            }
            break;
        case GREEN_SELECT_TEST_WAIT_CAPTURE_FRAME_DOWN:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SERVO_SETTLE_MS) {
                App_Speed_Set(-GREEN_SELECT_RECHECK_REVERSE_SPEED_CM_S, -GREEN_SELECT_RECHECK_REVERSE_SPEED_CM_S);
                green_select_phase_start_ms = HAL_GetTick();
                green_select_test_state = GREEN_SELECT_TEST_RECHECK_REVERSE;
                App_Speed_Pro();
            }
            break;
        case GREEN_SELECT_TEST_RECHECK_REVERSE:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_RECHECK_REVERSE_MS) {
                App_Speed_Set(0.0f, 0.0f);
                green_select_test_state = GREEN_SELECT_TEST_CHECK_AFTER_REVERSE;
            } else {
                App_Speed_Pro();
            }
            break;
        case GREEN_SELECT_TEST_CHECK_AFTER_REVERSE: {
            AppTransferDestination destination = APP_TRANSFER_SUPPLIES;
            const FirstCheckResult result = App_Green_Capture_Is_Followup(mode) != 0U
                ? App_Check_Followup_Pro(front_view_id, &destination)
                : App_Check_First_Pro(front_view_id);
            if (result == FIRST_CHECK_PENDING) {
                break;
            }

            App_Servo_SetAngle(&servo_2, SERVO2_FIND);
            if (result != FIRST_CHECK_PASSED) {
                App_ReCheck_React_Init(result == FIRST_CHECK_FAILED_MULTI_ITEM);
                green_select_test_state = GREEN_SELECT_TEST_WAIT_RESTART;
            } else {
                green_select_phase_start_ms = HAL_GetTick();
                if (mode == GREEN_CAPTURE_FORMAL || mode == GREEN_CAPTURE_FORMAL_FOLLOWUP) {
                    if (transfer_destination != NULL) {
                        *transfer_destination = destination;
                    }
                    green_select_test_state = GREEN_SELECT_TEST_WAIT_FRONT;
                } else {
                    green_select_test_destination = destination;
                    green_select_test_state = GREEN_SELECT_TEST_SIMULATE_PLACE;
                }
            }
            break;
        }
        case GREEN_SELECT_TEST_WAIT_RESTART:
            if (App_ReCheck_React() != 0U) {
                App_Green_Select_Start_Search();
            }
            break;
        case GREEN_SELECT_TEST_WAIT_FRONT:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SERVO_SETTLE_MS) {
                green_select_test_state = GREEN_SELECT_TEST_PASSED;
            }
            break;
        case GREEN_SELECT_TEST_WAIT_KEY:
        case GREEN_SELECT_TEST_PASSED:
        case GREEN_SELECT_TEST_SIMULATE_PLACE:
            break;
    }

    if (green_select_test_state == GREEN_SELECT_TEST_PASSED && front_ready_ms != NULL) {
        *front_ready_ms = green_select_phase_start_ms + GREEN_SELECT_SERVO_SETTLE_MS;
    }
    return green_select_test_state;
}

/**
 * @brief 在视觉更新后推进正式首趟的单绿捕捉流程。
 * @param front_ready_ms 传入非空指针时，输出成功后镜头回正稳定时刻，单位 ms。
 * @return 当前捕捉阶段，复检通过并等满回正时间后返回 GREEN_SELECT_TEST_PASSED。
 */
GreenSelectTestState App_Green_Capture_Pro(uint32_t *front_ready_ms) {
    return App_Green_Capture_Run_Pro(GREEN_CAPTURE_FORMAL, GREEN_CAPTURE_FRONT_VIEW_ID, front_ready_ms, NULL);
}

/**
 * @brief 在视觉更新后推进正式后续批次的寻块、捕捉和后退后的复检。
 * @param front_view_id 放置时已握手的正视编号，后续搜索、跟踪和复检沿用该编号。
 * @param front_ready_ms 输出复检通过后镜头回正稳定时刻，单位 ms。
 * @param destination 复检通过后输出红方物资区或伤员区去向。
 * @return 当前捕捉阶段，复检通过并等满回正时间后返回 GREEN_SELECT_TEST_PASSED。
 */
GreenSelectTestState App_Followup_Capture_Pro(uint16_t front_view_id, uint32_t *front_ready_ms,
                                            AppTransferDestination *destination) {
    return App_Green_Capture_Run_Pro(GREEN_CAPTURE_FORMAL_FOLLOWUP, front_view_id, front_ready_ms, destination);
}

/**
 * @brief 按下 KEY2 后复用正式后续的筛选、捕捉和复检，模拟放置后自动重搜。
 * @note 主循环更新视觉后调用。搜索、捕捉、复检和模拟放置期间消费按键事件。
 */
void App_Green_Select_Test_Pro(void) {
    const uint8_t pressed = App_Button_TakeKey2Press();
    key2_flag = 0;

    if (green_select_test_state == GREEN_SELECT_TEST_WAIT_KEY) {
        if (pressed != 0U) {
            App_Green_Select_Start_Search();
        }
        return;
    }

    if (green_select_test_state == GREEN_SELECT_TEST_SIMULATE_PLACE) {
        if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SIMULATE_PLACE_MS) {
            green_select_test_destination = APP_TRANSFER_NO_DESTINATION;
            App_Green_Select_Start_Search();
        }
        return;
    }

    (void)App_Green_Capture_Run_Pro(GREEN_CAPTURE_TEST_FOLLOWUP, GREEN_CAPTURE_FRONT_VIEW_ID, NULL, NULL);
}

SafeAlignTestStatus App_Get_Safe_Align_Test_Status(void) {
    return safe_align_test_status;
}

static void App_Update_Safe_Align_Test_Status(const AppVisionObject *zone, uint8_t aligned) {
    if (aligned == 1U) {
        safe_align_test_status = SAFE_ALIGN_TEST_ALIGNED;
    } else {
        safe_align_test_status = zone == NULL ? SAFE_ALIGN_TEST_SEARCHING : SAFE_ALIGN_TEST_ALIGNING;
    }
}

uint8_t App_Align_Safe_X_Pro(void) {
    const AppVisionObject *zone = App_Select_Find_Target(&app_vision, SAFE_ALIGN_TARGET_TYPE, FIND_SAFE_X);
    const uint8_t aligned = App_Find_Target_X_Pro(zone, FIND_SAFE_X, FIND_SAFE_ERR_MAX_X);
    App_Update_Safe_Align_Test_Status(zone, aligned);
    return aligned;
}

/**
 * @brief 搜索并正视对准红区，使用调用方提供的 Y 比例系数。
 * @param y_kp 本轮 Y 比例系数，单位 (cm/s)/px。
 * @return X、Y 同时到位且停车时返回 1，搜索、对准或靠近时返回 0。
 * @note 由当前测试模式逐轮调用，同时更新 OLED 对准状态。
 */
static uint8_t App_Align_Safe_XY_With_Y_Gain_Pro(float y_kp) {
    static FindState state = FIND_ROTATE_SEARCH;
    const AppVisionObject *zone = App_Select_Find_Target(&app_vision, SAFE_ALIGN_TARGET_TYPE, FIND_SAFE_X);
    const uint8_t aligned = App_Find_Target_XY_Pro(&state, zone, FIND_SAFE_X, FIND_SAFE_Y,
                                                  FIND_SAFE_ERR_MAX_X, FIND_SAFE_ERR_MIN_Y,
                                                  y_kp, SAFE_LEGACY_APPROACH_MAX_SPEED_CM_S);
    if (aligned == 1U) {
        state = FIND_ROTATE_SEARCH;
    }
    App_Update_Safe_Align_Test_Status(zone, aligned);
    return aligned;
}

uint8_t App_Align_Safe_XY_Pro(void) {
    return App_Align_Safe_XY_With_Y_Gain_Pro(APPROACH_DEFAULT_Y_KP);
}

/**
 * @brief 在重复测试中正视粗对准安全区，允许蓝区时优先选择蓝区。
 * @param allow_blue 非零时允许对准蓝区，红蓝同帧时可从红区切到蓝区，蓝区 Y 目标为 150 px。
 * @return 0 表示仍在搜索或对准，5 或 6 表示对应颜色的 X、Y 已到位并停车。
 * @note 每轮调用，并更新测试状态供 OLED 读取。
 */
static uint8_t App_Repeat_Turn_Test_Approach_Pro(uint8_t allow_blue) {
    static FindState state = FIND_ROTATE_SEARCH;
    static uint8_t locked_type;

    const uint8_t searching = state == FIND_ROTATE_SEARCH;
    uint8_t target_type = searching ? SAFE_ALIGN_TARGET_TYPE : locked_type;
    const AppVisionObject *zone = App_Select_Find_Target(&app_vision, target_type, FIND_SAFE_X);
    if (allow_blue != 0U && target_type == SAFE_ALIGN_TARGET_TYPE && (searching || zone != NULL)) {
        const AppVisionObject *blue_zone = App_Select_Find_Target(&app_vision, RESCUE_OBJECT_BLUE_SAFE_ZONE, FIND_SAFE_X);
        if (blue_zone != NULL) {
            if (!searching) {
                App_Speed_Set(0.0f, 0.0f);
                App_LinePID_Reset();
                state = FIND_ROTATE_SEARCH;
            }
            target_type = RESCUE_OBJECT_BLUE_SAFE_ZONE;
            zone = blue_zone;
        }
    }
    locked_type = zone != NULL ? target_type : 0U;

    const float target_y = target_type == RESCUE_OBJECT_BLUE_SAFE_ZONE
        ? REPEAT_SAFE_BLUE_TARGET_Y_PX : FIND_SAFE_Y;
    const uint8_t aligned = App_Find_Target_XY_Pro(&state, zone, FIND_SAFE_X, target_y,
                                                  FIND_SAFE_ERR_MAX_X, FIND_SAFE_ERR_MIN_Y,
                                                  SAFE_APPROACH_Y_KP, SAFE_APPROACH_MAX_SPEED_CM_S);
    if (aligned == 1U) {
        state = FIND_ROTATE_SEARCH;
        locked_type = 0U;
    }
    App_Update_Safe_Align_Test_Status(zone, aligned);
    return aligned == 1U ? target_type : 0U;
}

/*
 * 读取编号匹配且在首次成功发送视角上下文之后接收到的侧视画面。
 * view_sent_ms 使用 STM32 毫秒计数，无符号年龄差可跨回绕。返回 1 时 scene 内的画面可用于侧视。
 */
static uint8_t App_Get_Safe_Side_Scene(RescueScene *scene, uint32_t view_sent_ms) {
    const uint32_t now_ms = HAL_GetTick(); // 用同一个本地时刻比较场景和发送时间的年龄。
    return Rescue_Usart2_GetScene(scene) != 0U && scene->view_id == SAFE_SIDE_VIEW_ID &&
           now_ms - scene->received_ms < now_ms - view_sent_ms;
}

/**
 * @brief 选择右视目标并执行一次航向保持对准，目标丢失时停车。
 * @param scene 本轮有效的右视场景。
 * @param target_type 视觉协议中的目标类别。
 * @param target_x 当前放置区的目标中心 X，单位 px。
 * @param tolerance_px X 的双向到位容差，单位 px，包含边界。
 * @return 0 表示仍在对准或停车等待目标，1 表示到位并已停车。
 */
static uint8_t App_Align_Safe_Side_Zone_Pro(const RescueScene *scene, uint8_t target_type,
                                          float target_x, float tolerance_px) {
    const RescueObject *zone = App_Select_Safe_Zone(scene, target_type, target_x);
    if (zone == NULL) {
        App_Speed_Set(0.0f, 0.0f);
        return 0U;
    }
    return App_Align_Safe_Side_X_Pro(zone->cx, target_x, tolerance_px);
}

/**
 * @brief 每轮推进安全区搜索、粗靠近、转向以及右视红区和黑线对准。
 * @param start_yaw_deg KEY2 按下时采样的起始航向，单位度。
 * @param target_type 红色安全区整体在视觉协议中的类别。
 * @param front_view_id 抓块时记录的视角编号。
 * @param front_ready_ms 相机回正稳定时刻，单位 ms。首次找区另要求画面在车身转向到位后接收。
 * @param side_target_x 右视红区和分割线共用的放置区目标 X，单位 px。
 * @param side_servo_deg 右视偏航舵机设定角，范围 0～180°。
 * @param side_settle_ms 右视舵机稳定等待时间，单位 ms。
 * @return 0 表示仍在处理，1 表示已对准停车且已复位对准阶段。
 */
uint8_t App_Align_Safe_Pro(float start_yaw_deg, uint8_t target_type, uint16_t front_view_id,
                           uint32_t front_ready_ms, float side_target_x, float side_servo_deg,
                           uint32_t side_settle_ms) {
    static SafeAlignState state = SAFE_ALIGN_START_FRONT;
    static uint32_t front_frame_ready_ms; // 转向到位时刻，等稳后用作正视画面接收时间下限。
    static uint32_t side_servo_start_ms; // 下发右侧视舵机角度时的本地毫秒计数。
    static uint32_t side_view_sent_ms; // 首次成功下发右侧视角编号时的本地毫秒计数。
    static uint8_t side_view_sent; // 侧视上下文是否曾成功发出，防止误用发送前的画面。

    switch (state) {
        case SAFE_ALIGN_START_FRONT: {
            float yaw_deg;
            if (IMU_GetFreshYaw(&yaw_deg, APP_KEY2_YAW_MAX_AGE_MS) == 0U) {
                App_Speed_Set(0.0f, 0.0f);
                break;
            }
            const float search_yaw_deg = start_yaw_deg + 180.0f;
            App_Safe_Front_Search_Init(search_yaw_deg);
            Set_Angle_Target(search_yaw_deg);
            state = SAFE_ALIGN_TURN_FRONT;
            break;
        }

        case SAFE_ALIGN_TURN_FRONT: {
            float yaw_deg;
            if (IMU_GetFreshYaw(&yaw_deg, APP_KEY2_YAW_MAX_AGE_MS) == 0U) {
                App_Speed_Set(0.0f, 0.0f);
            } else if (App_Angle_Pro() == 1U) {
                front_frame_ready_ms = HAL_GetTick();
                state = SAFE_ALIGN_WAIT_FRONT;
            }
            break;
        }

        case SAFE_ALIGN_WAIT_FRONT: {
            const uint32_t now_ms = HAL_GetTick();
            if (now_ms - front_frame_ready_ms < SAFE_ALIGN_FRONT_SETTLE_MS) {
                break;
            }
            if (now_ms - front_ready_ms < now_ms - front_frame_ready_ms) {
                front_frame_ready_ms = front_ready_ms;
            }
            state = SAFE_ALIGN_FRONT;
            /* fall through */
        }

        case SAFE_ALIGN_FRONT:
            if (App_Safe_Front_Search_Pro(target_type, front_view_id, &front_frame_ready_ms,
                                          SAFE_APPROACH_Y_KP, SAFE_APPROACH_MAX_SPEED_CM_S) == 1U) {
                App_Servo_SetAngle(&servo_3, side_servo_deg);
                side_servo_start_ms = HAL_GetTick();
                side_view_sent = 0U;
                // 场地左侧是起始航向加 90° 的绝对目标。底层负责归一化和连续的转向误差。
                Set_Angle_Target(start_yaw_deg + SAFE_LEFT_OFFSET_DEG);
                state = SAFE_ALIGN_TURN_LEFT;
            }
            break;

        case SAFE_ALIGN_TURN_LEFT:
            if (App_Angle_Pro() == 1U) {
                state = SAFE_ALIGN_WAIT_SIDE_VIEW;
            }
            break;

        case SAFE_ALIGN_WAIT_SIDE_VIEW: {
            if (HAL_GetTick() - side_servo_start_ms < side_settle_ms) {
                break;
            }

            RescueScene scene; // 用来确认相机已开始回传新视角，目标筛选在横向阶段进行。
            if (side_view_sent != 0U && App_Get_Safe_Side_Scene(&scene, side_view_sent_ms) != 0U) {
                state = SAFE_ALIGN_LATERAL_RED;
                break;
            }

            // 机构稳定后发送视角，等待回传时按视觉时效间隔重发同一编号。
            PERIODIC_START(SAFE_SIDE_CONTEXT, RESCUE_VISION_TIMEOUT_MS)
                if (Rescue_Usart2_SendViewContext(SAFE_SIDE_VIEW_ID, SAFE_SIDE_VIEW_YAW) != 0U && side_view_sent == 0U) {
                    side_view_sent_ms = HAL_GetTick();
                    side_view_sent = 1U;
                }
            PERIODIC_END
            break;
        }
        case SAFE_ALIGN_LATERAL_RED:
        case SAFE_ALIGN_LATERAL_DIVIDER: {
            RescueScene scene; // 本轮符合侧视条件的最新场景。
            if (App_Get_Safe_Side_Scene(&scene, side_view_sent_ms) == 0U) {
                App_Speed_Set(0.0f, 0.0f);
                break;
            }

            if (state == SAFE_ALIGN_LATERAL_RED) {
                if (App_Align_Safe_Side_Zone_Pro(&scene, target_type, side_target_x, ALIGN_TEST_X_TOL_PX) == 0U) {
                    break;
                }
                state = SAFE_ALIGN_LATERAL_DIVIDER;
            }

            if (App_Align_Safe_Side_Zone_Pro(&scene, RESCUE_OBJECT_SAFE_ZONE_DIVIDER,
                                             side_target_x, SAFE_DIVIDER_X_TOL_PX) == 1U) {
                state = SAFE_ALIGN_START_FRONT;
                return 1U;
            }
            break;
        }
    }

    return 0U;
}
