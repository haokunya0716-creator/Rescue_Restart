//
// Created by gaoxu on 2026/11/22.
//

#include "App_Assist.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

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
#include "app_usart.h"
#include "task.h"

#define SAFE_LEFT_OFFSET_DEG 90.0f // 场地左侧航向相对起始航向的角度，逆时针为正，单位度。
#define SAFE_SEARCH_SPEED 20.0f // 正视未检出目标时原地搜索的单轮速度绝对值，单位 cm/s。
#define SAFE_FRONT_FRAME_MAX_AGE_MS 250U // 正视找区可用画面的接收年龄上限，单位 ms。
#define SAFE_APPROACH_Y_KP 1.0f // 正式任务和两个转向测试共用的安全区粗靠近 Y 比例系数，单位 (cm/s)/px。
#define SAFE_APPROACH_MAX_SPEED_CM_S 40.0f // 正式任务和两个转向测试共用的安全区粗靠近基础速度上限，单位 cm/s。
#define SAFE_LEGACY_APPROACH_MAX_SPEED_CM_S 25.0f // 独立正视 XY 测试的基础速度上限，单位 cm/s。
#define SAFE_DIVIDER_X_TOL_PX 12.0f // 右视黑线和红区整体的 X 到位容差，单位 px。

#define GREEN_SELECT_SERVO_SETTLE_MS 700U // 前框抬落及复检后镜头回正的稳定等待时间，单位 ms。
#define GREEN_SELECT_IMPACT_REVERSE_SPEED_CM_S 40.0f // 正视打散落框时的后退速度幅值，单位 cm/s。
#define GREEN_SELECT_IMPACT_REVERSE_MS 500U // 从下发落框指令开始计时的后退时长，单位 ms。
#define GREEN_SELECT_IMPACT_FORWARD_COMP_MS 400U // 后退后按 50 cm/s 补回约 20 cm 的直行时长，单位 ms。
#define GREEN_SELECT_ORANGE_POST_REVERSE_SETTLE_MS 200U // 橙块后退停车后，前框恢复到正常落框角的等待时间，单位 ms。
#define GREEN_SELECT_RECHECK_REVERSE_SPEED_CM_S 30.0f
#define GREEN_SELECT_RECHECK_REVERSE_MS 800U
#define GREEN_SELECT_SIMULATE_PLACE_MS 3000U
#define GREEN_TEST_NEAR_REVERSE_SPEED_CM_S (-15.0f)
#define GREEN_TEST_MAX_BLOCKING_SUPPLIES 3U
#define GREEN_OBSERVE_FRAME_COUNT 10U
#define GREEN_OBSERVE_REQUIRED_VOTES 5U
#define GREEN_OBSERVE_UPGRADE_VOTES 3U // 同一更优目标在一组观察帧内所需的票数。
#define GREEN_CAPTURE_FAILURE_LIMIT 2U // 同一物块捕捉失败达到此次数后排除。
#define GREEN_CAPTURE_FAILURE_RECORD_COUNT (2U * RESCUE_MAX_OBJECTS) // 当前可见记录及短时漏检记录。
#define GREEN_CAPTURE_TIMEOUT_START_Y_PX 300U // 最终捕捉开始计时的目标中心 Y，单位 px。
#define GREEN_CAPTURE_TIMEOUT_MS 1100U // 捕捉用时超过此值才超时，单位 ms。
#define GREEN_CAPTURE_TIMEOUT_REVERSE_SPEED_CM_S (-45.0f)
#define GREEN_CAPTURE_TIMEOUT_REVERSE_MS 600U
#define GREEN_CAPTURE_TIMEOUT_RECORD_COUNT (2U * RESCUE_MAX_OBJECTS) // 当前可见记录及短时漏检记录。

/* 安全区对准的子状态，任务函数在主循环中逐轮推进。 */
typedef enum {
    SAFE_ALIGN_FRONT,          // 推进共用正视找区和粗对准。
    SAFE_ALIGN_TURN_LEFT,      // 执行 IMU 角度闭环，转到场地左侧的绝对航向。
    SAFE_ALIGN_WAIT_SIDE_VIEW, // 车身停住，等待右视舵机稳定。
    SAFE_ALIGN_LATERAL         // 右视优先对准分割线，未确认时借助红区定位。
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
        float speed = ALIGN_TEST_X_KP * error_px;
        if (speed != 0.0f) {
            speed += copysignf(LINE_PID_SPEED_COMP_CM_S, speed);
        }
        App_Heading_Pro(fminf(60.0f, fmaxf(-60.0f, speed)));
        return 0U;
    PERIODIC_END
    App_Speed_Pro();
    return 0U;
}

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
    AppBlockTrack zone_track;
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
static SafeAlignState safe_align_state;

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
}

/**
 * @brief 推进本趟的正视搜索、原地对 X 和粗靠近。
 * @param target_type 安全区目标在视觉协议中的类别。
 * @param prefer_divider 非零时优先选择中间黑框，仅独立搜索测试启用。
 * @param front_view_id 本趟使用的正视视角编号。
 * @param front_ready_ms 正式任务接收正视场景的最早时间，单位 ms。独立测试传 NULL。
 * @param approach_y_kp 粗靠近的 Y 比例系数，单位 (cm/s)/px。
 * @param approach_max_speed 粗靠近的基础轮速上限，单位 cm/s。
 * @return 仍在搜索或粗对准返回 0，粗对准到位且已停车返回 1。
 */
static uint8_t App_Safe_Front_Search_Pro(uint8_t target_type, uint8_t prefer_divider, uint16_t front_view_id,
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
    const uint8_t aligning = search->state == SAFE_FRONT_ALIGN_X || search->state == SAFE_FRONT_APPROACH;
    const RescueObject *zone = NULL;
    if (scene_valid != 0U) {
        // 独立测试逐帧先试黑框，再试红区。正式任务只检查传入的安全区类别。
        const uint8_t types[] = {RESCUE_OBJECT_SAFE_ZONE_DIVIDER, target_type};
        for (uint8_t i = prefer_divider ? 0U : 1U; i < 2U && zone == NULL; ++i) {
            if (search->zone_track.locked != 0U && search->zone_track.target.type == types[i]) {
                (void)App_BlockTrack_Pro(&search->zone_track, &scene, now_ms, &zone);
            } else {
                zone = App_Select_Safe_Zone(&scene, types[i], FIND_SAFE_X);
            }
            if (aligning == 0U && zone != NULL && zone->cy < TURN_TEST_MIN_DETECT_Y_PX) {
                zone = NULL;
            }
        }
    }

    if (zone == NULL) {
        search->red_confirm_count = 0U;
        if (aligning == 0U) {
            App_BlockTrack_Init(&search->zone_track);
        }
    } else if (aligning != 0U) {
        if (prefer_divider != 0U && zone->type != search->zone_track.target.type) {
            // 换框时继续当前阶段，新的到位窗口只统计切换后的检测。
            App_BlockTrack_Lock(&search->zone_track, &scene, zone);
            App_LinePID_Reset();
            search->approach_frame_count = 0U;
            search->approach_pass_count = 0U;
            search->approach_next_index = 0U;
        }
        search->last_red_received_ms = scene.received_ms;
    } else if ((search->state != SAFE_FRONT_LOST_DRIVE ||
                scene.received_ms - search->lost_drive_start_ms <= TURN_TEST_LOST_DRIVE_MS) &&
               (search->has_last_confirm_frame == 0U || scene.frame_id != search->last_confirm_frame_id ||
                scene.capture_ms != search->last_confirm_capture_ms)) {
        search->has_last_confirm_frame = 1U;
        search->last_confirm_frame_id = scene.frame_id;
        search->last_confirm_capture_ms = scene.capture_ms;
        App_BlockTrack_Lock(&search->zone_track, &scene, zone);
        ++search->red_confirm_count;
        if (search->red_confirm_count >= TURN_TEST_CONFIRM_FRAME_COUNT) {
            search->red_confirm_count = 0U;
            search->last_red_received_ms = scene.received_ms;
            App_Speed_Set(0.0f, 0.0f);
            App_LinePID_Reset();
            search->state = SAFE_FRONT_ALIGN_X;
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
            return 1U;
        }
    }

    if (aligning != 0U && zone == NULL) {
        if (now_ms - search->last_red_received_ms >= TURN_TEST_TARGET_LOST_MS) {
            App_BlockTrack_Init(&search->zone_track);
            App_LinePID_Reset();
            Set_Angle_Target(yaw_deg);
            search->lost_drive_start_ms = HAL_GetTick();
            search->state = SAFE_FRONT_LOST_DRIVE;
            App_Heading_Pro(TURN_TEST_LOST_DRIVE_SPEED_CM_S);
        } else {
            App_Speed_Set(0.0f, 0.0f);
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
            // 目标确认够帧已转入粗对准。画面不可用时留在本段，恢复后沿用扫描进度。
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
 * @brief 按 KEY2 启动独立测试，用按下时的航向搜索，正视粗对准优先黑框、其次红区。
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
    (void)App_Safe_Front_Search_Pro(SAFE_ALIGN_TARGET_TYPE, 1U, GREEN_CAPTURE_FRONT_VIEW_ID, NULL,
                                   SAFE_APPROACH_Y_KP, SAFE_APPROACH_MAX_SPEED_CM_S);
}

#define SAFE_SIDE_DIVIDER_ALIGN_FRAMES 5U // 横向对准每组最多统计的有效新帧数。
#define SAFE_SIDE_DIVIDER_ALIGN_PASS_FRAMES 2U // 组内达到此票数立即完成。

typedef struct {
    uint32_t ready_ms; // 车身转横且右视舵机稳定的时刻，单位 ms。
    float target_x;
    uint16_t last_frame_id;
    uint32_t last_capture_ms;
    uint8_t has_last_frame;
    uint8_t count;
    uint8_t votes;
} SafeSideAlign;

static uint8_t App_Get_Safe_Side_Scene(RescueScene *scene, uint16_t view_id, uint32_t side_ready_ms);

/**
 * @brief 每轮优先用右视分割线调节，未检出时用红区整体中心，切换时保留到位票。
 * @param side 本次右视对准的生效时刻、去重记录和分组票数。
 * @param view_id 本趟沿用的视觉编号。
 * @param zone_type 红色安全区整体的类别编号。
 * @param target_x 横向目标中心 X，单位 px。
 * @return 每组最多 5 张有效新画面，累计 2 帧到位即停车返回 1，否则返回 0。
 */
static uint8_t App_Align_Safe_Side_Pro(SafeSideAlign *side, uint16_t view_id, uint8_t zone_type, float target_x) {
    if (side->target_x != target_x) {
        side->target_x = target_x;
        side->count = 0U;
        side->votes = 0U;
    }

    RescueScene scene;
    if (App_Get_Safe_Side_Scene(&scene, view_id, side->ready_ms) == 0U ||
        (scene.flags & RESCUE_SCENE_TRUNCATED) != 0U) {
        App_Speed_Set(0.0f, 0.0f);
        return 0U;
    }

    const RescueObject *target = App_Select_Safe_Zone(&scene, RESCUE_OBJECT_SAFE_ZONE_DIVIDER, target_x);
    if (target == NULL) {
        target = App_Select_Safe_Zone(&scene, zone_type, target_x);
    }
    uint8_t aligned = 0U;
    if (target == NULL) {
        App_Speed_Set(0.0f, 0.0f);
    } else {
        aligned = App_Align_Safe_Side_X_Pro(target->cx, target_x, SAFE_DIVIDER_X_TOL_PX);
    }

    // 重复画面仍推进轮速控制，但跨组也不能重复计票。
    if (side->has_last_frame != 0U && scene.frame_id == side->last_frame_id &&
        scene.capture_ms == side->last_capture_ms) {
        return 0U;
    }
    side->has_last_frame = 1U;
    side->last_frame_id = scene.frame_id;
    side->last_capture_ms = scene.capture_ms;
    ++side->count;
    side->votes += aligned;
    if (side->votes >= SAFE_SIDE_DIVIDER_ALIGN_PASS_FRAMES) {
        return 1U;
    }
    if (side->count >= SAFE_SIDE_DIVIDER_ALIGN_FRAMES) {
        side->count = 0U;
        side->votes = 0U;
    }
    return 0U;
}

volatile uint8_t repeat_align_done = 0U; // 横向对准到位后置 1，停车后由 Ozone 写 0 开始下一轮。
volatile uint16_t repeat_divider_x_px = ALIGN_TEST_DIVIDER_CENTER_X_PX; // 重复测试右视红区和黑线共用的目标 X，单位 px。

static uint8_t App_Repeat_Turn_Test_Approach_Pro(void);

/**
 * @brief 推进 KEY2 两次单击启动的重复横向对准和转向测试。
 *
 * 在主循环更新视觉数据后调用。第一次单击保存按下时的航向，第二次启动搜索。
 * 停车观察时由 repeat_align_done 的值决定是否开始下一轮。
 */
void App_Key2_Repeat_Turn_Test_Pro(void) {
    static enum {
        WAIT_CAPTURE_YAW, WAIT_START, APPROACH_SAFE_ZONE, TURN_TO_SIDE,
        WAIT_SIDE_VIEW, ALIGN_SIDE,
        TURN_TO_OPPOSITE, WAIT_REPEAT
    } state = WAIT_CAPTURE_YAW;
    static float start_yaw_deg;

    static uint32_t side_servo_start_ms;
    static SafeSideAlign side;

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
            if (App_Repeat_Turn_Test_Approach_Pro() == 1U) {
                App_Servo_SetAngle(&servo_1, 20.0f);
                App_Servo_SetAngle(&servo_3, SAFE_SIDE_SERVO_DEG);
                side_servo_start_ms = HAL_GetTick();
                Set_Angle_Target(start_yaw_deg + SAFE_LEFT_OFFSET_DEG);
                state = TURN_TO_SIDE;
            }
            break;
        case TURN_TO_SIDE:
            if (App_Angle_Pro() != 1U) {
                break;
            }
            state = WAIT_SIDE_VIEW;
            /* fall through */
        case WAIT_SIDE_VIEW:
            App_Speed_Set(0.0f, 0.0f);
            if (HAL_GetTick() - side_servo_start_ms < SAFE_SIDE_SETTLE_MS) {
                break;
            }
            side = (SafeSideAlign){.ready_ms = HAL_GetTick()};
            state = ALIGN_SIDE;
            /* fall through */
        case ALIGN_SIDE: {
            if (App_Align_Safe_Side_Pro(&side, GREEN_CAPTURE_FRONT_VIEW_ID, RESCUE_OBJECT_RED_SAFE_ZONE,
                                        repeat_divider_x_px) == 0U) {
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
    static AppBlockTrack track;
    const int32_t target_y_px = green_align_target_y_px;
    RescueScene scene;
    const RescueScene *valid_scene = NULL;
    if (Rescue_Usart2_GetScene(&scene) != 0U && target_y_px >= 0 && target_y_px < scene.image_height) {
        App_BlockCrowd_Filter_Safe_Blocks(&scene);
        valid_scene = &scene;
    }
    const RescueObject *selected = App_BlockTrack_Align_Target(&track, valid_scene, RESCUE_OBJECT_SUPPLY, X_CENTER, 1U);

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
static uint8_t green_select_capture_orange; // 捕捉到位时记录的目标类别，供后退结束时使用。
static FindState green_select_find_state;
static uint32_t green_select_impact_forward_ms; // 正视判定当帧算出的直行时长，跨落框等待保留。

static enum {
    OBSERVE_ALIGN_X,
    OBSERVE_ADJUST_Y,
    OBSERVE_WAIT_FRAME,
    OBSERVE_ADJUST_NEAR_BLOCK,
} green_observe_phase;
static uint32_t green_observe_stopped_ms;
static uint16_t green_observe_stopped_frame_id;
static uint32_t green_observe_stopped_capture_ms;
typedef struct {
    AppBlockTrack track; // 最近一次在有效观察帧中关联到的候选。
    uint16_t last_vote_cy; // 最近一次得票时的中心 Y，单位 px。
    uint8_t votes;
} GreenUpgradeVote;
static struct {
    struct {
        uint16_t frame_id;
        uint32_t capture_ms;
    } frames[GREEN_OBSERVE_FRAME_COUNT];
    GreenUpgradeVote upgrades[GREEN_OBSERVE_FRAME_COUNT]; // 每张观察帧最多加入一个新候选。
    uint8_t frame_count;
    uint8_t upgrade_count;
    uint8_t crowded;
    uint8_t blocked;
    uint8_t clear;
    uint8_t crowded_should_impact;
    uint16_t crowded_target_cy;
    uint16_t blocked_target_cy;
    AppBlockTrack capture_block;
} green_observe_votes;
static AppBlockTrack green_test_skipped[RESCUE_MAX_OBJECTS];
static struct {
    RescueObject target;
    uint32_t missing_since_ms;
    uint8_t failures;
    uint8_t missing;
} green_failed_targets[GREEN_CAPTURE_FAILURE_RECORD_COUNT];
static uint8_t green_failure_slots[RESCUE_MAX_OBJECTS]; // 本帧物块到失败记录的映射。
static uint8_t green_capture_failure_slot = GREEN_CAPTURE_FAILURE_RECORD_COUNT;
static uint16_t green_failure_frame_id;
static uint32_t green_failure_capture_ms;
static uint32_t green_failure_excluded;
static uint8_t green_has_failure_frame;
static uint32_t green_failure_observe_ms; // 正视寻块及捕捉阶段累计的时间，单位 ms。
static uint32_t green_failure_last_ms;
static uint8_t green_failure_observing;
typedef struct {
    RescueObject target;
    uint32_t missing_since_ms; // 用正常寻块及捕捉累计时间计时，单位 ms。
    uint8_t missing;
} GreenCaptureTimeoutTarget;
static GreenCaptureTimeoutTarget green_timeout_targets[GREEN_CAPTURE_TIMEOUT_RECORD_COUNT];
static struct {
    uint32_t observe_ms;
    uint32_t last_ms;
    uint32_t capture_ms;
    uint32_t excluded;
    uint16_t frame_id;
    uint8_t observing;
    uint8_t has_frame;
} green_timeout_tracking;
static uint32_t green_capture_timeout_start_ms;
static uint8_t green_capture_timeout_active;
static AppBlockTrack green_test_near_block;
static uint8_t green_test_capture_blockers;
static uint8_t green_select_green_only; // 近端调距使橙块出表后，只搜绿块直到重新锁定。
static uint8_t green_observe_green_only; // 本次回退改抓绿块期间，观察换锁也只比较绿块。
static uint8_t green_select_upgrade_used; // 本轮捕捉已经因优先级换锁。
static float green_select_start_yaw_deg; // 独立测试启动按下 KEY2 时的绝对航向，单位度。
static uint8_t green_select_turn_started; // 独立测试本轮是否已下发转向安全区的目标航向。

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
    green_capture_timeout_active = 0U;
    green_select_capture_orange = 0U;
    green_capture_failure_slot = GREEN_CAPTURE_FAILURE_RECORD_COUNT;
    green_observe_phase = OBSERVE_ALIGN_X;
    memset(&green_observe_votes, 0, sizeof(green_observe_votes));
    App_BlockTrack_Init(&green_test_near_block);
    green_test_capture_blockers = 0U;
    green_observe_green_only = 0U;
}

/**
 * @brief 停车并清除锁定及旧帧记录，准备从下一张完整帧开始重选。
 */
static void App_Green_Select_Prepare_Search(void) {
    App_Green_Select_Clear_Target();
    App_Speed_Set(0.0f, 0.0f);
    App_LinePID_Reset();
    green_select_start_ms = HAL_GetTick();
    green_select_test_state = GREEN_SELECT_TEST_SEARCH;
}

/**
 * @brief 从当前时刻启动搜索，下发左 +20、右 -20 cm/s 的原地搜索轮速。
 */
static void App_Green_Select_Start_Search(void) {
    App_Green_Select_Prepare_Search();
    App_Find_Target_X_Pro(NULL, X_CENTER, ERR_MAX_X);
}

/**
 * @brief 开始新一轮搜索，清除跳过记录和优先级换锁标志。
 */
static void App_Green_Select_Start_Round(void) {
    memset(green_test_skipped, 0, sizeof(green_test_skipped));
    green_select_green_only = 0U;
    green_select_upgrade_used = 0U;
    green_has_failure_frame = 0U;
    green_failure_observing = 0U;
    App_Green_Select_Start_Search();
}

static uint8_t App_Green_Select_Orange_Clear(const RescueScene *scene, const RescueObject *block);

/**
 * @brief 后续初选优先选独立且通畅的橙块，后备候选按中心 cy 排序。
 * @param scene 搜索或停车观察期间收到的完整正视帧，中心坐标单位为 px。
 * @param skipped_objects 本帧匹配到的跳过位图，最低位对应首个条目。
 * @param green_only 非零时只选绿块，用于橙块近端调距出表后的回退。
 * @param clear_orange_only 非零时只允许独立且通畅的橙块，用于换锁计票。
 * @return 优先组内 cy 最大的条目，同 cy 取帧内靠前者，无候选返回 NULL。
 */
static const RescueObject *App_Green_Select_Followup_Choose(const RescueScene *scene, uint32_t skipped_objects,
                                                           uint8_t green_only, uint8_t clear_orange_only) {
    const RescueObject *best = NULL;
    const RescueObject *clear_orange = NULL;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        const uint8_t orange = block->type == RESCUE_OBJECT_CASUALTY;
        if ((skipped_objects & (1UL << i)) != 0U ||
            (block->type != RESCUE_OBJECT_SUPPLY && (orange == 0U || green_only != 0U)) ||
            App_BlockCrowd_Is_In_Safe_Zone(scene, block) != 0U) {
            continue;
        }
        if (orange != 0U && (clear_orange == NULL || block->cy > clear_orange->cy) &&
            App_Green_Select_Orange_Clear(scene, block) != 0U) {
            clear_orange = block;
        }
        if (best == NULL || block->cy > best->cy) {
            best = block;
        }
    }
    return clear_orange != NULL || clear_orange_only != 0U ? clear_orange : best;
}

/**
 * @brief 在正视寻块、观察和捕捉阶段更新失败记录，漏检累计满 500 ms 清除。
 * @param scene 已过滤区内物块的有效完整正视帧，无可用帧传 NULL。
 * @param now_ms 当前 STM32 Tick，单位 ms。
 * @return 本帧禁止再次捕捉的条目位图，第 0 位对应首个条目。
 */
static uint32_t App_Green_Select_Update_Failures(const RescueScene *scene, uint32_t now_ms) {
    if (green_failure_observing != 0U) {
        green_failure_observe_ms += now_ms - green_failure_last_ms;
    }
    green_failure_observing = 1U;
    green_failure_last_ms = now_ms;
    if (scene == NULL) {
        green_has_failure_frame = 0U;
    }
    const uint8_t new_frame = scene != NULL && (green_has_failure_frame == 0U ||
        scene->frame_id != green_failure_frame_id || scene->capture_ms != green_failure_capture_ms);
    if (new_frame != 0U) {
        green_has_failure_frame = 1U;
        green_failure_frame_id = scene->frame_id;
        green_failure_capture_ms = scene->capture_ms;
        green_failure_excluded = 0U;
        memset(green_failure_slots, GREEN_CAPTURE_FAILURE_RECORD_COUNT, sizeof(green_failure_slots));
    }
    uint32_t matched_objects = 0U;
    for (uint8_t i = 0U; i < GREEN_CAPTURE_FAILURE_RECORD_COUNT; ++i) {
        const RescueObject *previous = &green_failed_targets[i].target;
        if (previous->type == 0U) {
            continue;
        }
        if (green_failed_targets[i].missing != 0U &&
            green_failure_observe_ms - green_failed_targets[i].missing_since_ms >= BLOCK_TRACK_HOLD_MS) {
            green_failed_targets[i].target.type = 0U;
            continue;
        }
        if (scene == NULL) {
            if (green_failed_targets[i].missing == 0U) {
                green_failed_targets[i].missing_since_ms = green_failure_observe_ms;
                green_failed_targets[i].missing = 1U;
            }
            continue;
        }
        if (new_frame == 0U) {
            continue;
        }
        const RescueObject *match = App_BlockTrack_Match_Center(scene, previous->type, previous->cx, previous->cy,
                                                               matched_objects, 1U);
        if (match == NULL) {
            if (green_failed_targets[i].missing == 0U) {
                green_failed_targets[i].missing_since_ms = green_failure_observe_ms;
                green_failed_targets[i].missing = 1U;
            }
            continue;
        }
        green_failed_targets[i].target = *match;
        green_failed_targets[i].missing = 0U;
        const size_t index = (size_t)(match - scene->objects);
        const uint32_t bit = 1UL << index;
        matched_objects |= bit;
        green_failure_slots[index] = i;
        if (green_failed_targets[i].failures >= GREEN_CAPTURE_FAILURE_LIMIT) {
            green_failure_excluded |= bit;
        }
    }
    return scene != NULL ? green_failure_excluded : 0U;
}

/**
 * @brief 捕捉到位时保存本次实际目标，供后退及转向后的复检结算。
 * @param scene 当前有效完整正视帧。
 * @param selected 指向帧内已捕捉到位的目标，中心坐标单位 px。
 */
static void App_Green_Select_Save_Capture(const RescueScene *scene, const RescueObject *selected) {
    green_capture_failure_slot = green_failure_slots[selected - scene->objects];
    if (green_capture_failure_slot < GREEN_CAPTURE_FAILURE_RECORD_COUNT) {
        return;
    }
    for (uint8_t i = 0U; i < GREEN_CAPTURE_FAILURE_RECORD_COUNT; ++i) {
        if (green_failed_targets[i].target.type == 0U) {
            green_failed_targets[i].target = *selected;
            green_failed_targets[i].failures = 0U;
            green_failed_targets[i].missing = 0U;
            green_capture_failure_slot = i;
            return;
        }
    }
}

/**
 * @brief 结算本次后续捕捉的复检终态，同一次捕捉最多结算一次。
 * @param passed 全部所需复检已通过传 1；任一次复检失败传 0。
 */
void App_Green_Capture_Record_Result(uint8_t passed) {
    if (green_capture_failure_slot >= GREEN_CAPTURE_FAILURE_RECORD_COUNT) {
        return;
    }
    if (passed != 0U) {
        green_failed_targets[green_capture_failure_slot].target.type = 0U;
    } else {
        ++green_failed_targets[green_capture_failure_slot].failures;
    }
    green_capture_failure_slot = GREEN_CAPTURE_FAILURE_RECORD_COUNT;
    green_has_failure_frame = 0U;
}

/**
 * @brief 更新捕捉超时目标的位置及排除位图。
 * @param scene 有效完整的同视角正视帧，中心坐标单位 px；无可用帧传 NULL。
 * @param now_ms 当前 STM32 Tick，单位 ms。
 * @param observing 正常搜索、观察或捕捉时传 1，超时后退和落框等待传 0。
 * @return 当前帧中匹配到的超时目标位图，最低位对应首个条目；无可用帧返回 0。
 * @note 正常阶段连续漏检满 500 ms 释放记录，超时恢复期间只更新匹配位置。
 */
static uint32_t App_Green_Select_Update_Timeouts(const RescueScene *scene, uint32_t now_ms, uint8_t observing) {
    if (observing != 0U && green_timeout_tracking.observing != 0U) {
        green_timeout_tracking.observe_ms += now_ms - green_timeout_tracking.last_ms;
    }
    green_timeout_tracking.observing = observing;
    green_timeout_tracking.last_ms = now_ms;

    if (scene == NULL) {
        green_timeout_tracking.has_frame = 0U;
    }
    const uint8_t new_frame = scene != NULL && (green_timeout_tracking.has_frame == 0U ||
        scene->frame_id != green_timeout_tracking.frame_id || scene->capture_ms != green_timeout_tracking.capture_ms);
    if (new_frame != 0U) {
        green_timeout_tracking.has_frame = 1U;
        green_timeout_tracking.frame_id = scene->frame_id;
        green_timeout_tracking.capture_ms = scene->capture_ms;
        green_timeout_tracking.excluded = 0U;
    }

    for (uint8_t i = 0U; i < GREEN_CAPTURE_TIMEOUT_RECORD_COUNT; ++i) {
        GreenCaptureTimeoutTarget *record = &green_timeout_targets[i];
        if (record->target.type == 0U) {
            continue;
        }
        if (observing != 0U && record->missing != 0U &&
            green_timeout_tracking.observe_ms - record->missing_since_ms >= BLOCK_TRACK_HOLD_MS) {
            record->target.type = 0U;
            continue;
        }
        if (scene != NULL && new_frame == 0U) {
            continue;
        }
        const RescueObject *match = scene != NULL
            ? App_BlockTrack_Match_Center(scene, record->target.type, record->target.cx, record->target.cy,
                                         green_timeout_tracking.excluded, 1U) : NULL;
        if (match != NULL) {
            record->target = *match;
            record->missing = 0U;
            green_timeout_tracking.excluded |= 1UL << (match - scene->objects);
        } else if (observing != 0U && record->missing == 0U) {
            record->missing = 1U;
            record->missing_since_ms = green_timeout_tracking.observe_ms;
        }
    }
    return scene != NULL ? green_timeout_tracking.excluded : 0U;
}

/**
 * @brief 标记捕捉超时的目标，并立即开始后退。
 * @param target 锁定物块最后一次有效匹配，中心坐标单位 px。
 * @note 后退速度为每轮 −45 cm/s，从轮速下发时起计时，后退期间保持前框姿态。
 */
static void App_Green_Select_Start_Timeout_Recovery(const RescueObject *target) {
    GreenCaptureTimeoutTarget *slot = NULL;
    for (uint8_t i = 0U; i < GREEN_CAPTURE_TIMEOUT_RECORD_COUNT; ++i) {
        GreenCaptureTimeoutTarget *record = &green_timeout_targets[i];
        if (record->target.type == 0U) {
            slot = record;
            break;
        }
        if (record->missing != 0U && (slot == NULL ||
            green_timeout_tracking.observe_ms - record->missing_since_ms >
            green_timeout_tracking.observe_ms - slot->missing_since_ms)) {
            slot = record;
        }
    }
    // 满表时记录数大于单帧检测上限，至少有一条记录无法匹配。
    if (slot != NULL) {
        *slot = (GreenCaptureTimeoutTarget){.target = *target};
    }
    green_capture_timeout_active = 0U;
    green_timeout_tracking.observing = 0U;
    App_Speed_Set(GREEN_CAPTURE_TIMEOUT_REVERSE_SPEED_CM_S, GREEN_CAPTURE_TIMEOUT_REVERSE_SPEED_CM_S);
    green_select_phase_start_ms = HAL_GetTick();
    green_select_test_state = GREEN_SELECT_TEST_CAPTURE_TIMEOUT_REVERSE;
    App_Speed_Pro();
}

/**
 * @brief 按最近中心更新跳过记录，释放按现有 500 ms 规则判丢的记录。
 * @param scene 当前完整正视帧，无可用帧传 NULL。
 * @param now_ms STM32 当前时间，单位 ms。
 * @return 本帧匹配到的跳过目标位图，最低位对应首个条目。
 */
static uint32_t App_Green_Select_Update_Skipped(const RescueScene *scene, uint32_t now_ms) {
    uint32_t skipped_objects = 0U;
    for (uint8_t i = 0U; i < RESCUE_MAX_OBJECTS; ++i) {
        AppBlockTrack *track = &green_test_skipped[i];
        if (track->locked == 0U) {
            continue;
        }
        const RescueObject *matched;
        const AppBlockTrackResult result = App_BlockTrack_Pro_Excluding(track, scene, now_ms, skipped_objects,
                                                                      &matched);
        if (result == BLOCK_TRACK_TRACKED) {
            skipped_objects |= 1UL << (matched - scene->objects);
        } else if (result == BLOCK_TRACK_LOST) {
            App_BlockTrack_Init(track);
        }
    }
    return skipped_objects;
}

/**
 * @brief 以当前帧为起点跟踪被跳过的目标。记录满时复用已漏检最久的记录。
 * @param scene 停车复判时的完整正视帧。
 * @param selected 本帧中需要跳过的目标。
 * @param now_ms STM32 当前时间，单位 ms。
 */
static void App_Green_Select_Skip(const RescueScene *scene, const RescueObject *selected, uint32_t now_ms) {
    AppBlockTrack *record = NULL;
    for (uint8_t i = 0U; i < RESCUE_MAX_OBJECTS; ++i) {
        AppBlockTrack *track = &green_test_skipped[i];
        if (track->locked == 0U) {
            record = track;
            break;
        }
        if (track->holding != 0U &&
            (record == NULL || now_ms - track->missing_since_ms > now_ms - record->missing_since_ms)) {
            record = track;
        }
    }
    // 满表时当前目标未占用跳过位图，因此至少有一条记录没有匹配。
    if (record != NULL) {
        App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(record, scene, selected);
    }
}

/**
 * @brief 正式首趟优先选区外不拥挤绿块，其次按全部区外绿块选取。
 * @param scene 本轮收到的完整正视帧，检测框中心坐标单位为 px。
 * @param skipped_objects 本帧不可捕捉的条目位图，最低位对应首个条目。
 * @return 选中条目只在本轮帧内有效，无候选返回 NULL。
 * @note 两组都取 cy 最大者，同 cy 取帧内靠前者。表外绿块只参加后备排序。
 */
static const RescueObject *App_Green_Select_Choose(const RescueScene *scene, uint32_t skipped_objects) {
    const RescueObject *selected = NULL;
    const RescueObject *clear = NULL;
    uint8_t green_count = 0U;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if ((skipped_objects & (1UL << i)) != 0U || block->type != RESCUE_OBJECT_SUPPLY ||
            App_BlockCrowd_Is_In_Safe_Zone(scene, block) != 0U) {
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
            green_select_impact_forward_ms += GREEN_SELECT_IMPACT_FORWARD_COMP_MS;
            App_Servo_SetAngle(&servo_1, SERVO1_FALL);
            App_Speed_Set(-GREEN_SELECT_IMPACT_REVERSE_SPEED_CM_S, -GREEN_SELECT_IMPACT_REVERSE_SPEED_CM_S);
            green_select_phase_start_ms = HAL_GetTick();
            green_select_test_state = GREEN_SELECT_TEST_WAIT_FRAME_DOWN;
            App_Speed_Pro();
        }
    } else if (servo_1.Angle == SERVO1_UP) {
        green_select_test_state = GREEN_SELECT_TEST_CAPTURE_APPROACH;
    } else {
        App_Servo_SetAngle(&servo_1, SERVO1_UP);
        green_select_phase_start_ms = HAL_GetTick();
        green_select_test_state = GREEN_SELECT_TEST_WAIT_FRAME_UP;
    }
}

typedef enum {
    GREEN_PATH_CLEAR,
    GREEN_PATH_NEAR_BLOCK,
    GREEN_PATH_BLOCKED,
    GREEN_PATH_CAPTURE_BLOCKERS,
} GreenPathResult;

/**
 * @brief 按原有阈值判断当前帧的路径，不下发动作。
 * @param scene 当前完整正视帧，中心坐标单位为 px。
 * @param selected 已判定为独立的目标，指向同帧条目。
 * @param skipped_objects 本帧仍排除的目标位图。
 * @param path_block 输出近端调距参考或可改锁的挡路物块，指向当前帧条目，其他结果为 NULL。
 * @return 通畅、需近端调距、挡路或可改锁挡路组。
 */
static GreenPathResult App_Green_Select_Check_Path(const RescueScene *scene, const RescueObject *selected,
                                                  uint32_t skipped_objects, const RescueObject **path_block) {
    const RescueObject *near_block = NULL;
    const RescueObject *capture_block = NULL;
    uint8_t blocking_count = 0U;
    uint8_t have_green = 0U;
    uint8_t have_other = 0U;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if (block->cy <= selected->cy || block->type < RESCUE_OBJECT_SUPPLY || block->type > RESCUE_OBJECT_DANGER ||
            App_BlockCrowd_Is_In_Safe_Zone(scene, block) != 0U) {
            continue;
        }
        if (block->cy > BLOCK_CROWD_MAX_CY_PX) {
            if (near_block == NULL || block->cy > near_block->cy) {
                near_block = block;
            }
            continue;
        }

        AppBlockCrowdCenterThresholds thresholds;
        if (App_BlockCrowd_Get_Center_Thresholds(block->cy, &thresholds) == 0U ||
            fabsf((float)block->cx - selected->cx) > thresholds.x_max_px) {
            continue;
        }
        ++blocking_count;
        if (block->type == RESCUE_OBJECT_SUPPLY) {
            have_green = 1U;
        } else if (block->type != RESCUE_OBJECT_CORE_SUPPLY) {
            have_other = 1U;
        }
        if ((skipped_objects & (1UL << i)) == 0U && (capture_block == NULL || block->cy > capture_block->cy)) {
            capture_block = block;
        }
    }

    *path_block = near_block;
    if (near_block != NULL) {
        return GREEN_PATH_NEAR_BLOCK;
    }
    if (blocking_count == 0U) {
        return GREEN_PATH_CLEAR;
    }
    if (selected->type == RESCUE_OBJECT_CASUALTY ||
        blocking_count > GREEN_TEST_MAX_BLOCKING_SUPPLIES || have_green == 0U || have_other != 0U ||
        capture_block == NULL) {
        return GREEN_PATH_BLOCKED;
    }
    *path_block = capture_block;
    return GREEN_PATH_CAPTURE_BLOCKERS;
}

/**
 * @brief 检查区外橙块在本帧是否已标定、独立且没有挡路或近端调距需求。
 * @param scene 当前有效完整正视帧。
 * @param block 待检查的同帧橙块，中心坐标单位 px。
 * @return 独立且通畅返回 1，否则返回 0。
 */
static uint8_t App_Green_Select_Orange_Clear(const RescueScene *scene, const RescueObject *block) {
    const RescueObject *path_block;
    return App_BlockCrowd_Check_Center_Neighbors(scene, block) == APP_BLOCK_CROWD_CLEAR &&
           App_Green_Select_Check_Path(scene, block, 0U, &path_block) == GREEN_PATH_CLEAR;
}

/**
 * @brief 执行确认挡路后的打散、改锁或重搜。
 * @param scene 当前完整正视帧，中心坐标单位为 px。
 * @param selected 当前帧中匹配到的原目标。
 * @param skipped_objects 本帧仍排除的目标位图。
 * @param now_ms STM32 当前时间，单位 ms。
 */
static void App_Green_Select_Apply_Blocked_Path(const RescueScene *scene, const RescueObject *selected,
                                               uint32_t skipped_objects, uint32_t now_ms) {
    if (selected->type == RESCUE_OBJECT_CASUALTY) {
        App_Green_Select_Finish_Observation(1U, green_observe_votes.blocked_target_cy);
        return;
    }

    App_Green_Select_Skip(scene, selected, now_ms);
    const uint32_t selected_object = 1UL << (selected - scene->objects);
    const RescueObject *capture_block;
    if (App_BlockTrack_Pro_Excluding(&green_observe_votes.capture_block, scene, now_ms,
                                    skipped_objects | selected_object, &capture_block) != BLOCK_TRACK_TRACKED) {
        App_Green_Select_Prepare_Search();
        return;
    }

    App_LinePID_Reset();
    App_Green_Select_Clear_Target();
    App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(&green_select_track, scene, capture_block);
    green_select_test_target = (AppVisionObject){
        .type = capture_block->type, .cx = capture_block->cx, .cy = capture_block->cy,
        .width = capture_block->width, .height = capture_block->height,
    };
    green_test_capture_blockers = 1U;
}

/**
 * @brief 从本次停车或上一组无结果后开始收集新的观察帧。
 * @param scene 停车或上一组结束时的帧，仅用于去重。
 * @param now_ms STM32 当前时间，单位 ms。
 */
static void App_Green_Select_Begin_Observation(const RescueScene *scene, uint32_t now_ms) {
    green_observe_stopped_ms = now_ms;
    green_observe_stopped_frame_id = scene->frame_id;
    green_observe_stopped_capture_ms = scene->capture_ms;
    memset(&green_observe_votes, 0, sizeof(green_observe_votes));
    green_observe_phase = OBSERVE_WAIT_FRAME;
}

/**
 * @brief 判断当前帧是否在观察窗口内且尚未计入本组。
 * @param scene 当前完整正视帧，已关联锁定目标。
 * @param now_ms STM32 当前时间，单位 ms，与帧接收时间使用同一时钟。
 * @return 可计入返回 1，窗口前收到或已使用的帧返回 0。
 */
static uint8_t App_Green_Select_Is_New_Observation_Frame(const RescueScene *scene, uint32_t now_ms) {
    if (now_ms - scene->received_ms > now_ms - green_observe_stopped_ms ||
        (scene->frame_id == green_observe_stopped_frame_id && scene->capture_ms == green_observe_stopped_capture_ms)) {
        return 0U;
    }
    for (uint8_t i = 0U; i < green_observe_votes.frame_count; ++i) {
        if (scene->frame_id == green_observe_votes.frames[i].frame_id &&
            scene->capture_ms == green_observe_votes.frames[i].capture_ms) {
            return 0U;
        }
    }
    return 1U;
}

/**
 * @brief 给本帧最优候选记一票，收满观察帧后按累计票数选出达标候选。
 * @param scene 当前完整有效的正视观察帧，中心坐标单位为 px。
 * @param selected 已对准的原目标，指向同帧条目。
 * @param skipped_objects 当前帧仍排除的目标位图，最低位对应首个条目。
 * @return 本组达标橙块中最近得票 cy 最大的记录，同值取先得票者，无结果返回 NULL。
 */
static const GreenUpgradeVote *App_Green_Select_Vote_Upgrade(const RescueScene *scene, const RescueObject *selected,
                                                             uint32_t skipped_objects) {
    uint32_t excluded = skipped_objects | (1UL << (selected - scene->objects));
    const RescueObject *best = App_Green_Select_Followup_Choose(scene, excluded, green_observe_green_only, 1U);
    for (uint8_t i = 0U; i < green_observe_votes.upgrade_count; ++i) {
        GreenUpgradeVote *vote = &green_observe_votes.upgrades[i];
        const RescueObject *matched = App_BlockTrack_Match_Center(scene, vote->track.target.type, vote->track.target.cx,
                                                                 vote->track.target.cy, excluded, 1U);
        if (matched == NULL) {
            continue;
        }
        const uint32_t object = 1UL << (matched - scene->objects);
        excluded |= object;
        App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(&vote->track, scene, matched);
        if (matched == best) {
            ++vote->votes;
            vote->last_vote_cy = matched->cy;
            best = NULL;
        }
    }
    if (best != NULL) {
        GreenUpgradeVote *vote = &green_observe_votes.upgrades[green_observe_votes.upgrade_count++];
        App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(&vote->track, scene, best);
        vote->last_vote_cy = best->cy;
        vote->votes = 1U;
    }
    if (green_observe_votes.frame_count < GREEN_OBSERVE_FRAME_COUNT ||
        (selected->type == RESCUE_OBJECT_CASUALTY && green_observe_votes.clear >= GREEN_OBSERVE_REQUIRED_VOTES &&
         green_observe_votes.crowded < GREEN_OBSERVE_REQUIRED_VOTES &&
         green_observe_votes.blocked < GREEN_OBSERVE_REQUIRED_VOTES)) {
        return NULL;
    }

    const GreenUpgradeVote *chosen = NULL;
    for (uint8_t i = 0U; i < green_observe_votes.upgrade_count; ++i) {
        const GreenUpgradeVote *vote = &green_observe_votes.upgrades[i];
        if (vote->votes >= GREEN_OBSERVE_UPGRADE_VOTES &&
            (chosen == NULL || vote->last_vote_cy > chosen->last_vote_cy)) {
            chosen = vote;
        }
    }
    return chosen;
}

/**
 * @brief 停车改锁达标候选，目标漏检时沿用最后位置进入跟踪等待。
 * @param scene 本组最后一张有效正视观察帧。
 * @param upgrade 达标候选的跟踪记录，位于本组观察票内。
 * @param now_ms STM32 当前时间，单位 ms，用于本帧漏检后的保持计时。
 */
static void App_Green_Select_Apply_Upgrade(const RescueScene *scene, const GreenUpgradeVote *upgrade,
                                          uint32_t now_ms) {
    App_Speed_Set(0.0f, 0.0f);
    App_LinePID_Reset();
    green_select_track = upgrade->track;
    memset(&green_observe_votes, 0, sizeof(green_observe_votes));
    green_select_upgrade_used = 1U;
    if (green_select_track.last_frame_id != scene->frame_id || green_select_track.last_capture_ms != scene->capture_ms) {
        // 目标未在本帧匹配，重复处理本帧也应保持停车，直至新帧匹配成功。
        green_select_track.last_frame_id = scene->frame_id;
        green_select_track.last_capture_ms = scene->capture_ms;
        green_select_track.holding = 1U;
        green_select_track.missing_since_ms = now_ms;
    }
    const RescueObject *candidate = &green_select_track.target;
    green_select_test_target = (AppVisionObject){
        .type = candidate->type, .cx = candidate->cx, .cy = candidate->cy,
        .width = candidate->width, .height = candidate->height,
    };
    green_select_find_state = FIND_ROTATE_SEARCH;
    green_observe_phase = OBSERVE_ALIGN_X;
}

/**
 * @brief 按停稳后的新帧累计一票，收满后按原判定分支执行。
 * @param scene 当前完整正视帧，中心坐标单位为 px。
 * @param selected 当前帧中已对准且在标定范围内的原目标。
 * @param followup 非零时对独立目标检查挡路，首趟传 0。
 * @param skipped_objects 本帧仍排除的目标位图。
 * @param now_ms STM32 当前时间，单位 ms。
 */
static void App_Green_Select_Vote_Observation(const RescueScene *scene, const RescueObject *selected,
                                             uint8_t followup, uint32_t skipped_objects, uint32_t now_ms) {
    const uint16_t cy = selected->cy;
    const AppBlockCrowdResult crowd = App_BlockCrowd_Check_Center_Neighbors(scene, selected);
    if (crowd == APP_BLOCK_CROWD_PRESENT) {
        ++green_observe_votes.crowded;
        green_observe_votes.crowded_target_cy = cy;
        green_observe_votes.crowded_should_impact = 1U;
        if (followup != 0U) {
            AppBlockCrowdCenterThresholds thresholds;
            (void)App_BlockCrowd_Get_Target_Center_Thresholds(selected, &thresholds);
            green_observe_votes.crowded_should_impact = App_Green_Select_Should_Impact(scene, selected, &thresholds);
        }
    } else if (followup == 0U) {
        ++green_observe_votes.clear;
    } else {
        const RescueObject *path_block;
        const GreenPathResult path = App_Green_Select_Check_Path(scene, selected, skipped_objects, &path_block);
        if (path == GREEN_PATH_NEAR_BLOCK) {
            float yaw_deg;
            IMU_GetAnglesCalibrated(NULL, NULL, &yaw_deg);
            Set_Angle_Target(yaw_deg);
            App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(&green_test_near_block, scene, path_block);
            memset(&green_observe_votes, 0, sizeof(green_observe_votes));
            green_observe_phase = OBSERVE_ADJUST_NEAR_BLOCK;
            return;
        }
        if (path == GREEN_PATH_CLEAR) {
            ++green_observe_votes.clear;
        } else {
            ++green_observe_votes.blocked;
            green_observe_votes.blocked_target_cy = cy;
            if (path == GREEN_PATH_CAPTURE_BLOCKERS) {
                App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(&green_observe_votes.capture_block, scene, path_block);
            } else {
                App_BlockTrack_Init(&green_observe_votes.capture_block);
            }
        }
    }

    const uint8_t index = green_observe_votes.frame_count++;
    green_observe_votes.frames[index].frame_id = scene->frame_id;
    green_observe_votes.frames[index].capture_ms = scene->capture_ms;
    if (followup != 0U && green_select_upgrade_used == 0U) {
        const GreenUpgradeVote *upgrade = App_Green_Select_Vote_Upgrade(scene, selected, skipped_objects);
        if (upgrade != NULL) {
            App_Green_Select_Apply_Upgrade(scene, upgrade, now_ms);
            return;
        }
    }
    if (green_observe_votes.frame_count < GREEN_OBSERVE_FRAME_COUNT) {
        return;
    }

    if (green_observe_votes.crowded >= GREEN_OBSERVE_REQUIRED_VOTES) {
        App_USART1_Printf("[选块] 已锁定且拥挤\r\n");
        green_select_find_state = FIND_APPROACH;
        App_Green_Select_Finish_Observation(green_observe_votes.crowded_should_impact,
                                           green_observe_votes.crowded_target_cy);
    } else if (green_observe_votes.blocked >= GREEN_OBSERVE_REQUIRED_VOTES) {
        App_USART1_Printf("[选块] 已锁定且不拥挤，前方挡路\r\n");
        App_Green_Select_Apply_Blocked_Path(scene, selected, skipped_objects, now_ms);
    } else if (green_observe_votes.clear >= GREEN_OBSERVE_REQUIRED_VOTES) {
        App_USART1_Printf("[选块] 已锁定且不拥挤\r\n");
        green_select_find_state = FIND_APPROACH;
        App_Green_Select_Finish_Observation(0U, cy);
    } else {
        App_Green_Select_Begin_Observation(scene, now_ms);
    }
}

/**
 * @brief 沿已对准的航向倒车调距，调距结束后停车重新收集观察帧。
 * @param scene 当前完整正视帧，中心坐标单位为 px。
 * @param selected 原锁定目标所在的同帧条目。
 * @param now_ms STM32 当前时间，单位 ms。
 */
static void App_Green_Select_Adjust_Near_Pro(const RescueScene *scene, const RescueObject *selected,
                                             uint32_t now_ms) {
    if (selected->cy < BLOCK_CROWD_MIN_CY_PX) {
        if (selected->type == RESCUE_OBJECT_CASUALTY) {
            green_select_green_only = 1U;
        } else {
            App_Green_Select_Skip(scene, selected, now_ms);
        }
        App_Green_Select_Prepare_Search();
        return;
    }

    const RescueObject *near_block;
    const uint32_t selected_object = 1UL << (selected - scene->objects);
    const AppBlockTrackResult result = App_BlockTrack_Pro_Excluding(&green_test_near_block, scene, now_ms,
                                                                  selected_object, &near_block);
    if (result == BLOCK_TRACK_TRACKED && near_block->cy >= BLOCK_CROWD_MAX_CY_PX) {
        App_Heading_Pro(GREEN_TEST_NEAR_REVERSE_SPEED_CM_S);
        return;
    }

    App_Speed_Set(0.0f, 0.0f);
    if (result != BLOCK_TRACK_HOLD) {
        App_BlockTrack_Init(&green_test_near_block);
        App_LinePID_Reset();
        App_Green_Select_Begin_Observation(scene, now_ms);
    }
}

/**
 * @brief 对准锁定目标并停车，用本组匹配帧复判。
 * @param scene 本轮有效完整正视帧，用于记录帧身份和查表复判。
 * @param selected 现有跟踪流程关联到的同帧区外目标。
 * @param target 同一目标的视觉控制坐标，单位 px。
 * @param mode 当前捕捉模式，用于选择观察分支。
 * @param skipped_objects 后续流程当前帧的跳过位图，正式首趟传 0。
 * @param now_ms STM32 当前时间，单位 ms。
 * @note Y 在标定范围外时才前后调距。失去目标时由调用方处理停车等待或重搜。
 */
static void App_Green_Select_Observe_Pro(const RescueScene *scene, const RescueObject *selected,
                                        const AppVisionObject *target, GreenCaptureMode mode,
                                        uint32_t skipped_objects, uint32_t now_ms) {
    const uint8_t followup = App_Green_Capture_Is_Followup(mode);
    const uint16_t cy = target->cy;
    const uint8_t calibrated = cy >= BLOCK_CROWD_MIN_CY_PX && cy <= BLOCK_CROWD_MAX_CY_PX;

    if (followup != 0U && green_observe_phase == OBSERVE_ADJUST_NEAR_BLOCK) {
        App_Green_Select_Adjust_Near_Pro(scene, selected, now_ms);
        return;
    }
    if (followup != 0U && green_test_capture_blockers != 0U) {
        if (App_Find_Target_X_Pro(target, X_CENTER, ERR_MAX_X) != 0U) {
            green_select_find_state = FIND_APPROACH;
            App_Green_Select_Finish_Observation(0U, cy);
        }
        return;
    }

    if (green_observe_phase == OBSERVE_WAIT_FRAME) {
        if (App_Green_Select_Is_New_Observation_Frame(scene, now_ms) == 0U) {
            return;
        }
        if (calibrated != 0U && fabsf(X_CENTER - target->cx) <= ERR_MAX_X) {
            App_Green_Select_Vote_Observation(scene, selected, followup, skipped_objects, now_ms);
            return;
        }
        memset(&green_observe_votes, 0, sizeof(green_observe_votes));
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

    App_Green_Select_Begin_Observation(scene, now_ms);
}

/**
 * @brief 读取本轮开始后收到的有效完整正视帧，并更新区内物块记录。
 * @param scene 当前场景的输出空间，检测框坐标单位 px。
 * @param front_view_id 本轮使用的正视编号。
 * @param now_ms 当前 STM32 Tick，单位 ms。
 * @return 帧可用时返回 scene，否则返回 NULL。
 */
static const RescueScene *App_Green_Select_Get_Scene(RescueScene *scene, uint16_t front_view_id, uint32_t now_ms) {
    if (Rescue_Usart2_GetScene(scene) != 0U && scene->view_id == front_view_id &&
        (scene->flags & RESCUE_SCENE_TRUNCATED) == 0U &&
        now_ms - scene->received_ms < now_ms - green_select_start_ms) {
        App_BlockCrowd_Filter_Safe_Blocks(scene);
        return scene;
    }
    return NULL;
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
    const RescueScene *track_scene = App_Green_Select_Get_Scene(&scene, front_view_id, now_ms);
    uint32_t skipped_objects = followup != 0U
        ? App_Green_Select_Update_Skipped(track_scene, now_ms) : 0U;
    if (followup != 0U) {
        skipped_objects |= App_Green_Select_Update_Failures(track_scene, now_ms);
    }
    skipped_objects |= App_Green_Select_Update_Timeouts(track_scene, now_ms, 1U);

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
            initial_target = App_Green_Select_Followup_Choose(&scene, skipped_objects, green_select_green_only, 0U);
        } else {
            initial_target = App_Green_Select_Choose(&scene, skipped_objects);
        }
        if (initial_target == NULL) {
            if (followup != 0U) {
                App_Find_Target_X_Pro(NULL, X_CENTER, ERR_MAX_X);
            } else {
                App_Speed_Pro();
            }
            return;
        }

        App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(&green_select_track, &scene, initial_target);
        if (followup != 0U) {
            green_observe_green_only = green_select_green_only;
            green_select_green_only = 0U;
        }
        App_Speed_Set(0.0f, 0.0f);
        green_select_test_state = GREEN_SELECT_TEST_OBSERVE;
    }

    const RescueObject *selected;
    const AppBlockTrackResult result = App_BlockTrack_Pro_Excluding(&green_select_track, track_scene, now_ms,
                                                                   skipped_objects, &selected);
    if (result == BLOCK_TRACK_LOST) {
        green_capture_timeout_active = 0U;
        memset(&green_observe_votes, 0, sizeof(green_observe_votes));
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
    if (green_select_test_state == GREEN_SELECT_TEST_CAPTURE_APPROACH) {
        if (green_capture_timeout_active == 0U && result == BLOCK_TRACK_TRACKED &&
            selected->cy >= GREEN_CAPTURE_TIMEOUT_START_Y_PX) {
            green_capture_timeout_start_ms = now_ms;
            green_capture_timeout_active = 1U;
        }
        if (green_capture_timeout_active != 0U && now_ms - green_capture_timeout_start_ms > GREEN_CAPTURE_TIMEOUT_MS) {
            App_Green_Select_Start_Timeout_Recovery(&green_select_track.target);
            return;
        }
    }
    if (result == BLOCK_TRACK_HOLD) {
        App_Speed_Set(0.0f, 0.0f);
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
    if (green_select_test_state == GREEN_SELECT_TEST_OBSERVE) {
        App_Green_Select_Observe_Pro(&scene, selected, &target, mode, skipped_objects, now_ms);
        return;
    }

    const uint8_t aligned = App_Find_Target_XY_Pro(&green_select_find_state, &target, X_CENTER, Y_CENTER,
                                                   ERR_MAX_X, ERR_MAX_Y, APPROACH_DEFAULT_Y_KP,
                                                  BLOCK_APPROACH_MAX_SPEED_CM_S);
    if (aligned == 0U) {
        return;
    }
    green_capture_timeout_active = 0U;
    if (followup != 0U) {
        App_Green_Select_Save_Capture(&scene, selected);
    }
    green_select_capture_orange = target.type == RESCUE_OBJECT_CASUALTY;
    App_Servo_SetAngle(&servo_1, green_select_capture_orange != 0U ? SERVO1_FALL_ALL : SERVO1_FALL);
    green_select_phase_start_ms = HAL_GetTick();
    green_select_test_state = GREEN_SELECT_TEST_WAIT_CAPTURE_FRAME_DOWN;
}

/**
 * @brief 初始化捕捉超时计时和不可捕捉记录。
 * @note 在任务初始化时调用，清空本次运行的超时记录，不下发轮速或舵机指令。
 */
void App_Green_Capture_Reset_Timeouts(void) {
    memset(green_timeout_targets, 0, sizeof(green_timeout_targets));
    memset(&green_timeout_tracking, 0, sizeof(green_timeout_tracking));
    green_capture_timeout_start_ms = 0U;
    green_capture_timeout_active = 0U;
}

/**
 * @brief 初始化独立筛选测试，清空结果并停车等待 KEY2 按下。
 * @note 在底层硬件和 PWM 初始化后调用，下发测试的落框角。
 */
void App_Green_Select_Test_Init(void) {
    memset(green_test_skipped, 0, sizeof(green_test_skipped));
    green_select_green_only = 0U;
    green_select_upgrade_used = 0U;
    memset(green_failed_targets, 0, sizeof(green_failed_targets));
    green_has_failure_frame = 0U;
    green_failure_observe_ms = 0U;
    green_failure_observing = 0U;
    App_Green_Capture_Reset_Timeouts();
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
    App_Green_Select_Start_Round();
}

/**
 * @brief 推进捕捉超时后的后退、落框和重搜。
 * @param front_view_id 用于更新超时物块位置的正视编号。
 * @note 后退满 600 ms 停车落框，等前框稳定后开始新一轮，期间暂停超时记录的漏检计时。
 */
static void App_Green_Select_Timeout_Recovery_Pro(uint16_t front_view_id) {
    const uint32_t now_ms = HAL_GetTick();
    const uint32_t elapsed_ms = now_ms - green_select_phase_start_ms;
    RescueScene scene;
    const RescueScene *track_scene = App_Green_Select_Get_Scene(&scene, front_view_id, now_ms);
    (void)App_Green_Select_Update_Timeouts(track_scene, now_ms, 0U);

    if (green_select_test_state == GREEN_SELECT_TEST_CAPTURE_TIMEOUT_REVERSE) {
        if (elapsed_ms < GREEN_CAPTURE_TIMEOUT_REVERSE_MS) {
            App_Speed_Pro();
        } else {
            App_Speed_Set(0.0f, 0.0f);
            App_Servo_SetAngle(&servo_1, SERVO1_FALL);
            green_select_phase_start_ms = HAL_GetTick();
            green_select_test_state = GREEN_SELECT_TEST_CAPTURE_TIMEOUT_WAIT_DOWN;
        }
    } else if (elapsed_ms >= GREEN_SELECT_SERVO_SETTLE_MS) {
        green_timeout_tracking.has_frame = 0U;
        App_Green_Select_Start_Round();
    }
}

/**
 * @brief 在主循环视觉更新后推进捕捉、复检及失败恢复。
 * @param mode 当前捕捉模式，决定复检的载荷判定及复检通过后的流程。
 * @param front_view_id 本趟正视编号，用于搜索、跟踪和低头复检。
 * @param front_ready_ms 正式任务可传非空指针，在成功终态输出镜头回正稳定时刻，单位 ms。
 * @param transfer_destination 正式后续传非空指针，复检通过后输出红区去向。
 * @return 本轮完成后的捕捉阶段。独立筛选测试在转向后复检通过才进入模拟放置。
 */
static GreenSelectTestState App_Green_Capture_Run_Pro(GreenCaptureMode mode, uint16_t front_view_id,
                                                    uint32_t *front_ready_ms,
                                                    AppTransferDestination *transfer_destination) {
    if (green_select_test_state != GREEN_SELECT_TEST_SEARCH && green_select_test_state != GREEN_SELECT_TEST_OBSERVE &&
        green_select_test_state != GREEN_SELECT_TEST_CAPTURE_APPROACH) {
        green_failure_observing = 0U;
        green_timeout_tracking.observing = 0U;
    }
    switch (green_select_test_state) {
        case GREEN_SELECT_TEST_SEARCH:
        case GREEN_SELECT_TEST_OBSERVE:
        case GREEN_SELECT_TEST_CAPTURE_APPROACH:
            App_Green_Select_Move_Pro(mode, front_view_id);
            break;
        case GREEN_SELECT_TEST_CAPTURE_TIMEOUT_REVERSE:
        case GREEN_SELECT_TEST_CAPTURE_TIMEOUT_WAIT_DOWN:
            App_Green_Select_Timeout_Recovery_Pro(front_view_id);
            break;
        case GREEN_SELECT_TEST_WAIT_FRAME_UP:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SERVO_SETTLE_MS) {
                green_select_test_state = GREEN_SELECT_TEST_CAPTURE_APPROACH;
                App_Green_Select_Move_Pro(mode, front_view_id);
            }
            break;
        case GREEN_SELECT_TEST_WAIT_FRAME_DOWN: {
            const uint32_t elapsed_ms = HAL_GetTick() - green_select_phase_start_ms;
            if (elapsed_ms < GREEN_SELECT_IMPACT_REVERSE_MS) {
                App_Speed_Pro();
            } else if (elapsed_ms < GREEN_SELECT_SERVO_SETTLE_MS) {
                App_Speed_Set(0.0f, 0.0f);
            } else {
                App_Green_Select_Start_Impact();
            }
            break;
        }
        case GREEN_SELECT_TEST_WAIT_FRAME_DOWN_TO_SEARCH:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SERVO_SETTLE_MS) {
                App_Green_Select_Start_Search();
            }
            break;
        case GREEN_SELECT_TEST_IMPACT:
            if (App_BlockCrowd_Impact_Pro() != 0U) {
                App_Green_Select_Start_Round();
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
                if (green_select_capture_orange != 0U) {
                    App_Servo_SetAngle(&servo_1, SERVO1_FALL);
                    green_select_phase_start_ms = HAL_GetTick();
                    green_select_test_state = GREEN_SELECT_TEST_WAIT_ORANGE_POST_REVERSE;
                } else {
                    green_select_test_state = GREEN_SELECT_TEST_CHECK_AFTER_REVERSE;
                }
            } else {
                App_Speed_Pro();
            }
            break;
        case GREEN_SELECT_TEST_WAIT_ORANGE_POST_REVERSE:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_ORANGE_POST_REVERSE_SETTLE_MS) {
                green_select_test_state = GREEN_SELECT_TEST_CHECK_AFTER_REVERSE;
            }
            break;
        case GREEN_SELECT_TEST_TURN_TO_SEARCH:
            if (App_Align_Safe_Turn_Pro(green_select_start_yaw_deg, &green_select_turn_started) != 0U) {
                green_select_phase_start_ms = HAL_GetTick();
                green_select_test_state = GREEN_SELECT_TEST_WAIT_BEFORE_RECHECK;
            }
            break;
        case GREEN_SELECT_TEST_WAIT_BEFORE_RECHECK:
            if (HAL_GetTick() - green_select_phase_start_ms >= SAFE_TURN_SETTLE_MS) {
                green_select_test_state = GREEN_SELECT_TEST_CHECK_AFTER_TURN;
            }
            break;
        case GREEN_SELECT_TEST_CHECK_AFTER_REVERSE:
        case GREEN_SELECT_TEST_CHECK_AFTER_TURN: {
            AppTransferDestination destination = APP_TRANSFER_SUPPLIES;
            const FirstCheckResult result = App_Green_Capture_Is_Followup(mode) != 0U
                ? App_Check_Followup_Pro(front_view_id, &destination)
                : App_Check_First_Pro(front_view_id);
            if (result == FIRST_CHECK_PENDING) {
                break;
            }
            App_Servo_SetAngle(&servo_2, SERVO2_FIND);
            if (result != FIRST_CHECK_PASSED) {
                if (App_Green_Capture_Is_Followup(mode) != 0U) {
                    App_Green_Capture_Record_Result(0U);
                }
                if (result == FIRST_CHECK_FAILED_EMPTY) {
                    App_Green_Select_Start_Round();
                } else {
                    App_ReCheck_React_Init(result == FIRST_CHECK_FAILED_MULTI_ITEM);
                    green_select_test_state = GREEN_SELECT_TEST_WAIT_RESTART;
                }
            } else if (green_select_test_state == GREEN_SELECT_TEST_CHECK_AFTER_TURN) {
                App_Green_Capture_Record_Result(1U);
                green_select_phase_start_ms = HAL_GetTick();
                green_select_test_destination = destination;
                green_select_test_state = GREEN_SELECT_TEST_WAIT_FRONT_AFTER_TURN;
            } else {
                if (transfer_destination != NULL) {
                    *transfer_destination = destination;
                }
                green_select_phase_start_ms = HAL_GetTick();
                green_select_test_state = GREEN_SELECT_TEST_WAIT_FRONT;
            }
            break;
        }
        case GREEN_SELECT_TEST_WAIT_RESTART:
            if (App_ReCheck_React() != 0U) {
                App_Green_Select_Start_Round();
            }
            break;
        case GREEN_SELECT_TEST_WAIT_FRONT:
            if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SERVO_SETTLE_MS) {
                if (mode == GREEN_CAPTURE_TEST_FOLLOWUP) {
                    green_select_turn_started = 0U;
                    green_select_test_state = GREEN_SELECT_TEST_TURN_TO_SEARCH;
                } else {
                    green_select_test_state = GREEN_SELECT_TEST_PASSED;
                }
            }
            break;
        case GREEN_SELECT_TEST_WAIT_FRONT_AFTER_TURN:
            if (HAL_GetTick() - green_select_phase_start_ms >= SAFE_RECHECK_CAMERA_SETTLE_MS) {
                green_select_phase_start_ms = HAL_GetTick();
                green_select_test_state = GREEN_SELECT_TEST_SIMULATE_PLACE;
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
 * @brief 按下 KEY2 后保存有效初始航向，执行筛选及双检，模拟放置后自动重搜。
 * @note 主循环更新视觉后调用。搜索、捕捉、复检和模拟放置期间消费按键事件。
 */
void App_Green_Select_Test_Pro(void) {
    const uint8_t pressed = App_Button_TakeKey2Press();
    key2_flag = 0;

    if (green_select_test_state == GREEN_SELECT_TEST_WAIT_KEY) {
        if (pressed != 0U && App_Button_Key2PressedYawIsValid() != 0U) {
            green_select_start_yaw_deg = App_Button_Key2PressedYaw();
            App_Green_Select_Start_Round();
        }
        return;
    }

    if (green_select_test_state == GREEN_SELECT_TEST_SIMULATE_PLACE) {
        if (HAL_GetTick() - green_select_phase_start_ms >= GREEN_SELECT_SIMULATE_PLACE_MS) {
            green_select_test_destination = APP_TRANSFER_NO_DESTINATION;
            App_Green_Select_Start_Round();
        }
        return;
    }

    (void)App_Green_Capture_Run_Pro(GREEN_CAPTURE_TEST_FOLLOWUP, GREEN_CAPTURE_FRONT_VIEW_ID, NULL, NULL);
}

/**
 * @brief 读取独立对准测试本帧已关联的目标并转换为视觉控制坐标。
 * @param track 当前独立测试阶段的跟踪实例。
 * @param type 当前阶段要识别的安全区类别。
 * @param target_x 初选目标 X，单位 px。
 * @param target 输出检测框，坐标和尺寸单位 px。
 * @return 找到或关联成功时返回 target，当前不可用时返回 NULL。
 */
static const AppVisionObject *App_Test_Track_Zone(AppBlockTrack *track, uint8_t type, float target_x,
                                                AppVisionObject *target) {
    RescueScene scene;
    const RescueObject *zone = App_BlockTrack_Align_Target(track,
        Rescue_Usart2_GetScene(&scene) != 0U ? &scene : NULL, type, target_x, 0U);
    if (zone == NULL) {
        return NULL;
    }
    *target = (AppVisionObject){.type = zone->type, .cx = zone->cx, .cy = zone->cy,
                               .width = zone->width, .height = zone->height};
    return target;
}

uint8_t App_Align_Safe_X_Pro(void) {
    static AppBlockTrack track;
    AppVisionObject target;
    const AppVisionObject *zone = App_Test_Track_Zone(&track, SAFE_ALIGN_TARGET_TYPE, FIND_SAFE_X, &target);
    const uint8_t aligned = App_Find_Target_X_Pro(zone, FIND_SAFE_X, FIND_SAFE_ERR_MAX_X);
    if (aligned != 0U) {
        App_BlockTrack_Init(&track);
    }
    return aligned;
}

/**
 * @brief 搜索并正视对准红区，使用调用方提供的 Y 比例系数。
 * @param y_kp 本轮 Y 比例系数，单位 (cm/s)/px。
 * @return X、Y 同时到位且停车时返回 1，搜索、对准或靠近时返回 0。
 * @note 由当前测试模式逐轮调用。
 */
static uint8_t App_Align_Safe_XY_With_Y_Gain_Pro(float y_kp) {
    static FindState state = FIND_ROTATE_SEARCH;
    static AppBlockTrack track;
    AppVisionObject target;
    const AppVisionObject *zone = App_Test_Track_Zone(&track, SAFE_ALIGN_TARGET_TYPE, FIND_SAFE_X, &target);
    const uint8_t aligned = App_Find_Target_XY_Pro(&state, zone, FIND_SAFE_X, FIND_SAFE_Y,
                                                  FIND_SAFE_ERR_MAX_X, FIND_SAFE_ERR_MIN_Y,
                                                  y_kp, SAFE_LEGACY_APPROACH_MAX_SPEED_CM_S);
    if (aligned == 1U) {
        state = FIND_ROTATE_SEARCH;
        App_BlockTrack_Init(&track);
    }
    return aligned;
}

uint8_t App_Align_Safe_XY_Pro(void) {
    return App_Align_Safe_XY_With_Y_Gain_Pro(APPROACH_DEFAULT_Y_KP);
}

/**
 * @brief 重复测试正视粗对准时，优先跟踪中间黑框，无可用黑框时跟踪红区。
 * @return 0 表示仍在搜索或对准，1 表示 X、Y 已到位并停车。
 */
static uint8_t App_Repeat_Turn_Test_Approach_Pro(void) {
    static FindState state = FIND_ROTATE_SEARCH;
    static AppBlockTrack track;
    RescueScene scene;
    const RescueScene *current = Rescue_Usart2_GetScene(&scene) != 0U ? &scene : NULL;
    const uint8_t previous_type = track.target.type;
    const uint8_t was_locked = track.locked;
    const RescueObject *selected = NULL;

    // 同类沿用已锁定的中心匹配，另一类按目标 X 初选。黑框未匹配时当轮尝试红区。
    const uint8_t types[] = {RESCUE_OBJECT_SAFE_ZONE_DIVIDER, SAFE_ALIGN_TARGET_TYPE};
    for (uint8_t i = 0U; i < 2U && selected == NULL; ++i) {
        if (track.locked != 0U && track.target.type == types[i]) {
            selected = App_BlockTrack_Align_Target(&track, current, types[i], FIND_SAFE_X, 0U);
        } else if (current != NULL) {
            selected = App_Select_Safe_Zone(current, types[i], FIND_SAFE_X);
        }
    }

    AppVisionObject target;
    const AppVisionObject *zone = NULL;
    if (selected != NULL) {
        if (was_locked == 0U || previous_type != selected->type) {
            App_BlockTrack_Lock(&track, current, selected);
            if (was_locked != 0U) {
                App_LinePID_Reset();
            }
        }
        target = (AppVisionObject){.type = selected->type, .cx = selected->cx, .cy = selected->cy,
                                   .width = selected->width, .height = selected->height};
        zone = &target;
    }

    const uint8_t aligned = App_Find_Target_XY_Pro(&state, zone, FIND_SAFE_X, FIND_SAFE_Y,
                                                  FIND_SAFE_ERR_MAX_X, FIND_SAFE_ERR_MIN_Y,
                                                  SAFE_APPROACH_Y_KP, SAFE_APPROACH_MAX_SPEED_CM_S);
    if (aligned == 1U) {
        state = FIND_ROTATE_SEARCH;
        App_BlockTrack_Init(&track);
    }
    return aligned;
}

/*
 * 读取本趟编号下从右视生效时刻起收到的有效侧视画面。
 * side_ready_ms 使用 STM32 毫秒计数，无符号年龄差可跨回绕。返回 1 时 scene 内的画面可用于侧视。
 */
static uint8_t App_Get_Safe_Side_Scene(RescueScene *scene, uint16_t view_id, uint32_t side_ready_ms) {
    const uint32_t now_ms = HAL_GetTick();
    return Rescue_Usart2_GetScene(scene) != 0U && scene->view_id == view_id &&
           now_ms - scene->received_ms <= now_ms - side_ready_ms;
}

/**
 * @brief 用有效 IMU 航向和角度环转到起始航向的对面。
 * @param start_yaw_deg KEY2 启动时的绝对航向，单位度。
 * @param turn_started 进入阶段前置零，首次下发目标航向后置 1。
 * @return 转向到位并停车返回 1，等待航向或转向中返回 0。
 */
uint8_t App_Align_Safe_Turn_Pro(float start_yaw_deg, uint8_t *turn_started) {
    float yaw_deg;
    if (IMU_GetFreshYaw(&yaw_deg, APP_KEY2_YAW_MAX_AGE_MS) == 0U) {
        App_Speed_Set(0.0f, 0.0f);
        return 0U;
    }
    if (*turn_started == 0U) {
        Set_Angle_Target(start_yaw_deg + 180.0f);
        *turn_started = 1U;
        return 0U;
    }
    return App_Angle_Pro();
}

/**
 * @brief 转向后复检通过且镜头回正稳定时，初始化本趟安全区搜索及对准。
 * @param search_yaw_deg 面向安全区的绝对航向，单位度。
 */
void App_Align_Safe_Init(float search_yaw_deg) {
    App_Safe_Front_Search_Init(search_yaw_deg);
    safe_align_state = SAFE_ALIGN_FRONT;
}

/**
 * @brief 每轮推进安全区搜索、粗靠近、转向以及优先对准分割线的右视横向对准。
 * @param start_yaw_deg KEY2 按下时采样的起始航向，单位度。
 * @param target_type 红色安全区整体在视觉协议中的类别。
 * @param front_view_id 抓块时记录的视角编号。
 * @param front_ready_ms 转向后复检结束、相机回正稳定的时刻，单位 ms。
 * @param side_target_x 右视红区和分割线共用的放置区目标 X，单位 px。
 * @param side_servo_deg 右视偏航舵机设定角，范围 0～180°。
 * @param side_settle_ms 右视舵机稳定等待时间，单位 ms。
 * @return 0 表示仍在处理，1 表示已对准停车。
 */
uint8_t App_Align_Safe_Pro(float start_yaw_deg, uint8_t target_type, uint16_t front_view_id,
                           uint32_t front_ready_ms, float side_target_x, float side_servo_deg,
                           uint32_t side_settle_ms) {
    static uint32_t side_servo_start_ms; // 下发右侧视舵机角度时的本地毫秒计数。
    static SafeSideAlign side;

    switch (safe_align_state) {
        case SAFE_ALIGN_FRONT:
            if (App_Safe_Front_Search_Pro(target_type, 0U, front_view_id, &front_ready_ms,
                                          SAFE_APPROACH_Y_KP, SAFE_APPROACH_MAX_SPEED_CM_S) == 1U) {
                App_Servo_SetAngle(&servo_3, side_servo_deg);
                side_servo_start_ms = HAL_GetTick();
                // 场地左侧是起始航向加 90° 的绝对目标。底层负责归一化和连续的转向误差。
                Set_Angle_Target(start_yaw_deg + SAFE_LEFT_OFFSET_DEG);
                safe_align_state = SAFE_ALIGN_TURN_LEFT;
            }
            break;

        case SAFE_ALIGN_TURN_LEFT:
            if (App_Angle_Pro() == 1U) {
                safe_align_state = SAFE_ALIGN_WAIT_SIDE_VIEW;
            }
            break;

        case SAFE_ALIGN_WAIT_SIDE_VIEW:
            if (HAL_GetTick() - side_servo_start_ms >= side_settle_ms) {
                App_Speed_Set(0.0f, 0.0f);
                side = (SafeSideAlign){.ready_ms = HAL_GetTick()};
                safe_align_state = SAFE_ALIGN_LATERAL;
            }
            break;
        case SAFE_ALIGN_LATERAL:
            return App_Align_Safe_Side_Pro(&side, front_view_id, target_type, side_target_x);
    }

    return 0U;
}
