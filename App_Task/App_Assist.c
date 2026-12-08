//
// Created by gaoxu on 2026/11/22.
//

#include "App_Assist.h"

#include <math.h>
#include <stddef.h>

#include "App_Task.h"
#include "App_BlockCrowd.h"
#include "App_BlockTrack.h"
#include "app_button.h"
#include "app_line_pid.h"
#include "app_motor.h"
#include "app_servo.h"
#include "app_speed.h"
#include "task.h"

#define SAFE_LEFT_OFFSET_DEG 90.0f // 场地左侧航向相对起始航向的角度，逆时针为正，单位度。
#define SAFE_SEARCH_SPEED 20.0f // 正视未检出目标时原地搜索的单轮速度绝对值，单位 cm/s。
#define SAFE_FRONT_TARGET_HOLD_MS 250U // 从最后一幅检出红区的正视画面收帧起计时，单位 ms。
#define SAFE_APPROACH_Y_KP 0.4f // 正式任务和重复测试的安全区粗靠近 Y 比例系数，单位 (cm/s)/px。
#define SAFE_APPROACH_MAX_SPEED_CM_S 40.0f // 正式任务和重复测试的安全区粗靠近基础速度上限。
#define SAFE_LEGACY_APPROACH_MAX_SPEED_CM_S 25.0f // 旧红区和独立正视 XY 测试的基础速度上限。
#define SAFE_DIVIDER_X_TOL_PX 3.0f // 右视黑线的 X 到位容差，单位 px。
#define SAFE_SIDE_VIEW_ID 2U // 开机正视编号为 1，转横并右看后使用编号 2 区分侧视帧。
#define SAFE_SIDE_VIEW_YAW (-900) // 协议里的侧视目标，相对车头向右 90°，单位 0.1°。

#define GREEN_SELECT_Y_PRIORITY_BAND_PX 15.0f // 初选时允许比本帧最小 Y 偏差多出的像素数，含端点。
#define GREEN_SELECT_TRACK_X_TOL_PX 120.0f // 筛选测试相对上一次成功关联中心的 X 容差，单位 px。
#define GREEN_SELECT_TRACK_Y_TOL_PX 80.0f // 筛选测试相对上一次成功关联中心的 Y 容差，单位 px。
#define GREEN_SELECT_SERVO_SETTLE_MS 500U // 前框抬落及复检后镜头回正的稳定等待时间，单位 ms。
#define GREEN_SELECT_GREEN_SCORE 5U
#define GREEN_SELECT_INJURED_SCORE 15U
#define GREEN_SELECT_RECHECK_REVERSE_SPEED_CM_S 30.0f
#define GREEN_SELECT_RECHECK_REVERSE_MS 600U
#define GREEN_SELECT_SIMULATE_PLACE_MS 3000U

/* 安全区对准的子状态，任务函数在主循环中逐轮推进。 */
typedef enum {
    SAFE_ALIGN_X,              // 正视搜索安全区，见到目标后原地转向，使中心 X 到位。
    SAFE_ALIGN_APPROACH,       // 前进或倒车调节距离，同时用差速修正 X。两轴到位后停车。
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

static const RescueObject *App_Get_Safe_Front_Target(RescueScene *scene, uint8_t target_type,
                                                    uint16_t front_view_id, uint32_t front_ready_ms) {
    const uint32_t now_ms = HAL_GetTick();
    if (Rescue_Usart2_GetScene(scene) == 0U || scene->view_id != front_view_id ||
        now_ms - scene->received_ms > now_ms - front_ready_ms ||
        now_ms - scene->received_ms >= SAFE_FRONT_TARGET_HOLD_MS) {
        return NULL;
    }
    return App_Select_Safe_Zone(scene, target_type, FIND_SAFE_X);
}

/**
 * @brief 每轮执行安全区原地搜索，清除视觉 PID 历史并运行轮速闭环。
 * @note 左轮目标为 +20 cm/s，右轮目标为 −20 cm/s。
 */
void App_Search_Safe_Zone(void) {
    App_LinePID_Reset();
    App_Speed_Set(SAFE_SEARCH_SPEED, -SAFE_SEARCH_SPEED);
    App_Speed_Pro();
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

static uint8_t App_Align_Safe_XY_With_Y_Gain_Pro(float y_kp);

void App_Key2_Turn_Test_Pro(void) {
    static enum {
        WAIT_START, APPROACH_RED, DONE
    } state = WAIT_START;

    switch (state) {
        case WAIT_START:
            if (key2_flag != 1) {
                break;
            }
            key2_flag = 0;
            App_Servo_SetAngle(&servo_3, BASIC_SERVO_3_DEG);
            state = APPROACH_RED;
            /* fall through */
        case APPROACH_RED:
            if (App_Align_Safe_XY_With_Y_Gain_Pro(turn_test_approach_y_kp) == 1U) {
                state = DONE;
            }
            break;
        case DONE:
            break;
    }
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
        WAIT_CAPTURE_YAW, WAIT_START, APPROACH_RED, TURN_TO_SIDE,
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
            state = APPROACH_RED;
            /* fall through */
        case APPROACH_RED:
            if (App_Repeat_Turn_Test_Approach_Pro() == 1U) {
                App_Servo_SetAngle(&servo_1, 20.0f);
                App_Servo_SetAngle(&servo_3, SAFE_SIDE_SERVO_DEG);
                Set_Angle_Target(start_yaw_deg + SAFE_LEFT_OFFSET_DEG);
                state = TURN_TO_SIDE;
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

/**
 * @brief 在调参模式下检测绿块，先原地对准 X，再进行 XY 靠近。
 *
 * 主循环更新视觉数据后调用。没有可用绿块时停车并清除视觉 PID 历史，
 * 重见或上次到位后从正视 X 对准开始。
 */
void App_Green_Align_Test_Pro(void) {
    static FindState state = FIND_ROTATE_SEARCH;
    const AppVisionObject *green = App_Select_First_Green(&app_vision);

    if (green == NULL) {
        App_Speed_Set(0.0f, 0.0f);
        App_LinePID_Reset();
        state = FIND_ROTATE_SEARCH;
        return;
    }

    if (App_Find_Target_XY_Pro(&state, green, X_CENTER, Y_CENTER, ERR_MAX_X, ERR_MAX_Y,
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
}

/**
 * @brief 从当前时刻开始新一轮搜索，并立即下发左 +20、右 -20 cm/s 的轮速。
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
 * @brief 正式首趟按观察位 Y 偏差限定区外绿块候选，再选 X 最接近中心的目标。
 * @param scene 本轮收到的完整正视帧，检测框坐标单位为 px。
 * @return 选中条目只在本轮帧内有效，无候选返回 NULL。
 */
static const RescueObject *App_Green_Select_Choose(const RescueScene *scene) {
    const RescueObject *candidates[RESCUE_MAX_OBJECTS];
    uint8_t green_count = 0U;
    float min_y_error_px = INFINITY;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if (block->type != RESCUE_OBJECT_SUPPLY || App_BlockCrowd_Is_In_Safe_Zone(scene, block) != 0U) {
            continue;
        }

        candidates[green_count++] = block;
        min_y_error_px = fminf(min_y_error_px, fabsf(block->cy - JUDGE_CROWD_Y));
    }
    green_select_test_count = green_count;
    if (green_count <= 1U) {
        return green_count == 0U ? NULL : candidates[0];
    }

    const float max_y_error_px = min_y_error_px + GREEN_SELECT_Y_PRIORITY_BAND_PX;
    const RescueObject *selected = NULL;
    float best_x_error_px = INFINITY;
    float best_y_error_px = INFINITY;
    for (uint8_t i = 0U; i < green_count; ++i) {
        const RescueObject *block = candidates[i];
        const float y_error_px = fabsf(block->cy - JUDGE_CROWD_Y);
        if (y_error_px > max_y_error_px) {
            continue;
        }

        const float x_error_px = fabsf(block->cx - X_CENTER);
        if (x_error_px < best_x_error_px ||
            (x_error_px == best_x_error_px && y_error_px < best_y_error_px)) {
            selected = block;
            best_x_error_px = x_error_px;
            best_y_error_px = y_error_px;
        }
    }
    return selected;
}

/**
 * @brief 判断观察位的同帧邻块组合是否需要打散。
 * @param scene 观察位当前完整正视帧。
 * @param selected 指向同帧的锁定物块，检测框坐标及宽高单位为 px。
 * @param mode 后续批次允许一对绿黑物资，首趟沿用单绿规则。
 * @return 需要打散返回 1，可以进入捕捉返回 0。
 */
static uint8_t App_Green_Select_Should_Impact(const RescueScene *scene, const RescueObject *selected,
                                             GreenCaptureMode mode) {
    const AppVisionObject target = green_select_test_target;
    uint8_t has_supply_neighbor = 0U;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if (block == selected || block->type < RESCUE_OBJECT_SUPPLY || block->type > RESCUE_OBJECT_DANGER) {
            continue;
        }
        const AppVisionObject neighbor = {
            .type = block->type,
            .cx = block->cx,
            .cy = block->cy,
            .width = block->width,
            .height = block->height,
        };
        if (App_Is_Block_Pair_Crowded(&target, &neighbor) == 0U ||
            App_BlockCrowd_Is_In_Safe_Zone(scene, block) != 0U) {
            continue;
        }
        if (App_Green_Capture_Is_Followup(mode) == 0U || selected->type > RESCUE_OBJECT_CORE_SUPPLY ||
            block->type > RESCUE_OBJECT_CORE_SUPPLY || has_supply_neighbor != 0U) {
            return 1U;
        }
        has_supply_neighbor = 1U;
    }
    return 0U;
}

/**
 * @brief 前框已落下时启动现有打乱动作，从下一轮开始推进打乱状态。
 */
static void App_Green_Select_Start_Impact(void) {
    App_BlockCrowd_Impact_Init();
    green_select_test_state = GREEN_SELECT_TEST_IMPACT;
}

/**
 * @brief 处理搜索帧或靠近帧，并在目标到位时启动打乱或捕捉。
 * @param mode 本轮捕捉模式，决定初选目标类别和观察位允许的组合。
 * @param front_view_id 本趟已使用的正视编号，搜索和跟踪均只读取该编号的画面。
 * @note 搜索只用本轮启动后的完整新正视帧。短时漏检停车保留目标，判丢后原地重搜。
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
        const RescueObject *initial_target = followup != 0U
            ? App_BlockCrowd_Select_Target(&scene, GREEN_SELECT_GREEN_SCORE, GREEN_SELECT_INJURED_SCORE)
            : App_Green_Select_Choose(&scene);
        if (initial_target == NULL) {
            App_Speed_Pro();
            return;
        }

        if (mode == GREEN_CAPTURE_TEST_FOLLOWUP) {
            App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(&green_select_track, &scene, initial_target,
                                                         GREEN_SELECT_TRACK_X_TOL_PX, GREEN_SELECT_TRACK_Y_TOL_PX);
        } else if (followup != 0U) {
            App_BlockTrack_Lock_Nearest(&green_select_track, &scene, initial_target, ERR_MAX_X, ERR_MAX_Y);
        } else {
            App_BlockTrack_Lock(&green_select_track, &scene, initial_target, ERR_MAX_X, ERR_MAX_Y);
        }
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
        App_Green_Select_Start_Search();
        return;
    }

    const uint8_t observing = green_select_test_state == GREEN_SELECT_TEST_OBSERVE;
    const AppVisionObject target = {
        .type = selected->type,
        .cx = selected->cx,
        .cy = selected->cy,
        .width = selected->width,
        .height = selected->height,
    };
    green_select_test_target = target;
    const float target_y = observing != 0U ? JUDGE_CROWD_Y : Y_CENTER;
    const uint8_t aligned = App_Find_Target_XY_Pro(&green_select_find_state, &target, X_CENTER, target_y,
                                                  ERR_MAX_X, ERR_MAX_Y, APPROACH_DEFAULT_Y_KP,
                                                  BLOCK_APPROACH_MAX_SPEED_CM_S);
    if (aligned == 0U) {
        return;
    }

    if (observing != 0U) {
        if (App_Green_Select_Should_Impact(&scene, selected, mode) != 0U) {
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
    } else {
        App_Servo_SetAngle(&servo_1, SERVO1_FALL);
        green_select_test_state = GREEN_SELECT_TEST_CHECK;
    }
}

/**
 * @brief 初始化独立筛选测试，清空结果并停车等待 KEY2 按下。
 * @note 在硬件初始化完成且 PWM 以落框角启动后调用。
 */
void App_Green_Select_Test_Init(void) {
    App_Green_Select_Clear_Target();
    App_Speed_Set(0.0f, 0.0f);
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
 * @param mode 当前捕捉模式，正式首趟单次复检，其余模式两次复检。
 * @param front_view_id 本趟正视编号，用于搜索、跟踪和低头复检。
 * @param front_ready_ms 正式任务可传非空指针，在成功终态输出镜头回正稳定时刻，单位 ms。
 * @param transfer_destination 正式后续传非空指针，第二次复检通过后输出红区去向。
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
        case GREEN_SELECT_TEST_IMPACT:
            if (App_BlockCrowd_Impact_Pro() != 0U) {
                App_Green_Select_Start_Search();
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
        case GREEN_SELECT_TEST_CHECK:
        case GREEN_SELECT_TEST_CHECK_AFTER_REVERSE: {
            AppTransferDestination destination = APP_TRANSFER_SUPPLIES;
            const FirstCheckResult result = App_Green_Capture_Is_Followup(mode) != 0U
                ? App_Check_Followup_Pro(front_view_id, &destination)
                : App_Check_First_Pro(front_view_id);
            if (result == FIRST_CHECK_PENDING) {
                break;
            }

            if (result == FIRST_CHECK_PASSED && mode != GREEN_CAPTURE_FORMAL &&
                green_select_test_state == GREEN_SELECT_TEST_CHECK) {
                App_Speed_Set(-GREEN_SELECT_RECHECK_REVERSE_SPEED_CM_S, -GREEN_SELECT_RECHECK_REVERSE_SPEED_CM_S);
                green_select_phase_start_ms = HAL_GetTick();
                green_select_test_state = GREEN_SELECT_TEST_RECHECK_REVERSE;
                App_Speed_Pro();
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
 * @brief 在视觉更新后推进正式后续批次的寻块、捕捉和双检。
 * @param front_view_id 放置时已握手的正视编号，后续搜索、跟踪及双检沿用该编号。
 * @param front_ready_ms 输出第二次复检通过后镜头回正稳定时刻，单位 ms。
 * @param destination 第二次复检通过后输出红方物资区或伤员区去向。
 * @return 当前捕捉阶段，第二次复检通过并等满回正时间后返回 GREEN_SELECT_TEST_PASSED。
 */
GreenSelectTestState App_Followup_Capture_Pro(uint16_t front_view_id, uint32_t *front_ready_ms,
                                            AppTransferDestination *destination) {
    return App_Green_Capture_Run_Pro(GREEN_CAPTURE_FORMAL_FOLLOWUP, front_view_id, front_ready_ms, destination);
}

/**
 * @brief 按正式后续选块与复检规则推进筛选测试，按下 KEY2 即搜索，模拟放置后自动重搜。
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
 * @brief 搜索并正视对准红区，按 Y 误差比例调速完成重复测试首轮粗靠近。
 * @return 0 表示继续搜索或对准，1 表示 X 和 Y 同时到位且已停车。
 * @note 每轮调用，并更新测试状态供 OLED 读取。
 */
static uint8_t App_Repeat_Turn_Test_Approach_Pro(void) {
    static FindState state = FIND_ROTATE_SEARCH;
    const AppVisionObject *zone = App_Select_Find_Target(&app_vision, SAFE_ALIGN_TARGET_TYPE, FIND_SAFE_X);
    const uint8_t aligned = App_Find_Target_XY_Pro(&state, zone, FIND_SAFE_X, FIND_SAFE_Y,
                                                  FIND_SAFE_ERR_MAX_X, FIND_SAFE_ERR_MIN_Y,
                                                  SAFE_APPROACH_Y_KP, SAFE_APPROACH_MAX_SPEED_CM_S);
    if (aligned == 1U) {
        state = FIND_ROTATE_SEARCH;
    }
    App_Update_Safe_Align_Test_Status(zone, aligned);
    return aligned;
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
 * @param front_ready_ms 正视画面的最早接收时间，即相机回正稳定时刻，单位 ms。
 * @param side_target_x 右视红区和分割线共用的放置区目标 X，单位 px。
 * @param side_servo_deg 右视偏航舵机设定角，范围 0～180°。
 * @param side_settle_ms 右视舵机稳定等待时间，单位 ms。
 * @return 0 表示仍在处理，1 表示已对准停车且已复位对准阶段。
 */
uint8_t App_Align_Safe_Pro(float start_yaw_deg, uint8_t target_type, uint16_t front_view_id,
                           uint32_t front_ready_ms, float side_target_x, float side_servo_deg,
                           uint32_t side_settle_ms) {
    static SafeAlignState state = SAFE_ALIGN_X; // 本次安全区对准所处阶段，跨主循环保留。
    static uint16_t front_target_cx, front_target_cy; // 最后一次有效识别的红区中心，单位 px。
    static uint32_t front_target_ms; // 最后一次有效识别的画面接收时间，单位 ms。
    static uint8_t front_target_cached; // 当前正视阶段是否已保存红区坐标。
    static uint32_t side_servo_start_ms; // 下发右侧视舵机角度时的本地毫秒计数。
    static uint32_t side_view_sent_ms; // 首次成功下发右侧视角编号时的本地毫秒计数。
    static uint8_t side_view_sent; // 侧视上下文是否曾成功发出，防止误用发送前的画面。

    switch (state) {
        case SAFE_ALIGN_X:
        case SAFE_ALIGN_APPROACH: {
            RescueScene scene; // 本轮相机的最新有效场景，变量只在读取成功时使用。
            const RescueObject *zone = App_Get_Safe_Front_Target(&scene, target_type, front_view_id,
                                                                front_ready_ms);
            if (zone != NULL) {
                front_target_cx = zone->cx;
                front_target_cy = zone->cy;
                front_target_ms = scene.received_ms;
                front_target_cached = 1U;
            } else if (front_target_cached == 0U ||
                       HAL_GetTick() - front_target_ms >= SAFE_FRONT_TARGET_HOLD_MS) {
                front_target_cached = 0U;
                state = SAFE_ALIGN_X;
                App_Search_Safe_Zone();
                break;
            }

            // 短时丢失时照常用旧坐标控制，但到位切换需要本轮仍有可用红区。
            if (state == SAFE_ALIGN_X) {
                if (App_LinePID_WithTarget_Pro(front_target_cx, FIND_SAFE_X, FIND_SAFE_ERR_MAX_X) == 1U &&
                    zone != NULL) {
                    state = SAFE_ALIGN_APPROACH;
                }
                break;
            }

            if (App_Approach_WithTarget_Pro(front_target_cx, front_target_cy, FIND_SAFE_X, FIND_SAFE_Y,
                                           FIND_SAFE_ERR_MAX_X, FIND_SAFE_ERR_MIN_Y,
                                           SAFE_APPROACH_Y_KP, SAFE_APPROACH_MAX_SPEED_CM_S) == 1U &&
                zone != NULL) {
                front_target_cached = 0U;
                App_Servo_SetAngle(&servo_3, side_servo_deg);
                side_servo_start_ms = HAL_GetTick();
                side_view_sent = 0U;
                // 场地左侧是起始航向加 90° 的绝对目标。底层负责归一化和连续的转向误差。
                Set_Angle_Target(start_yaw_deg + SAFE_LEFT_OFFSET_DEG);
                state = SAFE_ALIGN_TURN_LEFT;
            }
            break;
        }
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
                state = SAFE_ALIGN_X;
                return 1U;
            }
            break;
        }
    }

    return 0U;
}
