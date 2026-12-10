//
// Created by gaoxu on 2026/11/21.
//

#include "main.h"
#include "App_Task.h"
#include "App_Assist.h"
#include "App_BlockCrowd.h"

#include <math.h>
#include <stddef.h>

#include "app_button.h"
#include "app_line_pid.h"
#include "app_motor.h"
#include "app_servo.h"
#include "app_speed.h"
#include "app_usart.h"
#include "drv8701.h"
#include "task.h"
#include "usart.h"

#define START_FORWARD_SPEED_CM_S 30.0f // 起步转向到位后沿设定航向直行的基础速度，单位 cm/s。
#define START_FORWARD_SECOND_SPEED_CM_S 48.0f // 对准物块中心后的第二段基础速度，单位 cm/s。
#define START_SECOND_TURN_DEG 90.0f // 第二段直行后的相对左转角，单位度。
#define START_FORWARD_REVERSE_SPEED_CM_S 50.0f // 左转后的前进和倒车基础速度幅值，单位 cm/s。
#define START_FRAME_SETTLE_MS 500U // 第一段直行完成后等待前框落下的时间，单位 ms。

#define CHECK_MAX_FRAMES 10U
#define CHECK_REQUIRED_FRAMES 5U // 确认载荷类别或累计需打散的失败所用帧数。
#define FRONT_SERVO_SETTLE_MS 500U // 放置前镜头偏航回正的稳定等待时间，单位 ms。
#define SAFE_PLACE_FRONT_VIEW_ID 3U // 最终转向且镜头回正后，请求的放置正视视角编号。
#define FOLLOWUP_SIMULATE_PLACE_MS 3000U // 后续测试复检通过后原地停车的时间，单位 ms。
#define SAFE_PLACE_Y_PX 340.0f // 放置前正视红区检测框中心 cy 的目标值，单位 px。
#define SAFE_PLACE_Y_TOL_PX 30.0f // 放置前 cy 偏离目标 Y 的双向容差，单位 px，含边界。
#define SAFE_FRAME_SETTLE_MS 500U // 放置位置对准并抬框后，停车等待前框动作的时间，单位 ms。
#define SAFE_FORWARD_TIME_MS 800U // 抬框等待结束后，放置前行的持续时间，单位 ms。
#define SAFE_FORWARD_SPEED 30.0f // 放置前按 Y 修正及抬框后定时前进的两轮目标速度绝对值，单位 cm/s。
#define SAFE_PAUSE_TIME_MS 700U // 放置后前进结束到开始后退之间的停车时间，单位 ms。
#define SAFE_BACKWARD_TIME_MS 2000U // 放置后停车间隔结束到退回停车的持续时间，单位 ms。
#define SAFE_BACKWARD_SPEED 40.0f // 放置后定时后退的两轮目标速度绝对值，单位 cm/s。

static TaskState task_state = TASK_WAIT_START; // 上电先等 KEY2 单击，之后由 App_Task_Pro() 推进任务。
static uint8_t followup_test_mode; // 后续测试单击后直接准备后续寻块视角。

static float start_yaw_deg; // 本次启动按下 KEY2 时记录的校准航向，单位度，作为场地方向的基准。
static uint32_t forward_start_ms; // 当前直行段首次下发速度的时刻，单位 ms。
static uint8_t first_forward_started; // 第一段直行轮速和计时是否已启动。

TaskDisplayStatus App_Task_Get_Display_Status(void) {
    return (TaskDisplayStatus){ .state = task_state };
}

void App_Task_Init(void) {
    App_Task_Init_WithFrameAngle(SERVO1_UP);
}

/**
 * @brief 初始化运动控制、按键及舵机，并指定上电前框姿态。
 * @param front_frame_deg 在第一次启动前框 PWM 前写入的角度，单位度，范围 0～180。
 */
void App_Task_Init_WithFrameAngle(float front_frame_deg) {
    /*
  * 所有定时器和 GPIO 初始化完成后，启动 DRV8701E 的两路 EN PWM。
  * Motor_Init() 会先写入停止值，避免上电初始化过程中产生
  * 意外的电机动作。
  */
    Motor_Init();
    Motor_Cmd(1);

    /* 初始化运动控制。基础底座上电保持停车。 */
    App_Speed_Init();
    App_Motor_Init();
    App_PID_Init();

    App_Servo_Init();
    App_Button_Init();

}

/**
 * @brief 初始化后续转运测试，保持正式任务的上电姿态并等待 KEY2 单击。
 * @note 底层外设初始化后调用一次，之后由 App_Task_Pro() 推进。
 */
void App_Task_Followup_Test_Init(void) {
    App_Task_Init();
    followup_test_mode = 1U;
}

typedef struct {
    uint8_t total;
    uint8_t green;
    uint8_t core;
    uint8_t injured;
    uint8_t danger;
} CheckLoadItems;

/**
 * @brief 按现有低头检测范围统计框内物品和各类比赛物块。
 * @param scene 当前完整复检帧，检测中心坐标单位为 px，范围含边界。
 * @return 框内总件数和四类比赛物块件数，场地标记跳过。
 */
static CheckLoadItems App_Check_Count_Items(const RescueScene *scene) {
    CheckLoadItems items = {0};
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *object = &scene->objects[i];
        if (object->cx < CHECK_MIN_X || object->cx > CHECK_MAX_X ||
            object->cy < CHECK_MIN_Y || object->cy > CHECK_MAX_Y) {
            continue;
        }

        // 安全区、出发区及分割线是场地标记，不计入框内物品。
        if ((object->type >= RESCUE_OBJECT_RED_SAFE_ZONE && object->type <= RESCUE_OBJECT_SAFE_ZONE_DIVIDER) ||
            (object->type >= RESCUE_OBJECT_RED_SUPPLY_ZONE && object->type <= RESCUE_OBJECT_BLUE_CASUALTY_ZONE)) {
            continue;
        }

        ++items.total;
        switch (object->type) {
            case RESCUE_OBJECT_SUPPLY: ++items.green; break;
            case RESCUE_OBJECT_CORE_SUPPLY: ++items.core; break;
            case RESCUE_OBJECT_CASUALTY: ++items.injured; break;
            case RESCUE_OBJECT_DANGER: ++items.danger; break;
            default: break;
        }
    }
    return items;
}

/**
 * @brief 汇总一次复检结果，需打散的失败优先于合格载荷。
 * @param supplies_frames 首趟单绿或后续物资合格帧数。
 * @param injured_frames 后续单伤员合格帧数，首趟为 0。
 * @param invalid_load_frames 须打散的异常组合帧数。
 * @param destination 后续复检通过时输出红区去向，首趟传 NULL。
 * @return 通过、普通失败或需打散的失败。
 */
static FirstCheckResult App_Check_Load_Result(uint8_t supplies_frames, uint8_t injured_frames,
                                             uint8_t invalid_load_frames, AppTransferDestination *destination) {
    if (invalid_load_frames >= CHECK_REQUIRED_FRAMES) {
        return FIRST_CHECK_FAILED_MULTI_ITEM;
    }
    const uint8_t supplies_ok = supplies_frames >= CHECK_REQUIRED_FRAMES;
    const uint8_t injured_ok = injured_frames >= CHECK_REQUIRED_FRAMES;
    if (supplies_ok == injured_ok) {
        return FIRST_CHECK_FAILED;
    }
    if (destination != NULL) {
        *destination = supplies_ok != 0U ? APP_TRANSFER_SUPPLIES : APP_TRANSFER_INJURED;
    }
    return FIRST_CHECK_PASSED;
}

/**
 * @brief 在落框后退完成并停车后推进复检，复用低头等待、收帧去重及超时。
 * @param front_view_id 捕捉时的视角编号，复检只使用同编号完整新帧。
 * @param destination 首趟传 NULL，后续复检传去向输出指针。
 * @return 等待、通过或失败。终态清除内部阶段，下一次调用从新一轮低头开始。
 */
static FirstCheckResult App_Check_Load_Pro(uint16_t front_view_id, AppTransferDestination *destination) {
    static enum { CHECK_IDLE, CHECK_WAIT_SERVO, CHECK_COLLECT } stage = CHECK_IDLE;
    static uint32_t stage_start_ms; // 本阶段起点，先用于舵机等待，再用于收帧。
    static uint16_t frame_ids[CHECK_MAX_FRAMES]; // 只有前 frame_count 项是本轮已统计的帧号。
    static uint8_t frame_count;
    static uint8_t supplies_frames;
    static uint8_t injured_frames;
    static uint8_t invalid_load_frames;
    const uint8_t first_trip = destination == NULL;

    if (destination != NULL) {
        *destination = APP_TRANSFER_NO_DESTINATION;
    }

    if (stage == CHECK_IDLE) {
        // 每次进入复检只下发一次角度。帧数清零后，下轮只会读取本次记录的帧号。
        App_Servo_SetAngle(&servo_2, SERVO2_CHECK);
        stage_start_ms = HAL_GetTick();
        frame_count = 0U;
        supplies_frames = 0U;
        injured_frames = 0U;
        invalid_load_frames = 0U;
        stage = CHECK_WAIT_SERVO;
        return FIRST_CHECK_PENDING;
    }

    const uint32_t now_ms = HAL_GetTick();
    const uint32_t elapsed_ms = now_ms - stage_start_ms;
    if (stage == CHECK_WAIT_SERVO) {
        if (elapsed_ms < CHECK_SERVO_DOWN) {
            return FIRST_CHECK_PENDING;
        }

        stage_start_ms = now_ms;
        stage = CHECK_COLLECT;
        return FIRST_CHECK_PENDING;
    }
    if (elapsed_ms >= CHECK_FRAME_TIMEOUT_MS) {
        stage = CHECK_IDLE;
        return App_Check_Load_Result(supplies_frames, injured_frames, invalid_load_frames, destination);
    }

    // 只统计低头等待结束后收到的完整同视角帧。
    RescueScene scene; // 当前视觉场景的副本，包含检测列表、帧编号和 STM32 接收时间。
    if (Rescue_Usart2_GetScene(&scene) == 0U ||
        scene.view_id != front_view_id ||
        (scene.flags & RESCUE_SCENE_TRUNCATED) != 0U ||
        now_ms - scene.received_ms > elapsed_ms) {
        return FIRST_CHECK_PENDING;
    }

    // 主循环可能多次读到同一帧。只比较本轮已经统计过的编号。
    for (uint8_t i = 0U; i < frame_count; ++i) {
        if (scene.frame_id == frame_ids[i]) {
            return FIRST_CHECK_PENDING;
        }
    }

    frame_ids[frame_count++] = scene.frame_id;
    const CheckLoadItems items = App_Check_Count_Items(&scene);
    const uint8_t supplies = items.green + items.core;
    if (first_trip != 0U) {
        if (items.total == 1U && items.green == 1U) {
            ++supplies_frames;
        }
        if (supplies + items.injured + items.danger >= 2U) {
            ++invalid_load_frames;
        }
    } else if (items.danger != 0U) {
        stage = CHECK_IDLE;
        return FIRST_CHECK_FAILED_MULTI_ITEM;
    } else if (items.injured > 1U || (items.injured == 1U && supplies != 0U) || supplies > 3U) {
        ++invalid_load_frames;
    } else if (supplies != 0U && items.total == supplies) {
        ++supplies_frames;
    } else if (items.injured == 1U && items.total == 1U) {
        ++injured_frames;
    }

    const uint8_t remaining_frames = CHECK_MAX_FRAMES - frame_count;
    // 首趟沿用提前通过条件。后续须完成收帧窗口，期间检出浅蓝立即失败。
    if (invalid_load_frames >= CHECK_REQUIRED_FRAMES || remaining_frames == 0U ||
        (first_trip != 0U && supplies_frames >= CHECK_REQUIRED_FRAMES &&
         invalid_load_frames + remaining_frames < CHECK_REQUIRED_FRAMES)) {
        stage = CHECK_IDLE;
        return App_Check_Load_Result(supplies_frames, injured_frames, invalid_load_frames, destination);
    }
    return FIRST_CHECK_PENDING;
}

/**
 * @brief 每轮推进首趟后退停车后的复检，按单绿和多物品规则判定。
 * @param front_view_id 捕捉时的视角编号，复检期间只使用同编号完整新帧。
 * @return 等待、通过或失败。终态重置复检，供下一次调用开启新一轮。
 */
FirstCheckResult App_Check_First_Pro(uint16_t front_view_id) {
    return App_Check_Load_Pro(front_view_id, NULL);
}

/**
 * @brief 每轮推进后续批次复检，确认绿黑物资或单个伤员的红区去向。
 * @param front_view_id 捕捉时的视角编号，复检期间只使用同编号完整新帧。
 * @param destination 指向非空输出参数，通过时输出去向，其他结果输出无去向。
 * @return 等待、通过或失败。终态重置复检，供下一次调用开启新一轮。
 */
FirstCheckResult App_Check_Followup_Pro(uint16_t front_view_id, AppTransferDestination *destination) {
    return App_Check_Load_Pro(front_view_id, destination);
}

/**
 * @brief 判断最终转向后的正视画面是否可用于放置对准。
 * @param view_sent_ms 首次成功发送放置正视指令的本地时间，单位 ms。
 * @return 1 表示画面有效且视角、接收时间匹配，0 表示继续等待。
 */
static uint8_t App_Place_Front_View_Ready(uint32_t view_sent_ms) {
    RescueScene scene;
    const uint32_t now_ms = HAL_GetTick();

    return Rescue_Usart2_GetScene(&scene) != 0U && scene.view_id == SAFE_PLACE_FRONT_VIEW_ID &&
           now_ms - scene.received_ms < now_ms - view_sent_ms;
}

/**
 * @brief 计算同帧区外物块的中心 X 中位数，供起步原地对准。
 * @param scene 最新有效场景，使用类型 1～4 的物块及同帧安全区框。
 * @param median_x 输出中位数，单位 px。偶数个物块取中间两项的整数均值。
 * @return 1 表示得到中位数，0 表示无可用物块且不写入输出。
 */
static uint8_t App_Get_Block_Median_X(const RescueScene *scene, uint16_t *median_x) {
    uint16_t sorted_x[RESCUE_MAX_OBJECTS];
    uint8_t count = 0U;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *object = &scene->objects[i];
        if (object->type < RESCUE_OBJECT_SUPPLY || object->type > RESCUE_OBJECT_DANGER ||
            App_BlockCrowd_Is_In_Safe_Zone(scene, object) != 0U) {
            continue;
        }

        uint8_t position = count;
        while (position > 0U && sorted_x[position - 1U] > object->cx) {
            sorted_x[position] = sorted_x[position - 1U];
            --position;
        }
        sorted_x[position] = object->cx;
        ++count;
    }

    if (count == 0U) {
        return 0U;
    }

    const uint8_t middle = count / 2U;
    *median_x = sorted_x[middle];
    if (count % 2U == 0U) {
        *median_x = (uint16_t)(((uint32_t)sorted_x[middle - 1U] + sorted_x[middle]) / 2U);
    }
    return 1U;
}

/**
 * @brief 在放置完成或后续测试正视握手成功时，开始一趟后续寻块。
 * @param front_view_id 输出本趟使用的正视编号 3。
 * @param destination 清空上次记录的转运去向。
 * @note 共用搜索入口清空目标和帧记录、复位视觉 PID 并立即下发原地搜索轮速。
 */
static void App_Task_Start_Followup(uint16_t *front_view_id, AppTransferDestination *destination) {
    *front_view_id = SAFE_PLACE_FRONT_VIEW_ID;
    *destination = APP_TRANSFER_NO_DESTINATION;
    App_Green_Capture_Start();
    task_state = TASK_FIND_FIVE;
}

/* 主循环在更新视觉后调用一次。每轮推进当前状态，首次调用或状态变化时打印日志。 */
void App_Task_Pro(void) {
    // 数组以 TaskState 枚举为下标，取出串口 1 要打印的中文状态说明。
    static const char *const state_messages[] = {
        [TASK_WAIT_START] = "等待按键2启动",
        [TASK_TURN_45] = "转向",
        [TASK_FORWARD] = "定时前进",
        [TASK_FIND_FIVE_FIRST] = "首次寻找绿块",
        [TASK_FIND_FIVE] = "寻找下一批物块",
        [TASK_CHECK_FIRST] = "首次复检",
        [TASK_CHECK] = "后续复检",
        [TASK_FIND_SAFE_SUPPLIES] = "复检成功，开始寻找安全区对准目标",
        [TASK_FIND_SAFE_INJURED] = "寻找伤员放置区",
        [TASK_END] = "任务结束",
        [TASK_START_ALIGN_BLOCKS] = "原地对准物块中心",
        [TASK_MESS_UP_ALL] = "复检失败，执行恢复动作",
        [TASK_SAFE_WAIT_FRAME_UP] = "抬框等待",
        [TASK_RESTORE_FRONT_VIEW] = "摄像头回正",
        [TASK_SAFE_FORWARD] = "抬框后定时前进",
        [TASK_SAFE_TURN_OPPOSITE] = "安全区目标对准完成，转向",
        [TASK_SAFE_WAIT_PLACE_VIEW] = "等待放置正视画面",
        [TASK_SAFE_APPROACH_PLACE] = "按红区Y前后对准",
        [TASK_SAFE_PAUSE] = "前进结束，停车等待",
        [TASK_SAFE_BACKWARD] = "放置后定时后退",
        [TASK_FORWARD_SECOND] = "起步第二段直行",
        [TASK_WAIT_FOLLOWUP_VIEW] = "等待后续正视画面",
        [TASK_FOLLOWUP_SIMULATE_PLACE] = "模拟投放",
        [TASK_START_WAIT_FRAME_DOWN] = "等待前框落下",
        [TASK_START_BACKWARD] = "起步定时后退",
        [TASK_START_TURN_90] = "第二段直行后左转90度",
        [TASK_START_FORWARD_AFTER_TURN] = "左转后定时前进",
    };
    static int last_logged_state = -1; // 保存上一次打印的状态。-1 表示开机后还没有打印过。
    static uint32_t capture_front_ready_ms; // 复检通过后镜头回正稳定时刻，单位 ms。
    static uint16_t capture_front_view_id = GREEN_CAPTURE_FRONT_VIEW_ID; // 首趟用开机正视，后续沿用放置正视。
    static AppTransferDestination capture_destination; // 后续复检通过后确认的红区去向。
    static uint32_t place_front_servo_start_ms;
    static uint32_t place_front_view_sent_ms;
    static uint8_t place_front_view_sent;
    static uint32_t place_phase_start_ms; // 正式放置各阶段或模拟投放的起始时间。
    static uint32_t start_frame_down_ms; // 起步下发落框角的时刻，单位 ms。

    // 第一次调用和进入新状态时各打印一次，同一状态内不重复打印。
    if ((int)task_state != last_logged_state) {
        last_logged_state = (int)task_state;
        App_USART1_Printf("[任务] %s\n", state_messages[task_state]);
    }

    switch (task_state) {
        case TASK_WAIT_START:
            (void)App_Button_TakeKey2Press();
            // 确认本次 KEY2 单击，读取按下时记录的场地基准航向。
            if (key2_flag == 1) {
                key2_flag = 0;
                start_yaw_deg = App_Button_Key2PressedYaw();
                if (followup_test_mode != 0U) {
                    place_front_servo_start_ms = HAL_GetTick();
                    place_front_view_sent = 0U;
                    task_state = TASK_WAIT_FOLLOWUP_VIEW;
                } else {
                    task_state = TASK_TURN_45;//接下来左转
                    Set_Angle_SP(45.0f);//设置目标角度
                }
            }
            break;
        case TASK_TURN_45:
            if (App_Angle_Pro() == 1U) {
                first_forward_started = 0U;
                task_state = TASK_FORWARD;
            }
            break;
        case TASK_FORWARD: {
            const uint32_t now_ms = HAL_GetTick();
            if (first_forward_started == 0U) {
                forward_start_ms = now_ms;
                first_forward_started = 1U;
            }
            if (now_ms - forward_start_ms >= TASK_FORWARD_TIME) {
                App_Speed_Set(0.0f, 0.0f);
                App_Servo_SetAngle(&servo_1, SERVO1_FALL);
                start_frame_down_ms = HAL_GetTick();
                task_state = TASK_START_WAIT_FRAME_DOWN;
            } else {
                App_Heading_Pro(START_FORWARD_SPEED_CM_S);
            }
            break;
        }
        case TASK_START_WAIT_FRAME_DOWN:
            if (HAL_GetTick() - start_frame_down_ms >= START_FRAME_SETTLE_MS) {
                task_state = TASK_START_ALIGN_BLOCKS;
            }
            break;
        case TASK_START_ALIGN_BLOCKS: {
            RescueScene scene;
            uint16_t median_x;
            if (Rescue_Usart2_GetScene(&scene) == 0U || App_Get_Block_Median_X(&scene, &median_x) == 0U) {
                App_Find_Target_X_Pro(NULL, X_CENTER, ERR_MAX_X);
            } else if (App_LinePID_Pro(median_x) == 1U) {
                Set_Angle_SP(0.0f);
                forward_start_ms = HAL_GetTick();
                task_state = TASK_FORWARD_SECOND;
                App_Heading_Pro(START_FORWARD_SECOND_SPEED_CM_S);
            }
            break;
        }
        case TASK_FORWARD_SECOND:
            if (HAL_GetTick() - forward_start_ms >= TASK_FORWARD_SECOND_TIME) {
                App_Speed_Set(0.0f, 0.0f);
                Set_Angle_SP(START_SECOND_TURN_DEG);
                task_state = TASK_START_TURN_90;
            } else {
                App_Heading_Pro(START_FORWARD_SECOND_SPEED_CM_S);
            }
            break;
        case TASK_START_TURN_90:
            if (App_Angle_Pro() == 1U) {
                forward_start_ms = HAL_GetTick();
                task_state = TASK_START_FORWARD_AFTER_TURN;
                App_Heading_Pro(START_FORWARD_REVERSE_SPEED_CM_S);
            }
            break;
        case TASK_START_FORWARD_AFTER_TURN:
            if (HAL_GetTick() - forward_start_ms >= TASK_START_FORWARD_AFTER_TURN_TIME_MS) {
                forward_start_ms = HAL_GetTick();
                task_state = TASK_START_BACKWARD;
                App_Heading_Pro(-START_FORWARD_REVERSE_SPEED_CM_S);
            } else {
                App_Heading_Pro(START_FORWARD_REVERSE_SPEED_CM_S);
            }
            break;
        case TASK_START_BACKWARD:
            if (HAL_GetTick() - forward_start_ms >= TASK_START_BACKWARD_TIME_MS) {
                App_Green_Capture_Start();
                task_state = TASK_FIND_FIVE_FIRST;
            } else {
                App_Heading_Pro(-START_FORWARD_REVERSE_SPEED_CM_S);
            }
            break;
        case TASK_FIND_FIVE_FIRST:
        case TASK_CHECK_FIRST:
        case TASK_MESS_UP_ALL:
        case TASK_RESTORE_FRONT_VIEW:
            switch (App_Green_Capture_Pro(&capture_front_ready_ms)) {
                case GREEN_SELECT_TEST_WAIT_CAPTURE_FRAME_DOWN:
                case GREEN_SELECT_TEST_RECHECK_REVERSE:
                case GREEN_SELECT_TEST_CHECK_AFTER_REVERSE:
                    task_state = TASK_CHECK_FIRST;
                    break;
                case GREEN_SELECT_TEST_WAIT_RESTART:
                    task_state = TASK_MESS_UP_ALL;
                    break;
                case GREEN_SELECT_TEST_WAIT_FRONT:
                    task_state = TASK_RESTORE_FRONT_VIEW;
                    break;
                case GREEN_SELECT_TEST_PASSED:
                    task_state = TASK_FIND_SAFE_SUPPLIES;
                    break;
                default:
                    task_state = TASK_FIND_FIVE_FIRST;
                    break;
            }
            break;

        case TASK_FIND_FIVE:
        case TASK_CHECK:
            switch (App_Followup_Capture_Pro(capture_front_view_id, &capture_front_ready_ms,
                                            &capture_destination)) {
                case GREEN_SELECT_TEST_WAIT_CAPTURE_FRAME_DOWN:
                case GREEN_SELECT_TEST_RECHECK_REVERSE:
                case GREEN_SELECT_TEST_CHECK_AFTER_REVERSE:
                    task_state = TASK_CHECK;
                    break;
                case GREEN_SELECT_TEST_WAIT_FRONT:
                    if (followup_test_mode != 0U) {
                        App_Speed_Set(0.0f, 0.0f);
                        place_phase_start_ms = HAL_GetTick();
                        task_state = TASK_FOLLOWUP_SIMULATE_PLACE;
                    } else {
                        task_state = TASK_CHECK;
                    }
                    break;
                case GREEN_SELECT_TEST_PASSED:
                    task_state = (TaskState)capture_destination;
                    break;
                default:
                    task_state = TASK_FIND_FIVE;
                    break;
            }
            break;
        case TASK_FOLLOWUP_SIMULATE_PLACE:
            if (HAL_GetTick() - place_phase_start_ms >= FOLLOWUP_SIMULATE_PLACE_MS) {
                App_Task_Start_Followup(&capture_front_view_id, &capture_destination);
            }
            break;
        case TASK_FIND_SAFE_SUPPLIES:
        case TASK_FIND_SAFE_INJURED: {
            const float side_target_x = task_state == TASK_FIND_SAFE_SUPPLIES
                ? SAFE_ANGLE_X_CENTER : SAFE_ANGLE_X_CENTER_R;
            if (App_Align_Safe_Pro(start_yaw_deg, SAFE_ALIGN_TARGET_TYPE, capture_front_view_id,
                                    capture_front_ready_ms, side_target_x,
                                   SAFE_SIDE_SERVO_DEG, SAFE_SIDE_SETTLE_MS) == 1U) {
                App_Servo_SetAngle(&servo_3, BASIC_SERVO_3_DEG);
                place_front_servo_start_ms = HAL_GetTick();
                place_front_view_sent = 0U;
                Set_Angle_Target(start_yaw_deg + 180.0f);
                task_state = TASK_SAFE_TURN_OPPOSITE;
            }
            break;
        }
        case TASK_SAFE_TURN_OPPOSITE:
            if (App_Angle_Pro() == 1U) {
                task_state = TASK_SAFE_WAIT_PLACE_VIEW;
            }
            break;
        case TASK_WAIT_FOLLOWUP_VIEW:
        case TASK_SAFE_WAIT_PLACE_VIEW:
            if (HAL_GetTick() - place_front_servo_start_ms < FRONT_SERVO_SETTLE_MS) {
                break;
            }
            if (place_front_view_sent != 0U && App_Place_Front_View_Ready(place_front_view_sent_ms) != 0U) {
                if (task_state == TASK_WAIT_FOLLOWUP_VIEW) {
                    App_Task_Start_Followup(&capture_front_view_id, &capture_destination);
                } else {
                    task_state = TASK_SAFE_APPROACH_PLACE;
                }
                break;
            }
            PERIODIC_START(PlaceFrontContext, RESCUE_VISION_TIMEOUT_MS)
                if (Rescue_Usart2_SendViewContext(SAFE_PLACE_FRONT_VIEW_ID, 0) != 0U &&
                    place_front_view_sent == 0U) {
                    place_front_view_sent_ms = HAL_GetTick();
                    place_front_view_sent = 1U;
                }
            PERIODIC_END
            break;
        case TASK_SAFE_APPROACH_PLACE: {
            // app_vision 和上面的视角检查均读取主循环本轮处理后的同一场景。
            const AppVisionObject *zone = App_Place_Front_View_Ready(place_front_view_sent_ms) != 0U
                ? App_Select_Find_Target(&app_vision, SAFE_ALIGN_TARGET_TYPE, FIND_SAFE_X)
                : NULL;
            if (zone == NULL) {
                App_Speed_Set(0.0f, 0.0f);
                break;
            }

            const float y_error = SAFE_PLACE_Y_PX - zone->cy;
            if (fabsf(y_error) <= SAFE_PLACE_Y_TOL_PX) {
                App_Speed_Set(0.0f, 0.0f);
                App_Servo_SetAngle(&servo_1, SERVO1_UP);
                place_phase_start_ms = HAL_GetTick();
                task_state = TASK_SAFE_WAIT_FRAME_UP;
                break;
            }

            const float speed = y_error > 0.0f ? SAFE_FORWARD_SPEED : -SAFE_FORWARD_SPEED;
            App_Speed_Set(speed, speed);
            App_Speed_Pro();
            break;
        }
        case TASK_SAFE_WAIT_FRAME_UP:
            if (HAL_GetTick() - place_phase_start_ms >= SAFE_FRAME_SETTLE_MS) {
                place_phase_start_ms = HAL_GetTick();
                task_state = TASK_SAFE_FORWARD;
                App_Speed_Set(SAFE_FORWARD_SPEED, SAFE_FORWARD_SPEED);
                App_Speed_Pro();
            }
            break;
        case TASK_SAFE_FORWARD:
            if (HAL_GetTick() - place_phase_start_ms >= SAFE_FORWARD_TIME_MS) {
                App_Speed_Set(0.0f, 0.0f);
                place_phase_start_ms = HAL_GetTick();
                task_state = TASK_SAFE_PAUSE;
            } else {
                App_Speed_Set(SAFE_FORWARD_SPEED, SAFE_FORWARD_SPEED);
                App_Speed_Pro();
            }
            break;
        case TASK_SAFE_PAUSE:
            if (HAL_GetTick() - place_phase_start_ms >= SAFE_PAUSE_TIME_MS) {
                place_phase_start_ms = HAL_GetTick();
                task_state = TASK_SAFE_BACKWARD;
                App_Speed_Set(-SAFE_BACKWARD_SPEED, -SAFE_BACKWARD_SPEED);
                App_Speed_Pro();
            }
            break;
        case TASK_SAFE_BACKWARD:
            if (HAL_GetTick() - place_phase_start_ms >= SAFE_BACKWARD_TIME_MS) {
                App_Task_Start_Followup(&capture_front_view_id, &capture_destination);
            } else {
                App_Speed_Set(-SAFE_BACKWARD_SPEED, -SAFE_BACKWARD_SPEED);
                App_Speed_Pro();
            }
            break;
        case TASK_END:
            break;



    }

}

// 首次搜索返回 1 表示已接近停车并下发落框角度。
uint8_t App_Find(FindMode mode) {
        switch (mode) {
            case FIND_FIRST_GREEN://第一次只寻找绿色单个物块
                return App_Find_First_Pro();

            case FIND_NORMAL://后续寻找
                return App_Find_Pro();
        }

}
/*
 * 从 vision 指向的当前检测帧中，按类别选出中心 X 最接近 target_x 的目标。
 * 横向偏差相同时保留列表靠前的结果。无匹配目标时返回 NULL。
 * 返回值指向原检测列表中的条目，供本轮读取坐标，下一帧更新后列表可能被覆盖。
 */
const AppVisionObject *App_Select_Find_Target(const AppVisionData *vision, uint8_t type, float target_x)
{
    const AppVisionObject *selected = NULL;
    float best_error = 0.0f;

    for (uint8_t i = 0U; i < vision->object_count; ++i) {
        const AppVisionObject *object = &vision->objects[i]; // 当前帧的第 i 个检测条目，用于比较绿块候选。
        if (object->type != type) {
            continue;
        }

        const float error = fabsf(object->cx - target_x);
        if (selected == NULL || error < best_error) {
            selected = object;
            best_error = error;
        }
    }

    return selected;
}

const AppVisionObject *App_Select_First_Green(const AppVisionData *vision)
{
    return App_Select_Find_Target(vision, RESCUE_OBJECT_SUPPLY, X_CENTER);
}

uint8_t App_Find_Target_X_Pro(const AppVisionObject *target, float target_x, float max_x_error) {
    if (target == NULL) {
        App_Speed_Set(20.0f, -20.0f);
        App_Speed_Pro();
        return 0U;
    }
    return App_LinePID_WithTarget_Pro(target->cx, target_x, max_x_error);
}

uint8_t App_Find_Target_XY_Pro(FindState *state, const AppVisionObject *target, float target_x,
                               float target_y, float max_x_error, float max_y_error,
                               float y_kp, float max_base_speed) {
    if (target == NULL) {
        *state = FIND_ROTATE_SEARCH;
        return App_Find_Target_X_Pro(target, target_x, max_x_error);
    }

    if (*state == FIND_ROTATE_SEARCH) {
        *state = FIND_ALIGN;
    }

    if (*state == FIND_ALIGN) {
        if (App_Find_Target_X_Pro(target, target_x, max_x_error) == 1U) {
            *state = FIND_APPROACH;
        }
        return 0U;
    }

    return App_Approach_WithTarget_Pro(target->cx, target->cy, target_x, target_y, max_x_error, max_y_error,
                                      y_kp, max_base_speed);
}

/* 首次找块每轮推进一步，两轴到位停车后下发落框角度。 */
uint8_t App_Find_First_Pro(void) {
    static FindState state = FIND_ROTATE_SEARCH;
    const AppVisionObject *green = App_Select_First_Green(&app_vision);
    if (App_Find_Target_XY_Pro(&state, green, X_CENTER, Y_CENTER, ERR_MAX_X, ERR_MAX_Y,
                               APPROACH_DEFAULT_Y_KP, BLOCK_APPROACH_MAX_SPEED_CM_S) == 1U) {
        App_Servo_SetAngle(&servo_1, SERVO1_FALL);
        return 1U;
    }
    return 0U;
}
uint8_t App_Find_Pro(void) {

}
