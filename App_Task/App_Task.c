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
#define MESS_UP_FIRST_SPEED_CM_S 60.0f // 打乱第一段前进和倒车的两轮目标速度绝对值，单位 cm/s。
#define MESS_UP_SWEEP_SPEED_CM_S 80.0f // 打乱左转后第二段前进和倒车的两轮目标速度绝对值，单位 cm/s。
#define MESS_UP_FIRST_FORWARD_MS 3053U // 对准物块后，打乱第一段前进的持续时间，单位 ms。
#define MESS_UP_FIRST_REVERSE_MS 500U // 打乱第一段前进后，倒车到开始左转的持续时间，单位 ms。
#define MESS_UP_SECOND_FORWARD_MS 500U // 打乱左转到位后，第二段前进的持续时间，单位 ms。
#define MESS_UP_SECOND_REVERSE_MS 1000U // 打乱第二段倒车到停车的持续时间，单位 ms。
#define MESS_UP_LEFT_TURN_DEG 90.0f // 两段打乱动作之间，相对当前车头的左转目标角，单位度。
#define MESS_UP_TURN_TOL_DEG 2.5f // 打乱左转的双向到位容差，单位度，含边界。
#define MESS_UP_TURN_MIN_SPEED_CM_S 2.0f // 打乱左转超出容差时，单轮转向目标速度的最小绝对值，单位 cm/s。

#define CHECK_MAX_FRAMES 10U
#define CHECK_REQUIRED_FRAMES 5U // 单绿通过和多物品失败各自需要的帧数。
#define FRONT_SERVO_SETTLE_MS 500U // 放置前镜头偏航回正的稳定等待时间，单位 ms。
#define SAFE_PLACE_FRONT_VIEW_ID 3U // 最终转向且镜头回正后，请求的放置正视视角编号。
#define SAFE_PLACE_Y_PX 340.0f // 放置前正视红区检测框中心 cy 的目标值，单位 px。
#define SAFE_PLACE_Y_TOL_PX 30.0f // 放置前 cy 偏离目标 Y 的双向容差，单位 px，含边界。
#define SAFE_FRAME_SETTLE_MS 500U // 放置位置对准并抬框后，停车等待前框动作的时间，单位 ms。
#define SAFE_FORWARD_TIME_MS 1000U // 抬框等待结束后，放置前行的持续时间，单位 ms。
#define SAFE_FORWARD_SPEED 30.0f // 放置前按 Y 修正及抬框后定时前进的两轮目标速度绝对值，单位 cm/s。
#define SAFE_PAUSE_TIME_MS 700U // 放置后前进结束到开始后退之间的停车时间，单位 ms。
#define SAFE_BACKWARD_TIME_MS 2000U // 放置后停车间隔结束到退回停车的持续时间，单位 ms。
#define SAFE_BACKWARD_SPEED 40.0f // 放置后定时后退的两轮目标速度绝对值，单位 cm/s。

static TaskState task_state = TASK_WAIT_START; // 上电先等 KEY2 单击，之后由 App_Task_Pro() 推进任务。

static float start_yaw_deg; // 本次启动按下 KEY2 时记录的校准航向，单位度，作为场地方向的基准。
static uint32_t forward_start_ms; // 起步直行的起点，单位 ms。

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

    App_Servo_Init(front_frame_deg);
    App_Button_Init();

}

/**
 * @brief 按多物品失败、单绿通过、普通失败的顺序判断已完成的复检。
 * @param qualified_frames 框内只有一块普通绿块的有效帧数。
 * @param multi_item_frames 框内至少有两块比赛物块的有效帧数。
 * @return 多物品失败、通过或普通失败。
 */
static FirstCheckResult App_Check_First_Result(uint8_t qualified_frames, uint8_t multi_item_frames) {
    if (multi_item_frames >= CHECK_REQUIRED_FRAMES) {
        return FIRST_CHECK_FAILED_MULTI_ITEM;
    }
    return qualified_frames >= CHECK_REQUIRED_FRAMES ? FIRST_CHECK_PASSED : FIRST_CHECK_FAILED;
}

/**
 * @brief 落框停车后推进首次复检，优先判断框内多物品的累计结果。
 * @param front_view_id 抓块时的视角编号，复检期间只使用同编号完整新帧。
 * @return 返回等待、通过或失败。终态会清除内部阶段，供下次落框复检。
 */
FirstCheckResult App_Check_First_Pro(uint16_t front_view_id) {
    static enum { CHECK_IDLE, CHECK_WAIT_SERVO, CHECK_COLLECT } stage = CHECK_IDLE;
    static uint32_t stage_start_ms; // 本阶段起点，先用于舵机等待，再用于收帧。
    static uint16_t frame_ids[CHECK_MAX_FRAMES]; // 只有前 frame_count 项是本轮已统计的帧号。
    static uint8_t frame_count;   // 本轮已统计的不同有效帧数，合格和不合格的帧都计入。
    static uint8_t qualified_frame_count; // 本轮累计合格的有效帧数。
    static uint8_t multi_item_frame_count; // 本轮框内至少有两块比赛物块的有效帧数。

    if (stage == CHECK_IDLE) {
        // 每次进入复检只下发一次角度。帧数清零后，下轮只会读取本次记录的帧号。
        App_Servo_SetAngle(&servo_2, SERVO2_CHECK);
        stage_start_ms = HAL_GetTick();
        frame_count = 0U;
        qualified_frame_count = 0U;
        multi_item_frame_count = 0U;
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
        return App_Check_First_Result(qualified_frame_count, multi_item_frame_count);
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

    uint8_t item_count = 0U;  // 当前帧前框内的物品总数，场地标记和框外检测跳过。
    uint8_t green_count = 0U; // 当前帧前框内的普通绿块数，是 item_count 的一部分。
    uint8_t block_count = 0U; // 四类比赛物块的数量，用于多物品判定。
    for (uint8_t i = 0U; i < scene.object_count; ++i) {
        const RescueObject *object = &scene.objects[i]; // 当前检测条目，使用它的类型和中心坐标。
        if (object->cx < CHECK_MIN_X || object->cx > CHECK_MAX_X ||
            object->cy < CHECK_MIN_Y || object->cy > CHECK_MAX_Y) {
            continue;
        }

        // 安全区、出发区及分割线是场地标记，不计入框内物品。
        if ((object->type >= RESCUE_OBJECT_RED_SAFE_ZONE && object->type <= RESCUE_OBJECT_SAFE_ZONE_DIVIDER) ||
            (object->type >= RESCUE_OBJECT_RED_SUPPLY_ZONE && object->type <= RESCUE_OBJECT_BLUE_CASUALTY_ZONE)) {
            continue;
        }

        ++item_count;
        if (object->type >= RESCUE_OBJECT_SUPPLY && object->type <= RESCUE_OBJECT_DANGER) {
            ++block_count;
        }
        if (object->type == RESCUE_OBJECT_SUPPLY) {
            ++green_count;
        }
    }

    frame_ids[frame_count++] = scene.frame_id;
    if (item_count == 1U && green_count == 1U) {
        ++qualified_frame_count;
    }
    if (block_count >= 2U) {
        ++multi_item_frame_count;
    }
    const uint8_t remaining_frames = CHECK_MAX_FRAMES - frame_count;
    // 只在剩余帧已不足以触发多物品失败时提前通过。
    if (multi_item_frame_count >= CHECK_REQUIRED_FRAMES || remaining_frames == 0U ||
        (qualified_frame_count >= CHECK_REQUIRED_FRAMES &&
         multi_item_frame_count + remaining_frames < CHECK_REQUIRED_FRAMES)) {
        stage = CHECK_IDLE;
        return App_Check_First_Result(qualified_frame_count, multi_item_frame_count);
    }
    return FIRST_CHECK_PENDING;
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
 * @brief 计算同帧区外物块的中心 X 中位数，供初始打乱前原地对准。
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
        [TASK_MESS_UP] = "进入初始打乱阶段",
        [TASK_MESS_UP_ALL] = "复检失败，执行恢复动作",
        [TASK_SAFE_WAIT_FRAME_UP] = "抬框等待",
        [TASK_RESTORE_FRONT_VIEW] = "摄像头回正",
        [TASK_SAFE_FORWARD] = "抬框后定时前进",
        [TASK_SAFE_TURN_OPPOSITE] = "安全区目标对准完成，转向",
        [TASK_SAFE_WAIT_PLACE_VIEW] = "等待放置正视画面",
        [TASK_SAFE_APPROACH_PLACE] = "按红区Y前后对准",
        [TASK_SAFE_PAUSE] = "前进结束，停车等待",
        [TASK_SAFE_BACKWARD] = "放置后定时后退",
    };
    static int last_logged_state = -1; // 保存上一次打印的状态。-1 表示开机后还没有打印过。
    static enum {
        MESS_UP_ALIGN_BLOCKS,
        MESS_UP_FIRST_FORWARD,
        MESS_UP_FIRST_REVERSE,
        MESS_UP_TURN_LEFT,
        MESS_UP_SECOND_FORWARD,
        MESS_UP_SECOND_REVERSE
    } mess_up_phase;
    static uint32_t mess_up_phase_start_ms; // 当前打乱定时动作的起点，单位 ms。
    static uint32_t capture_front_ready_ms; // 复检通过后镜头回正稳定时刻，单位 ms。
    static uint32_t place_front_servo_start_ms;
    static uint32_t place_front_view_sent_ms;
    static uint8_t place_front_view_sent;
    static uint32_t place_phase_start_ms; // 抬框等待、前进、停车或后退的当前阶段起点。

    // 第一次调用和进入新状态时各打印一次，同一状态内不重复打印。
    if ((int)task_state != last_logged_state) {
        last_logged_state = (int)task_state;
        App_USART1_Printf("[任务] %s\n", state_messages[task_state]);
    }

    switch (task_state) {
        case TASK_WAIT_START:
            if (App_Button_TakeKey2Press() != 0U) {
                App_Servo_SetAngle(&servo_1, SERVO1_FALL);
            }
            // 确认本次 KEY2 单击，读取按下时记录的场地基准航向。
            if (key2_flag == 1) {
                key2_flag = 0;
                start_yaw_deg = App_Button_Key2PressedYaw();
                task_state = TASK_TURN_45;//接下来右转

                Set_Angle_SP(45.0f);//设置目标角度
            }
            break;
        case TASK_TURN_45 :
            //进行角度闭环，完成转向逻辑后进行下一步直行
            if (App_Angle_Pro() == 1) {
                forward_start_ms = HAL_GetTick();//计时，方便下一步定时任务
                task_state = TASK_FORWARD;
            }
            break;
        case TASK_FORWARD: {
            // 起步直行沿用转向设定的 +45° 航向。
            const uint32_t elapsed_ms = HAL_GetTick() - forward_start_ms;
            if (elapsed_ms >= TASK_FORWARD_TIME) {
                App_Speed_Set(0.0f, 0.0f);
                task_state = TASK_MESS_UP;
                mess_up_phase = MESS_UP_ALIGN_BLOCKS;
            } else {
                App_Heading_Pro(START_FORWARD_SPEED_CM_S);
            }
            break;
        }
        case TASK_MESS_UP: {
            const uint32_t now_ms = HAL_GetTick();
            const uint32_t elapsed_ms = now_ms - mess_up_phase_start_ms;
            switch (mess_up_phase) {
                case MESS_UP_ALIGN_BLOCKS: {
                    RescueScene scene;
                    uint16_t median_x;
                    if (Rescue_Usart2_GetScene(&scene) == 0U || App_Get_Block_Median_X(&scene, &median_x) == 0U) {
                        App_Find_Target_X_Pro(NULL, X_CENTER, ERR_MAX_X);
                    } else if (App_LinePID_Pro(median_x) == 1U) {
                        mess_up_phase_start_ms = HAL_GetTick();
                        mess_up_phase = MESS_UP_FIRST_FORWARD;
                        App_Speed_Set(MESS_UP_FIRST_SPEED_CM_S, MESS_UP_FIRST_SPEED_CM_S);
                        App_Speed_Pro();
                    }
                    break;
                }
                case MESS_UP_FIRST_FORWARD:
                    if (elapsed_ms >= MESS_UP_FIRST_FORWARD_MS) {
                        mess_up_phase_start_ms = now_ms;
                        mess_up_phase = MESS_UP_FIRST_REVERSE;
                        App_Speed_Set(-MESS_UP_FIRST_SPEED_CM_S, -MESS_UP_FIRST_SPEED_CM_S);
                    } else {
                        App_Speed_Set(MESS_UP_FIRST_SPEED_CM_S, MESS_UP_FIRST_SPEED_CM_S);
                    }
                    App_Speed_Pro();
                    break;
                case MESS_UP_FIRST_REVERSE:
                    if (elapsed_ms >= MESS_UP_FIRST_REVERSE_MS) {
                        App_Speed_Set(0.0f, 0.0f);
                        Set_Angle_SP(MESS_UP_LEFT_TURN_DEG);
                        mess_up_phase = MESS_UP_TURN_LEFT;
                    } else {
                        App_Speed_Set(-MESS_UP_FIRST_SPEED_CM_S, -MESS_UP_FIRST_SPEED_CM_S);
                        App_Speed_Pro();
                    }
                    break;
                case MESS_UP_TURN_LEFT:
                    App_Angle_Pro_Limited(MESS_UP_TURN_TOL_DEG, MESS_UP_TURN_MIN_SPEED_CM_S);
                    if (motor_angle_done == 1U) {
                        mess_up_phase_start_ms = HAL_GetTick();
                        mess_up_phase = MESS_UP_SECOND_FORWARD;
                        App_Speed_Set(MESS_UP_SWEEP_SPEED_CM_S, MESS_UP_SWEEP_SPEED_CM_S);
                    }
                    break;
                case MESS_UP_SECOND_FORWARD:
                    if (elapsed_ms >= MESS_UP_SECOND_FORWARD_MS) {
                        mess_up_phase_start_ms = now_ms;
                        mess_up_phase = MESS_UP_SECOND_REVERSE;
                        App_Speed_Set(-MESS_UP_SWEEP_SPEED_CM_S, -MESS_UP_SWEEP_SPEED_CM_S);
                    } else {
                        App_Speed_Set(MESS_UP_SWEEP_SPEED_CM_S, MESS_UP_SWEEP_SPEED_CM_S);
                    }
                    App_Speed_Pro();
                    break;
                case MESS_UP_SECOND_REVERSE:
                    if (elapsed_ms >= MESS_UP_SECOND_REVERSE_MS) {
                        App_Speed_Set(0.0f, 0.0f);
                        App_Green_Capture_Start();
                        task_state = TASK_FIND_FIVE_FIRST;
                    } else {
                        App_Speed_Set(-MESS_UP_SWEEP_SPEED_CM_S, -MESS_UP_SWEEP_SPEED_CM_S);
                        App_Speed_Pro();
                    }
                    break;
            }
            break;
        }
        case TASK_FIND_FIVE_FIRST:
        case TASK_CHECK_FIRST:
        case TASK_MESS_UP_ALL:
        case TASK_RESTORE_FRONT_VIEW:
            switch (App_Green_Capture_Pro(&capture_front_ready_ms)) {
                case GREEN_SELECT_TEST_CHECK:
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

        case TASK_CHECK://后续捕捉到物块复检

            break;
        case TASK_FIND_SAFE_SUPPLIES:
        case TASK_FIND_SAFE_INJURED: {
            const float side_target_x = task_state == TASK_FIND_SAFE_SUPPLIES
                ? SAFE_ANGLE_X_CENTER : SAFE_ANGLE_X_CENTER_R;
            if (App_Align_Safe_Pro(start_yaw_deg, SAFE_ALIGN_TARGET_TYPE, GREEN_CAPTURE_FRONT_VIEW_ID,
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
        case TASK_SAFE_WAIT_PLACE_VIEW:
            if (HAL_GetTick() - place_front_servo_start_ms < FRONT_SERVO_SETTLE_MS) {
                break;
            }
            if (place_front_view_sent != 0U && App_Place_Front_View_Ready(place_front_view_sent_ms) != 0U) {
                task_state = TASK_SAFE_APPROACH_PLACE;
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
                App_Speed_Set(0.0f, 0.0f);
                task_state = TASK_END;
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
