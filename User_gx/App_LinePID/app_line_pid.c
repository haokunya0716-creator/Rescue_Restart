//
// Created by gaoxu on 2026/10/17.
//

#include "app_line_pid.h"
#include "app_speed.h"
#include "pid.h"
#include "task.h"

#include <math.h>

static PID_TypeDef line_pid; /**< 保存 PID 配置、目标 X 和采样历史。 */

void App_PID_Init(void) {
    PID_Init(&line_pid, 0.1f, 0, 0);
    PID_ChangeSP(&line_pid,X_CENTER);
    PID_LimitConfig(&line_pid,80.0f,-80.0f);
}

void App_LinePID_Reset(void)
{
    PID_Reset(&line_pid);
}

/**
 * @brief 按非零速度的方向叠加视觉对准死区补偿。
 * @param speed 补偿前的有符号速度，单位 cm/s。
 * @return 补偿后的速度，单位 cm/s。零速度返回零，结果由调用方限幅。
 */
static float App_LinePID_CompensateSpeed(float speed) {
    if (speed == 0.0f) {
        return 0.0f;
    }
    return speed + copysignf(LINE_PID_SPEED_COMP_CM_S, speed);
}

/*
 * 使用共用 X PID 的系数，补偿后按 X 环限幅。object_cx 为实测 X，target_cx 为目标 X，单位均为 px。
 * 返回带方向的控制量，单位 cm/s。实测 X 大于目标 X 时为正。
 */
float App_LinePID_XCorrection(uint16_t object_cx, float target_cx) {
    PID_ChangeSP(&line_pid, target_cx);
    const float output = App_LinePID_CompensateSpeed(PID_Compute(&line_pid, object_cx));
    return -fmaxf(line_pid.LowerLimit, fminf(output, line_pid.UpperLimit));
}

/* 沿用物块的 X 容差。object_cx 为中心 X，返回 1 表示已停车。 */
uint8_t App_LinePID_Pro(uint16_t object_cx) {
    return App_LinePID_WithTolerance_Pro(object_cx, ERR_MAX_X);
}

uint8_t App_LinePID_WithTolerance_Pro(uint16_t object_cx, float max_x_error) {
    return App_LinePID_WithTarget_Pro(object_cx, X_CENTER, max_x_error);
}

uint8_t App_LinePID_WithTarget_Pro(uint16_t object_cx, float target_x, float max_x_error) {
    PERIODIC_START(LINE_PID, 15)
        if (fabsf(target_x - object_cx) <= max_x_error) {
            App_Speed_Set(0.0f, 0.0f);
            App_LinePID_Reset();
            return 1U;
        }

        const float turn_speed = App_LinePID_XCorrection(object_cx, target_x); // 原地转向的单轮目标速度，单位 cm/s。
        App_Speed_Set(turn_speed, -turn_speed);
    PERIODIC_END

    App_Speed_Pro();
    return 0U;
}

/* 沿用物块的 Y 目标和 X、Y 容差。object_cx、object_cy 为中心坐标，返回 1 表示已停车。 */
uint8_t App_Approach_Pro(uint16_t object_cx, uint16_t object_cy) {
    return App_Approach_WithTolerance_Pro(object_cx, object_cy, Y_CENTER, ERR_MAX_X, ERR_MAX_Y);
}

uint8_t App_Approach_WithTolerance_Pro(uint16_t object_cx, uint16_t object_cy, float target_y,
                                     float max_x_error, float max_y_error) {
    return App_Approach_WithTarget_Pro(object_cx, object_cy, X_CENTER, target_y, max_x_error, max_y_error,
                                      APPROACH_DEFAULT_Y_KP, BLOCK_APPROACH_MAX_SPEED_CM_S);
}

/**
 * @brief 按有符号 Y 偏差与 X 差速更新一组左右轮目标。
 * @param object_cx 当前检测框中心 X，单位 px。
 * @param object_cy 当前检测框中心 Y，单位 px。
 * @param target_x 目标 X，单位 px。
 * @param target_y 目标 Y，单位 px。
 * @param max_x_error X 到位容差，单位 px，含边界。
 * @param max_y_error Y 到位容差，单位 px，含边界。
 * @param y_kp Y 比例系数，单位 (cm/s)/px。
 * @param max_base_speed 前进和倒车的基础速度上限，单位 cm/s。
 * @return 两轴到位并停车返回 1，已更新运动目标返回 0。
 */
static uint8_t App_Approach_Update(uint16_t object_cx, uint16_t object_cy, float target_x,
                                   float target_y, float max_x_error, float max_y_error,
                                   float y_kp, float max_base_speed) {
    const float y_error = target_y - object_cy;
    const uint8_t x_aligned = fabsf(target_x - object_cx) <= max_x_error;
    const uint8_t y_aligned = fabsf(y_error) <= max_y_error;
    if (x_aligned && y_aligned) {
        App_Speed_Set(0.0f, 0.0f);
        App_LinePID_Reset();
        return 1U;
    }

    float speed = 0.0f;
    if (!y_aligned) {
        const float compensated_speed = App_LinePID_CompensateSpeed(y_kp * y_error);
        speed = fmaxf(-max_base_speed, fminf(compensated_speed, max_base_speed));
    }
    float turn_speed = 0.0f;
    if (x_aligned) {
        App_LinePID_Reset();
    } else {
        turn_speed = App_LinePID_XCorrection(object_cx, target_x);
    }
    if (speed != 0.0f) {
        const float turn_limit = 0.3f * fabsf(speed);
        turn_speed = fmaxf(-turn_limit, fminf(turn_speed, turn_limit));
    }

    App_Speed_Set(speed + turn_speed, speed - turn_speed);
    return 0U;
}

uint8_t App_Approach_WithTarget_Pro(uint16_t object_cx, uint16_t object_cy, float target_x, float target_y,
                                  float max_x_error, float max_y_error, float y_kp, float max_base_speed) {
    PERIODIC_START(APPROACH_PID, 15)
        if (App_Approach_Update(object_cx, object_cy, target_x, target_y, max_x_error, max_y_error,
                                 y_kp, max_base_speed) != 0U) {
            return 1U;
        }
    PERIODIC_END

    App_Speed_Pro();
    return 0U;
}
