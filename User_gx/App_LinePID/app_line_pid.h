//
// Created by gaoxu on 2026/10/17.
//

#ifndef INTELLIGENT_RESCUE_APP_LINE_PID_H
#define INTELLIGENT_RESCUE_APP_LINE_PID_H

#include "main.h"

#define X_CENTER 650.0f//视野中，中心坐标对应的x
#define Y_CENTER 600.0f//视野中，物块在框中对应的y

#define ERR_MAX_X 60.0f // 对准时 X 允许的最大偏差，单位为像素
#define ERR_MAX_Y 40.0f // 靠近时 Y 允许的最大偏差，单位为像素
#define APPROACH_DEFAULT_Y_KP 0.15f // 物块和旧版红区测试的 Y 比例系数，单位 (cm/s)/px。
#define BLOCK_APPROACH_MAX_SPEED_CM_S 60.0f // 物块靠近的前后基础速度上限。
#define LINE_PID_SPEED_COMP_CM_S 3.0f // 视觉 X/Y 非零速度的死区补偿量，单位 cm/s。

void App_PID_Init(void);

/* 清除视觉 PID 的采样历史，保留目标 X、系数和限幅。 */
void App_LinePID_Reset(void);

/* 初始化后传入有效的中心 X 坐标。0 表示继续调用，1 表示对准并停车。 */
uint8_t App_LinePID_Pro(uint16_t object_cx);

/* 使用指定的 X 误差上限原地对准，误差单位为 px。1 表示到位停车。 */
uint8_t App_LinePID_WithTolerance_Pro(uint16_t object_cx, float max_x_error);

/* 使用指定的 X 目标和容差原地对准，单位均为 px。1 表示到位停车。 */
uint8_t App_LinePID_WithTarget_Pro(uint16_t object_cx, float target_x, float max_x_error);

/* 原地对准后传入同一物块的中心 X、Y。两轴到位并停车时返回 1。 */
uint8_t App_Approach_Pro(uint16_t object_cx, uint16_t object_cy);

/* 使用指定的 Y 目标和 X、Y 双向误差上限靠近，单位均为 px。1 表示两轴到位停车。 */
uint8_t App_Approach_WithTolerance_Pro(uint16_t object_cx, uint16_t object_cy, float target_y,
                                     float max_x_error, float max_y_error);

/* 按指定的目标、容差（px）、Y 比例系数和基础速度上限（cm/s）靠近。1 表示两轴到位停车。 */
uint8_t App_Approach_WithTarget_Pro(uint16_t object_cx, uint16_t object_cy, float target_x, float target_y,
                                  float max_x_error, float max_y_error, float y_kp, float max_base_speed);

/* 用共用 X PID 计算并补偿控制量，单位为 cm/s。检测中心在目标右侧时结果为正。 */
float App_LinePID_XCorrection(uint16_t object_cx, float target_cx);

#endif //INTELLIGENT_RESCUE_APP_LINE_PID_H
