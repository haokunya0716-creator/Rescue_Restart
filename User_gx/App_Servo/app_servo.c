//
// Created by gaoxu on 2026/9/26.
//

//控制180度舵机
//此文件默认定时器频率为50Hz  --   20ms
//高电平脉冲的时间0.5ms的话，舵机转到0度，1ms -45度 1.5ms--90度 2ms--135度2.5ms-180度

//当前文件arr+1 = 10000

#include "app_servo.h"

#include <math.h>
#include <stddef.h>

#include "App_Task.h"
#include "tim.h"

Servo_t servo_1;//夹爪舵机
Servo_t servo_2;//摄像头pitch舵机
Servo_t servo_3;//摄像头yaw舵机

static uint32_t Servo_angle_Compute(float angle_target);
/**
 * @brief 初始化前框及摄像头舵机，在开启 PWM 前加载各路目标角。
 * @param front_frame_deg 前框初始角度，单位度，范围 0～180。
 */
void App_Servo_Init(float front_frame_deg) {
    servo_1.htim = &htim5;
    servo_1.Channel = TIM_CHANNEL_1;

    servo_2.htim = &htim5;
    servo_2.Channel = TIM_CHANNEL_2;

    servo_3.htim = &htim5;
    servo_3.Channel = TIM_CHANNEL_3;

    /* 先加载各路初始脉宽，再开启输出，避免先输出零脉宽。 */
    App_Servo_SetAngle(&servo_1, front_frame_deg);
    App_Servo_SetAngle(&servo_2, SERVO2_FIND);
    App_Servo_SetAngle(&servo_3, BASIC_SERVO_3_DEG);
    HAL_TIM_PWM_Start(servo_1.htim, servo_1.Channel);
    HAL_TIM_PWM_Start(servo_2.htim, servo_2.Channel);
    HAL_TIM_PWM_Start(servo_3.htim, servo_3.Channel);
}

//
// @简介：设置舵机角度，并保存本次有效的设定值，供 OLED 和运行逻辑读取。
// @说明：先限幅再计算脉宽，保证保存的角度与 PWM 使用的角度一致。
//
void App_Servo_SetAngle(Servo_t *servo, float angle) {
    uint32_t ccr;

    if (servo == NULL || servo->htim == NULL ||
        servo->htim->Instance == NULL ||
        !IS_TIM_CCX_INSTANCE(servo->htim->Instance, servo->Channel) ||
        !isfinite(angle)) {
        return;
    }

    if (angle > 180.0f) {
        angle = 180.0f;
    }
    if (angle < 0.0f) {
        angle = 0.0f;
    }

    ccr = Servo_angle_Compute(angle);
    __HAL_TIM_SET_COMPARE(servo->htim, servo->Channel, ccr);
    servo->Angle = angle; // 保存与实际写入 PWM 一致的目标角。
}

static uint32_t Servo_angle_Compute(float angle_target) {
    // 调用前已完成 0～180° 限幅。
    // TIM5计数频率为500kHz，每个计数为2us
    // 500us对应250，2500us对应1250
    return 250U + (uint32_t)(angle_target * 1000.0f / 180.0f);
}
