/*
* app_button.c
 *
 *  Created on: May 6, 2025
 *      Author: gaoxi
 */

#include "../Inc/app_button.h"
#include "../Inc/button.h"
#include "../Inc/JY901S.h"

#include <stddef.h>

static Button_TypeDef userKey1; // 用户按钮
static Button_TypeDef userKey2;
static Button_TypeDef userKey3;

int key1_flag;
int key2_flag;
int key3_flag;

static float key2_pressed_yaw_deg; // KEY2 消抖确认按下时记录的校准航向，单位度。
static uint8_t key2_pressed_yaw_valid;
static uint8_t key2_press_pending;
static uint8_t key3_press_pending;

static void OnUserKey_Clicked1(uint8_t clicks);
static void OnUserKey_Clicked2(uint8_t clicks);
static void OnUserKey_Clicked3(uint8_t clicks);
static void OnUserKey_Pressed2(void); // 按下时采样航向和记录事件，单击回调负责置启动标志。
static void OnUserKey_Pressed3(void);

//
// @简介：按钮初始化
//
void App_Button_Init(void)
{
    key2_pressed_yaw_valid = 0U;
    key2_press_pending = 0U;
    key3_press_pending = 0U;
    Button_InitTypeDef Button_InitStruct1 = {0};

    Button_InitStruct1.GPIOx = GPIOC;
    Button_InitStruct1.GPIO_Pin = GPIO_PIN_10;

    My_Button_Init(&userKey1, &Button_InitStruct1);

    My_Button_SetClickCb(&userKey1, OnUserKey_Clicked1);
    /////////////////////////////////////////////////
    Button_InitTypeDef Button_InitStruct2 = {0};

    Button_InitStruct2.GPIOx = GPIOC;
    Button_InitStruct2.GPIO_Pin = GPIO_PIN_11;

    My_Button_Init(&userKey2, &Button_InitStruct2);

    My_Button_SetPressCb(&userKey2, OnUserKey_Pressed2);
    My_Button_SetClickCb(&userKey2, OnUserKey_Clicked2);
    //////////////////////////////////////////////////
    Button_InitTypeDef Button_InitStruct3 = {0};

    Button_InitStruct3.GPIOx = GPIOC;
    Button_InitStruct3.GPIO_Pin = GPIO_PIN_9;

    My_Button_Init(&userKey3, &Button_InitStruct3);

    My_Button_SetPressCb(&userKey3, OnUserKey_Pressed3);
    My_Button_SetClickCb(&userKey3, OnUserKey_Clicked3);
}

void App_Button_Proc(void)
{
    My_Button_Proc(&userKey1);
    My_Button_Proc(&userKey2);
    My_Button_Proc(&userKey3);
}

/* KEY2 消抖确认按下时采集校准后的 IMU 航向，并记录按下事件。 */
static void OnUserKey_Pressed2(void)
{
    key2_pressed_yaw_valid = IMU_GetFreshYaw(&key2_pressed_yaw_deg, APP_KEY2_YAW_MAX_AGE_MS);
    if (key2_pressed_yaw_valid == 0U) {
        IMU_GetAnglesCalibrated(NULL, NULL, &key2_pressed_yaw_deg);
    }
    key2_press_pending = 1U;
}

/**
 * @brief 在主循环读取并消费 KEY2 消抖确认的按下事件。
 * @return 自上次读取以来有确认按下返回 1，否则返回 0。
 */
uint8_t App_Button_TakeKey2Press(void)
{
    const uint8_t pressed = key2_press_pending;
    key2_press_pending = 0U;
    return pressed;
}

/**
 * @brief 记录 KEY3 经消抖确认的按下事件。
 */
static void OnUserKey_Pressed3(void)
{
    key3_press_pending = 1U;
}

/**
 * @brief 在主循环读取并消费 KEY3 的按下事件。
 * @return 有待处理的按下事件返回 1，否则返回 0。
 */
uint8_t App_Button_TakeKey3Press(void)
{
    const uint8_t pressed = key3_press_pending;
    key3_press_pending = 0U;
    return pressed;
}

/* 返回最近一次 KEY2 按下时保存的航向，单位度。 */
float App_Button_Key2PressedYaw(void)
{
    return key2_pressed_yaw_deg;
}

/**
 * @brief 查询 KEY2 消抖确认按下时采集的航向能否用于启动。
 * @return 采样时 IMU 角度接收年龄小于 300 ms 返回 1，否则返回 0。
 */
uint8_t App_Button_Key2PressedYawIsValid(void)
{
    return key2_pressed_yaw_valid;
}
//
// @简介：按钮点击的回调函数
//
static void OnUserKey_Clicked1(uint8_t clicks)
{
    if(clicks == 1)
    {
        key1_flag = 1;
    }
}
static void OnUserKey_Clicked2(uint8_t clicks)
{
    if(clicks == 1)
    {
        key2_flag = 1;
    }
}
static void OnUserKey_Clicked3(uint8_t clicks)
{
    if(clicks == 1)
    {
        key3_flag = 1;
    }
}
