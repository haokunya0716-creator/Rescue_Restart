/*
* app_button.h
 *
 *  Created on: May 6, 2025
 *      Author: gaoxi
 */

#ifndef INC_APP_BUTTON_H_
#define INC_APP_BUTTON_H_


/* 对应按键单击时置 1，由调用者读取和清零。 */
extern int key1_flag;
extern int key2_flag;
extern int key3_flag;

#include "main.h"

void App_Button_Init(void);
void App_Button_Proc(void);
uint8_t App_Button_TakeKey2Press(void);

/* 返回最近一次 KEY2 消抖确认按下时采集的校准航向，单位为度。确认单击后读取。 */
float App_Button_Key2PressedYaw(void);


#endif /* INC_APP_BUTTON_H_ */
