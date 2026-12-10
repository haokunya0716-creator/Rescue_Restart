#ifndef RESCUE_APP_MANUAL_H
#define RESCUE_APP_MANUAL_H

/* USART1 中断只接收控制帧，主循环统一更新执行器。 */
void App_Manual_RxCallback(void);
void App_Manual_ErrorCallback(void);
void App_Manual_Process(void);

#endif
