#ifndef RESCUE_SIM_USART_H
#define RESCUE_SIM_USART_H
#include "main.h"

/* Board declarations used by firmware sources. The host injects vision
 * scenes through the protocol adapter instead of a physical USART. */
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart6;
#endif
