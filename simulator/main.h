#ifndef RESCUE_SIM_MAIN_H
#define RESCUE_SIM_MAIN_H
#include <stdint.h>
typedef struct { void *Instance; } TIM_HandleTypeDef;
typedef struct { int unused; } UART_HandleTypeDef;
uint32_t HAL_GetTick(void);
#endif

