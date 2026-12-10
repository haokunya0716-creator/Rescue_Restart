#ifndef RESCUE_SIM_TIM_H
#define RESCUE_SIM_TIM_H
#include "main.h"

/* The servo implementation still calculates and stores its real angle.
 * Only the timer writes are replaced in the simulator. */
extern TIM_HandleTypeDef htim5;
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define TIM_CHANNEL_3 8U
#define IS_TIM_CCX_INSTANCE(instance, channel) \
    ((instance) != 0 && ((channel) == TIM_CHANNEL_1 || \
                         (channel) == TIM_CHANNEL_2 || \
                         (channel) == TIM_CHANNEL_3))
#define __HAL_TIM_SET_COMPARE(handle, channel, compare) \
    ((void)(handle), (void)(channel), (void)(compare))

static inline void HAL_TIM_PWM_Start(TIM_HandleTypeDef *handle, uint32_t channel)
{
    (void)handle;
    (void)channel;
}
#endif
