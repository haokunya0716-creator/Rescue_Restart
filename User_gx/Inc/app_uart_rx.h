#ifndef APP_UART_RX_H
#define APP_UART_RX_H

#include "usart.h"

#define RESCUE_DEBUG_ENABLE  1U      /* 比赛和测试模式通过 USART1 打印故障。 */
#define RESCUE_RX_TIMEOUT_MS 10000U  /* 每一路独立按最后一个字节计时。 */

typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t byte;
    volatile uint32_t last_byte_ms;
    volatile uint32_t pending_errors;
    volatile uint8_t arm_failed;
    volatile uint8_t silence_reported;
} AppUartRx;

extern AppUartRx camera_rx;
extern AppUartRx imu_rx;

uint8_t App_UartRx_Arm(AppUartRx *rx);
void App_UartRx_ByteSeen(AppUartRx *rx, uint32_t now);
void App_UartRx_HandleError(AppUartRx *rx);
void App_UartRx_TxFailed(AppUartRx *rx);
void App_UartRx_Report(AppUartRx *rx, const char *port_name);
void App_UartRx_ReportChinese(AppUartRx *rx, const char *port_name);

#endif
