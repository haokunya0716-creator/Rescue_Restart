#include "app_uart_rx.h"

#include "app_usart.h"

/* 低位保留 HAL_UART_ERROR_* 原因。 */
#define RX_ARM_FAILED (1UL << 16)
#define TX_FAILED     (1UL << 17)
#define RX_SILENT     (1UL << 18)

AppUartRx camera_rx = {.uart = &huart2};
AppUartRx imu_rx = {.uart = &huart3};

uint8_t App_UartRx_Arm(AppUartRx *rx)
{
    if (rx->uart->RxState == HAL_UART_STATE_BUSY_RX) {
        return 1U;
    }
    /* 保护主循环重试与接收中断对同一个 HAL 句柄的操作。 */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (rx->uart->RxState != HAL_UART_STATE_BUSY_RX) {
        if (HAL_UART_Receive_IT(rx->uart, &rx->byte, 1U) == HAL_OK) {
            rx->arm_failed = 0U;
        } else {
            if (!rx->arm_failed) {
                rx->pending_errors |= RX_ARM_FAILED;
            }
            rx->arm_failed = 1U;
        }
    }
    const uint8_t active = (rx->uart->RxState == HAL_UART_STATE_BUSY_RX);
    __set_PRIMASK(mask);
    return active;
}

void App_UartRx_ByteSeen(AppUartRx *rx, uint32_t now)
{
    rx->last_byte_ms = now;
    rx->silence_reported = 0U;
}

void App_UartRx_HandleError(AppUartRx *rx)
{
    /* HAL 重新挂接收时会清 ErrorCode，先保留原因。 */
    rx->pending_errors |= rx->uart->ErrorCode;
    const uint32_t sr = rx->uart->Instance->SR;
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        /* F407 需要顺序读 SR、DR。即使 RXNE 已清零，也必须清残留 ORE。 */
        __HAL_UART_CLEAR_OREFLAG(rx->uart);
        if (sr & USART_SR_RXNE) {
            App_UartRx_ByteSeen(rx, HAL_GetTick());
        }
    }
    (void)App_UartRx_Arm(rx);
}

void App_UartRx_TxFailed(AppUartRx *rx)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    rx->pending_errors |= TX_FAILED;
    __set_PRIMASK(mask);
}

/**
 * @brief 取走待报告的串口故障标志，并检查接收静默。
 * @param rx 已初始化且启动接收计时的串口。
 * @return 本轮应报告的故障位集合，0 表示没有新故障。
 */
static uint32_t App_UartRx_TakeReport(AppUartRx *rx)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t errors = rx->pending_errors;
    rx->pending_errors = 0U;
    if (!rx->silence_reported && HAL_GetTick() - rx->last_byte_ms >= RESCUE_RX_TIMEOUT_MS) {
        errors |= RX_SILENT;
        rx->silence_reported = 1U;
    }
    __set_PRIMASK(mask);
    return errors;
}

void App_UartRx_Report(AppUartRx *rx, const char *port_name)
{
    const uint32_t errors = App_UartRx_TakeReport(rx);
    if (errors) {
        App_USART1_Printf("usart_error %s%s%s%s%s%s%s%s\r\n", port_name,
                          errors & HAL_UART_ERROR_ORE ? " rx_overrun" : "",
                          errors & HAL_UART_ERROR_FE  ? " rx_framing" : "",
                          errors & HAL_UART_ERROR_NE  ? " rx_noise" : "",
                          errors & HAL_UART_ERROR_PE  ? " rx_parity" : "",
                          errors & RX_ARM_FAILED      ? " rx_start_failed" : "",
                          errors & TX_FAILED          ? " tx_failed" : "",
                          errors & RX_SILENT          ? " no_rx_10s" : "");
    }
}

/**
 * @brief 在 USART1 为 VIO 测试逐行输出串口故障的中文原因。
 * @param rx 已初始化且启动接收计时的串口。
 * @param port_name 故障串口名称，如 USART2。
 */
void App_UartRx_ReportChinese(AppUartRx *rx, const char *port_name)
{
    static const struct {
        uint32_t flag;
        const char *reason;
    } reasons[] = {
        {HAL_UART_ERROR_ORE, "接收溢出"},
        {HAL_UART_ERROR_FE, "帧格式错误"},
        {HAL_UART_ERROR_NE, "接收线路噪声"},
        {HAL_UART_ERROR_PE, "奇偶校验错误"},
        {RX_ARM_FAILED, "启动接收失败"},
        {TX_FAILED, "发送失败"},
        {RX_SILENT, "连续十秒未收到字节"}
    };
    const uint32_t errors = App_UartRx_TakeReport(rx);
    for (size_t i = 0U; i < sizeof(reasons) / sizeof(reasons[0]); ++i) {
        if ((errors & reasons[i].flag) != 0U) {
            App_USART1_Printf("%s %s\r\n", port_name, reasons[i].reason);
        }
    }
}
