#include "rescue_usart2.h"

#include "app_uart_rx.h"

#define RESCUE_RX_QUEUE_SIZE        4U
#define RESCUE_INTERBYTE_TIMEOUT_MS 20U
#define RESCUE_UART_TX_TIMEOUT_MS   30U

AppVisionData app_vision;

typedef struct {
    RescueFrame frame;
    uint32_t received_ms;
} RescueReceivedFrame;

static RescueParser parser;
static RescueReceivedFrame queue[RESCUE_RX_QUEUE_SIZE];
static volatile uint8_t head;
static volatile uint8_t tail;
static volatile uint8_t count;
static volatile uint32_t dropped_count;
static volatile uint32_t parse_error_count;
static uint32_t bad_data_count;
static uint32_t last_link_ms;
static uint8_t link_seen;
static RescueScene latest_scene;
static uint8_t scene_seen;
static uint8_t tx_sequence;
static uint32_t route_req;
static uint8_t route_command;
static uint8_t route_pending;
static union {
    RescueRouteReply reply;
    RescueRouteReview review;
} route_response;

uint8_t Rescue_Usart2_Start(void)
{
    if (huart2.RxState == HAL_UART_STATE_BUSY_RX) {
        return 1U;
    }
    Rescue_ParserInit(&parser);
    head = 0U;
    tail = 0U;
    count = 0U;
    dropped_count = 0U;
    parse_error_count = 0U;
    bad_data_count = 0U;
    link_seen = 0U;
    scene_seen = 0U;
    tx_sequence = 0U;
    Rescue_Usart2_ExpectRouteResponse(0U, 0U);
    camera_rx.last_byte_ms = HAL_GetTick();
    last_link_ms = camera_rx.last_byte_ms;
    return App_UartRx_Arm(&camera_rx);
}

/* 只在主循环发送；数据流无需逐帧 ACK 或重发。 */
uint8_t Rescue_Usart2_SendFrame(const RescueFrame *frame)
{
    uint8_t bytes[RESCUE_MAX_FRAME_SIZE];
    size_t length = Rescue_Encode(frame, bytes, sizeof(bytes));

    if (length == 0U) {
        return 0U;
    }
    if (HAL_UART_Transmit(&huart2, bytes, (uint16_t)length,
                          RESCUE_UART_TX_TIMEOUT_MS) != HAL_OK) {
        App_UartRx_TxFailed(&camera_rx);
        return 0U;
    }
    return 1U;
}

uint8_t Rescue_Usart2_SendViewContext(uint16_t view_id, int16_t yaw_deci_deg)
{
    static RescueFrame frame;

    /* 0 留给尚未设置视角；角度相对车头，正值向左，不是 PWM 绝对角。 */
    if (view_id == 0U || yaw_deci_deg < -1800 || yaw_deci_deg > 1800) {
        return 0U;
    }
    frame.command = RESCUE_CMD_VIEW_CONTEXT;
    frame.sequence = tx_sequence++;
    frame.length = 4U;
    Rescue_WriteU16(frame.payload, view_id);
    Rescue_WriteI16(frame.payload + 2, yaw_deci_deg);
    return Rescue_Usart2_SendFrame(&frame);
}

/**
 * @brief 从主循环通过 USART2 发送一次路线请求。
 * @param req 非零请求号，传输重发时沿用原值。
 * @param zone 目标半区，十进制 10 至 13。
 * @return 1 表示已发送，0 表示参数或发送失败。
 */
uint8_t Rescue_Usart2_SendRouteRequest(uint32_t req, uint8_t zone)
{
    if (req == 0U || zone < RESCUE_OBJECT_RED_SUPPLY_ZONE ||
        zone > RESCUE_OBJECT_BLUE_CASUALTY_ZONE) {
        return 0U;
    }
    RescueFrame frame;
    frame.command = RESCUE_CMD_ROUTE_REQUEST;
    frame.sequence = tx_sequence++;
    frame.length = 5U;
    Rescue_WriteU32(frame.payload, req);
    frame.payload[4] = zone;
    return Rescue_Usart2_SendFrame(&frame);
}

/**
 * @brief 从主循环通知视觉本请求的整条路线已执行并下发双轮零速。
 * @param req 非零请求号，与当前路线请求一致。
 * @return 1 表示已发送，0 表示参数或发送失败。
 */
uint8_t Rescue_Usart2_SendRouteDone(uint32_t req)
{
    if (req == 0U) {
        return 0U;
    }
    RescueFrame frame;
    frame.command = RESCUE_CMD_ROUTE_DONE;
    frame.sequence = tx_sequence++;
    frame.length = 4U;
    Rescue_WriteU32(frame.payload, req);
    return Rescue_Usart2_SendFrame(&frame);
}

/**
 * @brief 在发送前设置唯一可接收的路线答复并清除旧缓存。
 * @param command 期望的 0x31 或 0x33；关闭等待时传 0。
 * @param req 本阶段活动请求号，传 0 关闭等待。
 */
void Rescue_Usart2_ExpectRouteResponse(uint8_t command, uint32_t req)
{
    route_req = req;
    route_command = command;
    route_pending = 0U;
}

/**
 * @brief 取走本阶段匹配的第一条路线答复并关闭等待。
 * @param out 路线答复输出，调用者提供有效地址。
 * @return 1 表示取到答复；0 表示当前无答复。
 */
uint8_t Rescue_Usart2_TakeRouteReply(RescueRouteReply *out)
{
    if (route_command != RESCUE_CMD_ROUTE_REPLY || route_pending == 0U) {
        return 0U;
    }
    *out = route_response.reply;
    Rescue_Usart2_ExpectRouteResponse(0U, 0U);
    return 1U;
}

/**
 * @brief 取走本阶段匹配的第一条终点复核并关闭等待。
 * @param out 复核输出，调用者提供有效地址。
 * @return 1 表示取到答复；0 表示当前无答复。
 */
uint8_t Rescue_Usart2_TakeRouteReview(RescueRouteReview *out)
{
    if (route_command != RESCUE_CMD_ROUTE_REVIEW || route_pending == 0U) {
        return 0U;
    }
    *out = route_response.review;
    Rescue_Usart2_ExpectRouteResponse(0U, 0U);
    return 1U;
}

/**
 * @brief 校验当前请求期望的第一条路线或复核答复并缓存。
 * @param frame 已通过外层 v2 校验的 0x31 或 0x33 接收帧。
 */
static void Rescue_Usart2_StoreRouteResponse(const RescueFrame *frame)
{
    if (route_req == 0U || frame->command != route_command || route_pending != 0U) {
        return;
    }
    if (frame->length < 4U) {
        bad_data_count++;
        return;
    }
    if (Rescue_ReadU32(frame->payload) != route_req) {
        return;
    }
    if (frame->command == RESCUE_CMD_ROUTE_REPLY) {
        route_pending = Rescue_DecodeRouteReply(frame, &route_response.reply);
    } else {
        route_pending = Rescue_DecodeRouteReview(frame, &route_response.review);
    }
    if (route_pending == 0U) {
        bad_data_count++;
    }
}

/* ISR 仅组帧和入队，不选择目标、不控制电机或舵机。 */
void Rescue_Usart2_RxCallback(void)
{
    static RescueFrame frame;
    RescueParseResult result;
    uint8_t byte = camera_rx.byte;
    uint32_t now_ms = HAL_GetTick();
    uint32_t gap_ms = now_ms - camera_rx.last_byte_ms;

    App_UartRx_ByteSeen(&camera_rx, now_ms);
    if (huart2.ErrorCode != HAL_UART_ERROR_NONE) {
        /* HAL 随后进入 ErrorCallback；此处重挂会抹掉出错原因。 */
        return;
    }
    (void)App_UartRx_Arm(&camera_rx);
    if (gap_ms > RESCUE_INTERBYTE_TIMEOUT_MS) {
        Rescue_ParserInit(&parser);
    }
    result = Rescue_ParserFeed(&parser, byte, &frame);
    if (result == RESCUE_PARSE_ERROR) {
        parse_error_count++;
        return;
    }
    if (result != RESCUE_PARSE_FRAME) {
        return;
    }
    if (count >= RESCUE_RX_QUEUE_SIZE) {
        dropped_count++;
        return;
    }
    queue[head].frame = frame;
    queue[head].received_ms = now_ms;
    head = (uint8_t)((head + 1U) % RESCUE_RX_QUEUE_SIZE);
    count++;
}

/* UART 错误可能终止 HAL 接收；丢弃不完整帧后立即尝试恢复。 */
void Rescue_Usart2_ErrorCallback(void)
{
    Rescue_ParserInit(&parser);
    App_UartRx_HandleError(&camera_rx);
}

static uint8_t Rescue_Usart2_Pop(RescueReceivedFrame *out)
{
    uint32_t irq_state = __get_PRIMASK();

    __disable_irq();
    if (count == 0U) {
        __set_PRIMASK(irq_state);
        return 0U;
    }
    *out = queue[tail];
    tail = (uint8_t)((tail + 1U) % RESCUE_RX_QUEUE_SIZE);
    count--;
    __set_PRIMASK(irq_state);
    return 1U;
}

uint8_t Rescue_Usart2_Process(void)
{
    /* 主循环单调用者，静态工作区避免大场景结构体占用嵌套中断栈。 */
    static RescueReceivedFrame received;
    static RescueScene scene;

    const uint8_t active = App_UartRx_Arm(&camera_rx);
    while (Rescue_Usart2_Pop(&received) != 0U) {
        if (received.frame.command == RESCUE_CMD_ROUTE_REPLY ||
            received.frame.command == RESCUE_CMD_ROUTE_REVIEW) {
            Rescue_Usart2_StoreRouteResponse(&received.frame);
            continue;
        }
        /* 用 ISR 的收帧时间判断年龄，主循环积压不能使旧图像变新。 */
        if ((uint32_t)(HAL_GetTick() - received.received_ms) >=
            RESCUE_VISION_TIMEOUT_MS) {
            continue;
        }
        switch (received.frame.command) {
        case RESCUE_CMD_OBSERVATIONS:
        case RESCUE_CMD_OBSERVATIONS_EXT:
            if (Rescue_DecodeScene(&received.frame, &scene) == 0U) {
                bad_data_count++;
                break;
            }
            last_link_ms = received.received_ms;
            link_seen = 1U;
            /* 重发同一幅图像只证明链路在线，不能延长图像有效期。 */
            if (scene_seen != 0U &&
                (scene.flags & RESCUE_SCENE_IMAGE_VALID) != 0U &&
                (latest_scene.flags & RESCUE_SCENE_IMAGE_VALID) != 0U &&
                scene.frame_id == latest_scene.frame_id &&
                scene.capture_ms == latest_scene.capture_ms &&
                scene.view_id == latest_scene.view_id) {
                break;
            }
            scene.received_ms = received.received_ms;
            latest_scene = scene;
            scene_seen = 1U;
            break;
        case RESCUE_CMD_HEARTBEAT:
            if (received.frame.length != 0U) {
                bad_data_count++;
                break;
            }
            last_link_ms = received.received_ms;
            link_seen = 1U;
            break;
        default:
            /* v1 动作命令及方向不符的帧都不能触发执行器。 */
            bad_data_count++;
            break;
        }
    }
    return active;
}

uint8_t Rescue_Usart2_GetScene(RescueScene *out)
{
    /* 本函数与 Process 一样只在主循环调用，避免复制过程被业务并发访问。 */
    if (out == NULL || scene_seen == 0U ||
        (latest_scene.flags & RESCUE_SCENE_IMAGE_VALID) == 0U ||
        (uint32_t)(HAL_GetTick() - latest_scene.received_ms) >=
            RESCUE_VISION_TIMEOUT_MS) {
        return 0U;
    }
    *out = latest_scene;
    return 1U;
}

void App_Vision_Update(void)
{
    RescueScene scene;
    if (Rescue_Usart2_GetScene(&scene) == 0U) {
        app_vision.object_count = 0U;
        return;
    }

    for (uint8_t i = 0U; i < scene.object_count; ++i) {
        const RescueObject *object = &scene.objects[i];
        app_vision.objects[i] = (AppVisionObject){
            .type = object->type,
            .cx = object->cx,
            .cy = object->cy,
            .width = object->width,
            .height = object->height
        };
    }
    app_vision.view_id = scene.view_id;
    app_vision.object_count = scene.object_count;
}

uint8_t Rescue_Usart2_LinkOnline(void)
{
    return link_seen != 0U &&
           (uint32_t)(HAL_GetTick() - last_link_ms) < RESCUE_VISION_TIMEOUT_MS;
}

uint32_t Rescue_Usart2_DroppedCount(void)
{
    return dropped_count;
}

uint32_t Rescue_Usart2_ParseErrorCount(void)
{
    return parse_error_count;
}

uint32_t Rescue_Usart2_BadDataCount(void)
{
    return bad_data_count;
}
