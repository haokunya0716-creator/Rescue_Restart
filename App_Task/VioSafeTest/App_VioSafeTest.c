#include "App_VioSafeTest.h"

#include <math.h>

#include "JY901S.h"
#include "app_button.h"
#include "app_encoder.h"
#include "app_motor.h"
#include "app_speed.h"
#include "app_usart.h"
#include "rescue_usart2.h"

#define VIO_RESPONSE_TIMEOUT_MS       2000U
#define VIO_MAX_SEND_ATTEMPTS           3U
#define VIO_IMU_MAX_AGE_MS             300U
#define VIO_TURN_TIMEOUT_MS           6000U
#define VIO_DRIVE_MARGIN_MS           3000U
#define VIO_DRIVE_MS_PER_MM              5U /* 20 cm/s 对应每毫米 5 ms。 */
#define VIO_DRIVE_PROGRESS_MS         1000U
#define VIO_DRIVE_MIN_PROGRESS_MM       2.0f
#define VIO_HEADING_PERIOD_MS          15U
#define VIO_REQUEST_DRIFT_MM            50.0f
#define VIO_REQUEST_DRIFT_DEG            8.0f
#define VIO_SLOW_DISTANCE_MM           200.0f
#define VIO_FAST_SPEED_CM_S             35.0f
#define VIO_SLOW_SPEED_CM_S             20.0f

typedef enum {
    VIO_IDLE,
    VIO_REQUEST,
    VIO_WAIT_ROUTE,
    VIO_START_SEGMENT,
    VIO_TURN,
    VIO_DRIVE,
    VIO_WAIT_REVIEW
} VioTestState;

static VioTestState state;
static uint8_t zone;
static uint32_t next_req;
static uint32_t req;
static RescueRouteReply route;
static uint8_t segment_index;
static float base_yaw_deg; /* 首段为请求航向，其后为上一段完成时的航向。 */
static int64_t start_left;
static int64_t start_right;
static uint32_t attempt_ms;
static uint8_t attempts;
static uint32_t motion_start_ms;
static uint32_t heading_ms;
static uint32_t progress_ms;
static float progress_mm;

/**
 * @brief 结束活动请求并立即刹车，清除路线、回包和等待计时。
 * @param next 进入等待按键或为同一目标重新发起请求的状态。
 */
static void App_VioSafeTest_EndRequest(VioTestState next)
{
    App_Speed_Set(0.0f, 0.0f);
    Rescue_Usart2_ExpectRouteResponse(0U, 0U);
    req = 0U;
    route.count = 0U;
    segment_index = 0U;
    attempts = 0U;
    attempt_ms = 0U;
    state = next;
}

/**
 * @brief 在已建立的等待态发送当前请求或完成通知，记下一次发送尝试。
 */
static void App_VioSafeTest_Send(void)
{
    if (state == VIO_WAIT_ROUTE) {
        (void)Rescue_Usart2_SendRouteRequest(req, zone);
    } else {
        (void)Rescue_Usart2_SendRouteDone(req);
    }
    attempts++;
    attempt_ms = HAL_GetTick();
}

/**
 * @brief 等待无有效答复时处理重发，尝试用尽则停车并报告当前阶段。
 */
static void App_VioSafeTest_CheckResponseTimeout(void)
{
    if ((uint32_t)(HAL_GetTick() - attempt_ms) < VIO_RESPONSE_TIMEOUT_MS) {
        return;
    }
    if (attempts < VIO_MAX_SEND_ATTEMPTS) {
        App_VioSafeTest_Send();
        return;
    }

    const uint8_t waiting_route = state == VIO_WAIT_ROUTE;
    App_VioSafeTest_EndRequest(VIO_IDLE);
    App_USART1_Printf(waiting_route ? "USART2 等待路线超时\r\n" :
                                     "USART2 等待终点复核超时\r\n");
}

/**
 * @brief 在双轮零速命令已下发后建立终点复核等待态并发送 0x32。
 */
static void App_VioSafeTest_RequestReview(void)
{
    state = VIO_WAIT_REVIEW;
    attempts = 0U;
    Rescue_Usart2_ExpectRouteResponse(RESCUE_CMD_ROUTE_REVIEW, req);
    App_VioSafeTest_Send();
}

/**
 * @brief 执行一段的停车收尾，进入下一段或当轮发出完成通知。
 * @param yaw_deg 当前校准航向，单位度，用作下一段的基础航向。
 */
static void App_VioSafeTest_FinishSegment(float yaw_deg)
{
    App_Speed_Set(0.0f, 0.0f);
    if (++segment_index == route.count) {
        App_VioSafeTest_RequestReview();
    } else {
        base_yaw_deg = yaw_deg;
        state = VIO_START_SEGMENT;
    }
}

/**
 * @brief 在转向后记录双轮编码器起点，以段目标和角度环开始直行。
 * @param distance_mm 本段非零的目标距离，单位 mm。
 */
static void App_VioSafeTest_StartDrive(uint16_t distance_mm)
{
    App_Encoder_GetCounts(&start_left, &start_right);
    motion_start_ms = HAL_GetTick();
    heading_ms = motion_start_ms;
    progress_ms = motion_start_ms;
    progress_mm = 0.0f;
    state = VIO_DRIVE;
    App_Heading_Pro(distance_mm > VIO_SLOW_DISTANCE_MM ? VIO_FAST_SPEED_CM_S :
                                                       VIO_SLOW_SPEED_CM_S);
}

/**
 * @brief 检查本段平均位移、进展和耗时，并按剩余距离更新航向控制。
 * @param distance_mm 本段目标距离，单位 mm。
 * @param yaw_deg 当前校准航向，单位度。
 */
static void App_VioSafeTest_Drive(uint16_t distance_mm, float yaw_deg)
{
    int64_t left, right;
    App_Encoder_GetCounts(&left, &right);
    const float traveled_mm = ((float)(left - start_left) + (float)(right - start_right)) *
                              (0.5f * PULSE_TO_DISTANCE_RATIO);
    const float remaining_mm = distance_mm - traveled_mm;
    if (remaining_mm <= 0.0f) {
        App_VioSafeTest_FinishSegment(yaw_deg);
        return;
    }

    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - motion_start_ms) >= distance_mm * VIO_DRIVE_MS_PER_MM + VIO_DRIVE_MARGIN_MS) {
        App_VioSafeTest_EndRequest(VIO_REQUEST);
        App_USART1_Printf("直行超时，重新请求路线\r\n");
        return;
    }
    if ((uint32_t)(now - progress_ms) >= VIO_DRIVE_PROGRESS_MS) {
        if (traveled_mm - progress_mm < VIO_DRIVE_MIN_PROGRESS_MM) {
            App_VioSafeTest_EndRequest(VIO_REQUEST);
            App_USART1_Printf("直行编码器位移增长不足，重新请求路线\r\n");
            return;
        }
        progress_ms = now;
        progress_mm = traveled_mm;
    }
    if ((uint32_t)(now - heading_ms) >= VIO_HEADING_PERIOD_MS) {
        heading_ms = now;
        App_Heading_Pro(remaining_mm > VIO_SLOW_DISTANCE_MM ? VIO_FAST_SPEED_CM_S :
                                                            VIO_SLOW_SPEED_CM_S);
    }
}

/**
 * @brief 在接受路线前检查车体位姿，随后处理匹配的路线答复。
 * @param yaw_deg 当前校准航向，单位度。
 */
static void App_VioSafeTest_WaitRoute(float yaw_deg)
{
    int64_t left, right;
    App_Encoder_GetCounts(&left, &right);
    if (fabsf((float)(left - start_left) * PULSE_TO_DISTANCE_RATIO) > VIO_REQUEST_DRIFT_MM ||
        fabsf((float)(right - start_right) * PULSE_TO_DISTANCE_RATIO) > VIO_REQUEST_DRIFT_MM ||
        fabsf(remainderf(yaw_deg - base_yaw_deg, 360.0f)) > VIO_REQUEST_DRIFT_DEG) {
        App_VioSafeTest_EndRequest(VIO_REQUEST);
        App_USART1_Printf("等路线时车身位姿偏差超限，重新请求路线\r\n");
        return;
    }
    if (Rescue_Usart2_TakeRouteReply(&route) == 0U) {
        App_VioSafeTest_CheckResponseTimeout();
        return;
    }
    if (route.status != RESCUE_ROUTE_OK) {
        static const char *const reasons[] = {
            "",
            "视觉定位不可用",
            "视觉无可行路线",
            "目标安全半区无效"
        };
        App_VioSafeTest_EndRequest(VIO_IDLE);
        App_USART1_Printf("%s\r\n", reasons[route.status]);
    } else if (route.count == 0U) {
        App_Speed_Set(0.0f, 0.0f);
        App_VioSafeTest_RequestReview();
    } else {
        state = VIO_START_SEGMENT;
    }
}

/**
 * @brief 处理视觉终点复核，按视觉给出的结果结束或重走。
 */
static void App_VioSafeTest_WaitReview(void)
{
    RescueRouteReview review;
    if (Rescue_Usart2_TakeRouteReview(&review) == 0U) {
        App_VioSafeTest_CheckResponseTimeout();
        return;
    }

    App_VioSafeTest_EndRequest(review.result == RESCUE_REVIEW_OUTSIDE ? VIO_REQUEST : VIO_IDLE);
    switch (review.result) {
        case RESCUE_REVIEW_ARRIVED:
            App_USART1_Printf("安全区到位，误差 %u 毫米\r\n", (unsigned)review.error_mm);
            break;
        case RESCUE_REVIEW_OUTSIDE:
            App_USART1_Printf("安全区复核超差，误差 %u 毫米，重新请求路线\r\n",
                              (unsigned)review.error_mm);
            break;
        case RESCUE_REVIEW_NO_POSE:
            App_USART1_Printf("终点复核定位不可用\r\n");
            break;
        case RESCUE_REVIEW_EXPIRED:
            App_USART1_Printf("终点复核请求失效\r\n");
            break;
    }
}

/**
 * @brief 初始化 VIO 路线测试，保持停车并从硬件随机数取得请求号起点。
 * @note 在时钟、底盘、按键和串口初始化后调用一次。
 */
void App_VioSafeTest_Init(void)
{
    RNG_HandleTypeDef rng = {.Instance = RNG};
    uint32_t seed;

    App_VioSafeTest_EndRequest(VIO_IDLE);
    __HAL_RCC_RNG_CLK_ENABLE();
    const uint8_t seeded = HAL_RNG_Init(&rng) == HAL_OK &&
                           HAL_RNG_GenerateRandomNumber(&rng, &seed) == HAL_OK;
    (void)HAL_RNG_DeInit(&rng);
    __HAL_RCC_RNG_CLK_DISABLE();
    if (seeded == 0U) {
        next_req = 0U;
        App_USART1_Printf("安全区测试启动失败，无法生成请求号\r\n");
        return;
    }
    next_req = seed == 0U ? 1U : seed;
}

/**
 * @brief 从主循环消费选区按键、推进路线状态并控制底盘。
 */
void App_VioSafeTest_Pro(void)
{
    const uint8_t supply_pressed = App_Button_TakeKey2Press();
    const uint8_t casualty_pressed = App_Button_TakeKey3Press();
    if (state == VIO_IDLE) {
        if (next_req == 0U || supply_pressed == casualty_pressed) {
            return;
        }
        zone = supply_pressed ? RESCUE_OBJECT_RED_SUPPLY_ZONE : RESCUE_OBJECT_RED_CASUALTY_ZONE;
        state = VIO_REQUEST;
    }

    if (state == VIO_WAIT_REVIEW) {
        App_VioSafeTest_WaitReview();
        return;
    }
    float yaw_deg;
    if (IMU_GetFreshYaw(&yaw_deg, VIO_IMU_MAX_AGE_MS) == 0U) {
        App_VioSafeTest_EndRequest(VIO_IDLE);
        App_USART1_Printf("陀螺仪角度数据缺失或超过三百毫秒未更新\r\n");
        return;
    }

    const RescueRouteSegment *segment = &route.segments[segment_index];
    switch (state) {
        case VIO_REQUEST:
            App_Speed_Set(0.0f, 0.0f);
            base_yaw_deg = yaw_deg;
            App_Encoder_GetCounts(&start_left, &start_right);
            req = next_req++;
            if (next_req == 0U) {
                next_req = 1U;
            }
            state = VIO_WAIT_ROUTE;
            attempts = 0U;
            Rescue_Usart2_ExpectRouteResponse(RESCUE_CMD_ROUTE_REPLY, req);
            App_VioSafeTest_Send();
            break;
        case VIO_WAIT_ROUTE:
            App_VioSafeTest_WaitRoute(yaw_deg);
            break;
        case VIO_START_SEGMENT:
            if (segment->turn_deci_deg != 0) {
                Set_Angle_From_Reference(base_yaw_deg, -segment->turn_deci_deg / 10.0f);
                motion_start_ms = HAL_GetTick();
                state = VIO_TURN;
            } else if (segment->distance_mm != 0U) {
                Set_Angle_Target(base_yaw_deg);
                App_VioSafeTest_StartDrive(segment->distance_mm);
            } else {
                App_VioSafeTest_FinishSegment(yaw_deg);
            }
            break;
        case VIO_TURN:
            if ((uint32_t)(HAL_GetTick() - motion_start_ms) >= VIO_TURN_TIMEOUT_MS) {
                App_VioSafeTest_EndRequest(VIO_IDLE);
                App_USART1_Printf("原地转向超时\r\n");
            } else if (App_Angle_Pro() == 1U) {
                if (segment->distance_mm != 0U) {
                    App_VioSafeTest_StartDrive(segment->distance_mm);
                } else {
                    App_VioSafeTest_FinishSegment(angle_yaw);
                }
            }
            break;
        case VIO_DRIVE:
            App_VioSafeTest_Drive(segment->distance_mm, yaw_deg);
            break;
        case VIO_IDLE:
        case VIO_WAIT_REVIEW:
            break;
    }
}
