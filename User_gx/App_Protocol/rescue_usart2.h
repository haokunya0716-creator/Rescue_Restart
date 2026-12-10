#ifndef RESCUE_USART2_H
#define RESCUE_USART2_H

#include <stdint.h>
#include "rescue_protocol.h"

#define RESCUE_VISION_TIMEOUT_MS 500U

/* MX_USART2_UART_Init() 后调用一次，开始 USART2 单字节中断接收。 */
uint8_t Rescue_Usart2_Start(void);

/* 只在 HAL_UART_RxCpltCallback() 的 USART2 分支中调用。 */
void Rescue_Usart2_RxCallback(void);

/* 只在 HAL_UART_ErrorCallback() 的 USART2 分支中调用；丢弃残帧并恢复接收。 */
void Rescue_Usart2_ErrorCallback(void);

/*
 * 主循环每次迭代都调用：处理视觉帧并更新最新场景缓存。
 * 不执行动作、不运行闭环、不发送逐帧 ACK；动作由 STM32 业务层决定。
 */
uint8_t Rescue_Usart2_Process(void); /* 接收已挂起或本轮重启成功时返回 1。 */

/* 通用帧发送接口，主要用于状态上报或联调；成功返回 1。 */
uint8_t Rescue_Usart2_SendFrame(const RescueFrame *frame);

/* 主循环调用：返回最新且图像有效、接收年龄 < 500 ms 的完整快照。
 * count=0 是有效空场景。返回 0 时不写 out，业务层不得继续使用旧坐标。
 */
uint8_t Rescue_Usart2_GetScene(RescueScene *out);

typedef struct {
    uint8_t type;
    uint16_t cx, cy;
    uint16_t width, height;
} AppVisionObject;

typedef struct {
    uint8_t object_count;
    uint16_t view_id; /* 本次有效场景的视角编号，与 objects 来自同一帧。 */
    AppVisionObject objects[RESCUE_MAX_OBJECTS];
} AppVisionData;

/* 主循环在 Rescue_Usart2_Process() 后更新。读取下标范围为 0 到 object_count - 1。 */
extern AppVisionData app_vision;
void App_Vision_Update(void);

/* 在线心跳和视觉帧均可证明链路在线；心跳不能让旧图像继续有效。 */
uint8_t Rescue_Usart2_LinkOnline(void);

/* 舵机稳定后发送新视角，直到收到该 view_id 的图像再使用坐标。
 * 相机必须在曝光/采集时锁存 view_id，不得把新编号贴到旧图像上。
 */
uint8_t Rescue_Usart2_SendViewContext(uint16_t view_id, int16_t yaw_deci_deg);

/* 以下路线接口均由主循环调用。发送成功返回 1。 */
uint8_t Rescue_Usart2_SendRouteRequest(uint32_t req, uint8_t zone);
uint8_t Rescue_Usart2_SendRouteDone(uint32_t req);
void Rescue_Usart2_ExpectRouteResponse(uint8_t command, uint32_t req);
uint8_t Rescue_Usart2_TakeRouteReply(RescueRouteReply *out);
uint8_t Rescue_Usart2_TakeRouteReview(RescueRouteReview *out);

uint32_t Rescue_Usart2_DroppedCount(void);
uint32_t Rescue_Usart2_ParseErrorCount(void);
uint32_t Rescue_Usart2_BadDataCount(void);

#endif
