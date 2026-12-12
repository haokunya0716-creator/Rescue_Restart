#ifndef INTELLIGENT_RESCUE_APP_BLOCK_TRACK_H
#define INTELLIGENT_RESCUE_APP_BLOCK_TRACK_H

#include "rescue_protocol.h"

#define BLOCK_TRACK_HOLD_MS 500U // 可驱动车辆的目标帧最大接收年龄及漏检保持窗口，单位 ms。

typedef enum {
    BLOCK_TRACK_TRACKED,
    BLOCK_TRACK_HOLD,
    BLOCK_TRACK_LOST,
} AppBlockTrackResult;

#define BLOCK_TRACK_MATCH_X_PX 120 // 跨帧中心 X 最大差，单位 px，含端点。
#define BLOCK_TRACK_MATCH_Y_PX 80  // 跨帧中心 Y 最大差，单位 px，含端点。

typedef struct {
    RescueObject target;
    uint32_t target_received_ms;
    uint32_t last_capture_ms;
    uint32_t missing_since_ms;
    uint16_t last_frame_id;
    uint8_t target_index;
    uint8_t locked;
    uint8_t holding;
    uint8_t outside_only;
} AppBlockTrack;

void App_BlockTrack_Init(AppBlockTrack *track);
void App_BlockTrack_Lock(AppBlockTrack *track, const RescueScene *scene, const RescueObject *target);
void App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(AppBlockTrack *track, const RescueScene *scene,
                                                  const RescueObject *target);
const RescueObject *App_BlockTrack_Match_Center(const RescueScene *scene, uint8_t type, uint16_t cx, uint16_t cy,
                                                uint32_t excluded_objects, uint8_t outside_only);
const RescueObject *App_BlockTrack_Align_Target(AppBlockTrack *track, const RescueScene *scene,
                                               uint8_t type, float target_x, uint8_t outside_only);
AppBlockTrackResult App_BlockTrack_Pro(AppBlockTrack *track, const RescueScene *scene, uint32_t now_ms,
                                      const RescueObject **matched);
AppBlockTrackResult App_BlockTrack_Pro_Excluding(AppBlockTrack *track, const RescueScene *scene,
                                                uint32_t now_ms, uint32_t excluded_objects,
                                                const RescueObject **matched);

#endif // INTELLIGENT_RESCUE_APP_BLOCK_TRACK_H
