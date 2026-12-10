#ifndef INTELLIGENT_RESCUE_APP_BLOCK_TRACK_H
#define INTELLIGENT_RESCUE_APP_BLOCK_TRACK_H

#include "rescue_protocol.h"

#define BLOCK_TRACK_HOLD_MS 500U // 可驱动车辆的目标帧最大接收年龄及漏检保持窗口，单位 ms。

typedef enum {
    BLOCK_TRACK_TRACKED,
    BLOCK_TRACK_HOLD,
    BLOCK_TRACK_LOST,
} AppBlockTrackResult;

typedef enum {
    BLOCK_TRACK_MATCH_ID_OR_POSITION,
    BLOCK_TRACK_MATCH_NEAREST_UNAMBIGUOUS,
    BLOCK_TRACK_MATCH_NEAREST_OUTSIDE_SAFE_ZONE,
} AppBlockTrackMatchMode;

typedef struct {
    RescueObject target;
    float match_x_px;
    float match_y_px;
    uint32_t target_received_ms;
    uint32_t last_capture_ms;
    uint32_t missing_since_ms;
    uint16_t last_frame_id;
    uint8_t target_index;
    uint8_t locked;
    uint8_t holding;
    AppBlockTrackMatchMode match_mode;
} AppBlockTrack;

void App_BlockTrack_Init(AppBlockTrack *track);
void App_BlockTrack_Lock(AppBlockTrack *track, const RescueScene *scene, const RescueObject *target,
                         float match_x_px, float match_y_px);
void App_BlockTrack_Lock_Nearest(AppBlockTrack *track, const RescueScene *scene, const RescueObject *target,
                                float match_x_px, float match_y_px);
void App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(AppBlockTrack *track, const RescueScene *scene,
                                                  const RescueObject *target, float match_x_px, float match_y_px);
AppBlockTrackResult App_BlockTrack_Pro(AppBlockTrack *track, const RescueScene *scene, uint32_t now_ms,
                                      const RescueObject **matched);
AppBlockTrackResult App_BlockTrack_Pro_Excluding(AppBlockTrack *track, const RescueScene *scene,
                                                uint32_t now_ms, uint32_t excluded_objects,
                                                const RescueObject **matched);

#endif // INTELLIGENT_RESCUE_APP_BLOCK_TRACK_H
