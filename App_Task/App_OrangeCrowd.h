#ifndef INTELLIGENT_RESCUE_APP_ORANGE_CROWD_H
#define INTELLIGENT_RESCUE_APP_ORANGE_CROWD_H

#include "App_BlockCrowd.h"

typedef struct {
    uint16_t cy; // 标定点的目标中心 Y，单位 px。
    AppBlockCrowdCenterThresholds thresholds;
} AppBlockCrowdCenterSample;

extern const AppBlockCrowdCenterSample app_orange_crowd_center_samples[];

#endif // INTELLIGENT_RESCUE_APP_ORANGE_CROWD_H
