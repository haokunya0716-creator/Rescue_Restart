#ifndef INTELLIGENT_RESCUE_APP_BLOCK_CROWD_H
#define INTELLIGENT_RESCUE_APP_BLOCK_CROWD_H

#include <stdint.h>

#include "rescue_usart2.h"

extern volatile uint16_t block_crowd_x_err_px; // 横向边缘间隙的上限，单位 px。
extern volatile uint16_t block_crowd_y_err_px; // 纵向下沿差的上限，单位 px。

#define BLOCK_CROWD_X_ERR_PX (block_crowd_x_err_px)
#define BLOCK_CROWD_Y_ERR_PX (block_crowd_y_err_px)

#define JUDGE_CROWD_Y 240.0f // 绿块检测框中心 cy 的拥挤观察值，单位 px。
#define BLOCK_CROWD_MIN_CY_PX 190U // 首趟中心差标定范围下限，含端点。
#define BLOCK_CROWD_MAX_CY_PX 610U // 首趟中心差标定范围上限，含端点。
// #define BLOCK_CROWD_center_x 625  //检测到拥挤物块时，对准拥挤物块时的x
// #define BLOCK_CROWD_x_error_max 30 //检测到拥挤物块时，对准拥挤物块时的x允许的最大误差
// #define BLOCK_CROWD_y_error_max 20 //检测到拥挤物块时，对准拥挤物块时的y允许的最大误差
#define BLOCK_CROWD_IMPACT_FORWARD_SPEED_CM_S 50.0f // 落框后前进的单轮目标速度，单位 cm/s。
#define BLOCK_CROWD_IMPACT_FORWARD_TIME_MS 1000U // 落框后前进的持续时间，单位 ms。

typedef struct {
    uint16_t x_max_px;
    uint16_t y_max_px;
} AppBlockCrowdCenterThresholds;

typedef enum {
    APP_BLOCK_CROWD_UNCALIBRATED,
    APP_BLOCK_CROWD_CLEAR,
    APP_BLOCK_CROWD_PRESENT,
} AppBlockCrowdResult;

uint8_t App_BlockCrowd_Get_Center_Thresholds(uint16_t target_cy, AppBlockCrowdCenterThresholds *thresholds);
uint8_t App_BlockCrowd_Get_Target_Center_Thresholds(const RescueObject *target,
                                                   AppBlockCrowdCenterThresholds *thresholds);
uint8_t App_BlockCrowd_Is_Center_Pair_Crowded(const RescueObject *target, const RescueObject *neighbor,
                                            const AppBlockCrowdCenterThresholds *thresholds);
AppBlockCrowdResult App_BlockCrowd_Check_Center_Neighbors(const RescueScene *scene, const RescueObject *target);
uint8_t App_Is_Block_Pair_Crowded(const AppVisionObject *block_a, const AppVisionObject *block_b);
uint8_t App_BlockCrowd_Is_In_Safe_Zone(const RescueScene *scene, const RescueObject *block);
void App_BlockCrowd_Safe_Tracks_Init(void);
void App_BlockCrowd_Filter_Safe_Blocks(RescueScene *scene);
const RescueObject *App_BlockCrowd_Select_Target(const RescueScene *scene, uint16_t green_score,
                                                uint16_t casualty_score);
void App_BlockCrowd_Impact_Init(void);
uint32_t App_BlockCrowd_Impact_Forward_Time_Ms(uint16_t target_cy);
void App_BlockCrowd_Impact_Init_With_Forward_Time(uint32_t forward_time_ms);
uint8_t App_BlockCrowd_Impact_Pro(void);
void App_ReCheck_React_Init(uint8_t multi_item);
uint8_t App_ReCheck_React(void);

#endif // INTELLIGENT_RESCUE_APP_BLOCK_CROWD_H
