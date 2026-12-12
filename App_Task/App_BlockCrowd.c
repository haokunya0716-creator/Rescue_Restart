#include "App_BlockCrowd.h"

#include <math.h>
#include <stddef.h>

#include "App_Task.h"
#include "App_BlockTrack.h"
#include "App_OrangeCrowd.h"
#include "JY901S.h"
#include "app_motor.h"
#include "app_servo.h"
#include "app_speed.h"

#define RECHECK_RAISE_SETTLE_MS 500U
#define RECHECK_REVERSE_SPEED_CM_S 40.0f
#define RECHECK_REVERSE_TIME_MS 650U
#define RECHECK_LOWER_SETTLE_MS 500U
#define RECHECK_IMPACT_SETTLE_MS 200U

#define IMPACT_FAR_CY_PX 240U // 对应直行 1000 ms 的目标中心 Y。
#define IMPACT_NEAR_CY_PX 620U // 对应直接转向的目标中心 Y。
#define IMPACT_FAR_TIME_MS 1000U // 正视打乱在远端标定点的直行时长。
#define IMPACT_TURN_SPEED_CM_S 40.0f // 原地转向时的单轮目标速度幅值，单位 cm/s。
#define IMPACT_TURN_DEFAULT_ANGLE_DEG 45.0f // 单侧摆幅默认值，单位度。
#define IMPACT_TURN_MAX_ANGLE_DEG 90.0f // 单侧摆幅可调上限，单位度。
#define IMPACT_YAW_MAX_AGE_MS 300U // 航向接收年龄达到该值时停车等待。

volatile uint16_t block_crowd_x_err_px = 115U;
volatile uint16_t block_crowd_y_err_px = 23U;
volatile float impact_turn_angle_deg = IMPACT_TURN_DEFAULT_ANGLE_DEG; // Ozone 可调的单侧摆幅，单位度。

// 1280×720 正视画面实测点，按目标中心 Y 升序排列。
static const AppBlockCrowdCenterSample block_crowd_center_samples[] = {
    {BLOCK_CROWD_MIN_CY_PX, {50U, 31U}},
    {238U, {71U, 41U}},
    {275U, {86U, 55U}},
    {314U, {97U, 67U}},
    {353U, {107U, 84U}},
    {380U, {116U, 98U}},
    {409U, {124U, 111U}},
    {440U, {135U, 127U}},
    {450U, {138U, 134U}},
    {480U, {147U, 148U}},
    {510U, {157U, 160U}},
    {536U, {162U, 176U}},
    {580U, {180U, 195U}},
    {BLOCK_CROWD_MAX_CY_PX, {180U, 223U}},
};

static enum {
    IMPACT_IDLE,
    IMPACT_FORWARD,
    IMPACT_WAIT_START_YAW,
    IMPACT_TURN_LEFT,
    IMPACT_TURN_RIGHT,
    IMPACT_RESTORE_YAW
} impact_phase = IMPACT_IDLE;
static uint32_t impact_phase_start_ms; // 当前直冲轮速下发时的毫秒计数。
static uint32_t impact_forward_time_ms; // 本轮采用的直行时长，单位 ms。
static float impact_turn_start_yaw_deg; // 左转前记录的绝对航向，单位度，最后用于回正。
static float impact_turn_last_yaw_deg; // 上次有效航向，单位度。
static float impact_turn_progress_deg; // 本段累计航向变化，单位度，左转为正。

static enum {
    RECHECK_REACT_IDLE,
    RECHECK_REACT_WAIT_UP,
    RECHECK_REACT_REVERSE,
    RECHECK_REACT_WAIT_DOWN,
    RECHECK_REACT_IMPACT,
} recheck_react_phase = RECHECK_REACT_IDLE;
static uint32_t recheck_react_start_ms;
static uint8_t recheck_react_multi_item;

typedef struct {
    uint32_t received_ms;
    uint16_t cx;
    uint16_t cy;
    uint8_t type; // 0 表示空记录。
} SafeBlockTrack;

static struct {
    SafeBlockTrack tracks[RESCUE_MAX_OBJECTS];
    uint32_t excluded_objects;
    uint32_t capture_ms;
    uint16_t frame_id;
    uint16_t view_id;
    uint16_t width;
    uint16_t height;
    uint8_t has_frame;
} safe_block_history;

/**
 * @brief 对相邻两个实测阈值线性插值，四舍五入至整数像素。
 * @param lower 较小 cy 对应的阈值，单位 px。
 * @param upper 较大 cy 对应的阈值，单位 px，不小于 lower。
 * @param offset 目标 cy 到低端实测点的差值，单位 px，范围 0 到 span。
 * @param span 两个实测点的 cy 差，单位 px，大于 0。
 * @return 插值后的阈值，单位 px。
 */
static uint16_t App_BlockCrowd_Interpolate(uint16_t lower, uint16_t upper, uint16_t offset, uint16_t span) {
    const uint32_t delta = (uint32_t)(upper - lower) * offset;
    return (uint16_t)(lower + (delta + span / 2U) / span);
}

/**
 * @brief 在指定标定表中按目标实际中心 Y 查找或插值中心差上限。
 * @param samples 按 cy 升序排列的标定表，覆盖 190～610 px 两个端点。
 * @param target_cy 目标中心 Y，单位 px，标定范围为 190～610，含边界。
 * @param thresholds 非空输出指针，保存中心 X、Y 差上限，单位 px。
 * @return 查表成功返回 1。超出范围返回 0，输出保持原值。
 */
static uint8_t App_BlockCrowd_Lookup_Center_Thresholds(const AppBlockCrowdCenterSample *samples, uint16_t target_cy,
                                                      AppBlockCrowdCenterThresholds *thresholds) {
    if (target_cy < BLOCK_CROWD_MIN_CY_PX || target_cy > BLOCK_CROWD_MAX_CY_PX) {
        return 0U;
    }

    size_t upper = 1U;
    while (target_cy > samples[upper].cy) {
        ++upper;
    }
    const size_t lower = upper - 1U;
    const uint16_t offset = target_cy - samples[lower].cy;
    const uint16_t span = samples[upper].cy - samples[lower].cy;
    const AppBlockCrowdCenterThresholds low = samples[lower].thresholds;
    const AppBlockCrowdCenterThresholds high = samples[upper].thresholds;
    thresholds->x_max_px = App_BlockCrowd_Interpolate(low.x_max_px, high.x_max_px, offset, span);
    thresholds->y_max_px = App_BlockCrowd_Interpolate(low.y_max_px, high.y_max_px, offset, span);
    return 1U;
}

/**
 * @brief 按中心 Y 查询通用标定表，用于挡路检查及其他不区分目标类别的调用。
 * @param target_cy 中心 Y，单位 px，标定范围为 190～610，含边界。
 * @param thresholds 非空输出指针，保存中心 X、Y 差上限，单位 px。
 * @return 查表成功返回 1。超出范围返回 0，输出保持原值。
 */
uint8_t App_BlockCrowd_Get_Center_Thresholds(uint16_t target_cy, AppBlockCrowdCenterThresholds *thresholds) {
    return App_BlockCrowd_Lookup_Center_Thresholds(block_crowd_center_samples, target_cy, thresholds);
}

/**
 * @brief 按目标类别和中心 Y 查询拥挤标定表，橙块目标使用专用表。
 * @param target 非空目标指针。中心 Y 单位 px，标定范围为 190～610，含边界。
 * @param thresholds 非空输出指针，保存中心 X、Y 差上限，单位 px。
 * @return 查表成功返回 1。超出范围返回 0，输出保持原值。
 */
uint8_t App_BlockCrowd_Get_Target_Center_Thresholds(const RescueObject *target,
                                                   AppBlockCrowdCenterThresholds *thresholds) {
    const AppBlockCrowdCenterSample *samples = target->type == RESCUE_OBJECT_CASUALTY
        ? app_orange_crowd_center_samples : block_crowd_center_samples;
    return App_BlockCrowd_Lookup_Center_Thresholds(samples, target->cy, thresholds);
}

/**
 * @brief 用已按目标中心 Y 查出的阈值判断一对物块是否拥挤。
 * @param target 同一有效正视帧中的目标物块，中心坐标单位为 px。
 * @param neighbor 同帧的区外邻块，中心坐标单位为 px。
 * @param thresholds 已查出的中心 X、Y 差上限，单位为 px，含边界。
 * @return 两轴中心差都在上限内时返回 1，否则返回 0。
 */
uint8_t App_BlockCrowd_Is_Center_Pair_Crowded(const RescueObject *target, const RescueObject *neighbor,
                                            const AppBlockCrowdCenterThresholds *thresholds) {
    const int32_t dx = (int32_t)neighbor->cx - target->cx;
    const int32_t dy = (int32_t)neighbor->cy - target->cy;
    return dx >= -(int32_t)thresholds->x_max_px && dx <= (int32_t)thresholds->x_max_px &&
           dy >= -(int32_t)thresholds->y_max_px && dy <= (int32_t)thresholds->y_max_px;
}

/**
 * @brief 按目标类别查表并检查是否有拥挤邻块。
 * @param scene 当前有效完整正视帧，坐标单位为 px。
 * @param target 同一帧中的区外目标，中心 Y 用于查表。
 * @return 表外返回 APP_BLOCK_CROWD_UNCALIBRATED，有拥挤邻块返回 APP_BLOCK_CROWD_PRESENT，
 *         否则返回 APP_BLOCK_CROWD_CLEAR。两轴上限均含边界。
 */
AppBlockCrowdResult App_BlockCrowd_Check_Center_Neighbors(const RescueScene *scene, const RescueObject *target) {
    AppBlockCrowdCenterThresholds thresholds;
    if (App_BlockCrowd_Get_Target_Center_Thresholds(target, &thresholds) == 0U) {
        return APP_BLOCK_CROWD_UNCALIBRATED;
    }

    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if (block == target || block->type < RESCUE_OBJECT_SUPPLY || block->type > RESCUE_OBJECT_DANGER ||
            App_BlockCrowd_Is_In_Safe_Zone(scene, block) != 0U) {
            continue;
        }

        if (App_BlockCrowd_Is_Center_Pair_Crowded(target, block, &thresholds) != 0U) {
            return APP_BLOCK_CROWD_PRESENT;
        }
    }
    return APP_BLOCK_CROWD_CLEAR;
}

/**
 * @brief 按检测框横向边缘间隙和纵向下沿差判断一对物块是否拥挤。
 * @param block_a 同一有效视觉帧中的第一个物块，中心坐标和宽高的单位为 px。
 * @param block_b 同一有效视觉帧中的第二个物块，中心坐标和宽高的单位为 px。
 * @return 两项误差均不超过当前阈值时返回 1。超出任一阈值、指针为空、
 *         指向同一条检测或任一检测框宽高为 0 时返回 0。
 */
uint8_t App_Is_Block_Pair_Crowded(const AppVisionObject *block_a, const AppVisionObject *block_b) {
    if (block_a == NULL || block_b == NULL || block_a == block_b ||
        block_a->width == 0U || block_a->height == 0U ||
        block_b->width == 0U || block_b->height == 0U) {
        return 0U;
    }

    // 按协议的整数坐标还原检测框边缘，奇数宽高也使用原来的取整方式。
    const int32_t left_a = (int32_t)block_a->cx - (int32_t)block_a->width / 2;
    const int32_t left_b = (int32_t)block_b->cx - (int32_t)block_b->width / 2;
    const int32_t right_a = left_a + block_a->width;
    const int32_t right_b = left_b + block_b->width;
    const int32_t max_left = left_a > left_b ? left_a : left_b;
    const int32_t min_right = right_a < right_b ? right_a : right_b;
    const int32_t x_gap = max_left > min_right ? max_left - min_right : 0;

    const int32_t bottom_a = (int32_t)block_a->cy - (int32_t)block_a->height / 2 + block_a->height;
    const int32_t bottom_b = (int32_t)block_b->cy - (int32_t)block_b->height / 2 + block_b->height;
    const int32_t bottom_diff = bottom_a - bottom_b;
    const int32_t y_gap = bottom_diff < 0 ? -bottom_diff : bottom_diff;

    const uint16_t x_err_px = BLOCK_CROWD_X_ERR_PX;
    const uint16_t y_err_px = BLOCK_CROWD_Y_ERR_PX;
    return x_gap <= (int32_t)x_err_px && y_gap <= (int32_t)y_err_px ? 1U : 0U;
}

/**
 * @brief 用视觉上报的安全区框和物块下沿判断该物块是否按区内处理。
 * @param scene 同一张完整正视帧，检测框坐标和宽高单位为 px。
 * @param block 当前帧中的物块，用检测框下沿估计其底部范围。
 * @return 下沿与任一红、蓝安全区整体或分区框相交时返回 1，贴边也算相交；
 *         与所有已上报安全区框均分离时返回 0。
 */
uint8_t App_BlockCrowd_Is_In_Safe_Zone(const RescueScene *scene, const RescueObject *block) {
    const int32_t block_left = (int32_t)block->cx - block->width / 2;
    const int32_t block_right = block_left + block->width;
    const int32_t block_bottom = (int32_t)block->cy - block->height / 2 + block->height;

    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *zone = &scene->objects[i];
        if (zone->type != RESCUE_OBJECT_RED_SAFE_ZONE && zone->type != RESCUE_OBJECT_BLUE_SAFE_ZONE &&
            (zone->type < RESCUE_OBJECT_RED_SUPPLY_ZONE || zone->type > RESCUE_OBJECT_BLUE_CASUALTY_ZONE)) {
            continue;
        }

        const int32_t left = (int32_t)zone->cx - zone->width / 2;
        const int32_t right = left + zone->width;
        const int32_t top = (int32_t)zone->cy - zone->height / 2;
        const int32_t bottom = top + zone->height;
        if (block_right >= left && block_left <= right && block_bottom >= top && block_bottom <= bottom) {
            return 1U;
        }
    }
    return 0U;
}

/**
 * @brief 清空正视画面的区内物块记录和帧标识，供上电或坐标系变化时调用。
 */
void App_BlockCrowd_Safe_Tracks_Init(void) {
    for (uint8_t i = 0U; i < RESCUE_MAX_OBJECTS; ++i) {
        safe_block_history.tracks[i].type = 0U;
    }
    safe_block_history.has_frame = 0U;
}

/**
 * @brief 从还未关联的检测中找与区内记录最近的同类物块。
 * @param track 区内物块的上一次成功匹配位置，单位 px。
 * @param scene 当前完整正视帧。
 * @param excluded 已关联条目的位图，最低位对应首项。
 * @return 匹配条目的下标，无匹配返回 RESCUE_MAX_OBJECTS。同距离取帧内靠前者。
 */
static uint8_t App_BlockCrowd_Match_Safe_Track(const SafeBlockTrack *track, const RescueScene *scene,
                                               uint32_t excluded) {
    const RescueObject *match = App_BlockTrack_Match_Center(scene, track->type, track->cx, track->cy, excluded, 0U);
    return match != NULL ? (uint8_t)(match - scene->objects) : RESCUE_MAX_OBJECTS;
}

/**
 * @brief 找到空闲或本帧未匹配且最久未见的区内记录，供新增区内物块使用。
 * @param matched_tracks 本帧已关联或新增的区内记录位图，最低位对应首项。
 * @param received_ms 当前帧的 STM32 接收时刻，单位 ms。
 * @return 可写记录的下标，全部已占用时返回 RESCUE_MAX_OBJECTS。
 */
static uint8_t App_BlockCrowd_Find_Safe_Slot(uint32_t matched_tracks, uint32_t received_ms) {
    uint8_t oldest = RESCUE_MAX_OBJECTS;
    uint32_t oldest_age = 0U;
    for (uint8_t i = 0U; i < RESCUE_MAX_OBJECTS; ++i) {
        const SafeBlockTrack *track = &safe_block_history.tracks[i];
        if (track->type == 0U) {
            return i;
        }
        const uint32_t age = received_ms - track->received_ms;
        if ((matched_tracks & (1UL << i)) == 0U && (oldest == RESCUE_MAX_OBJECTS || age > oldest_age)) {
            oldest = i;
            oldest_age = age;
        }
    }
    return oldest;
}

/**
 * @brief 更新区内物块的坐标和标记，为当前完整正视帧生成排除位图。
 * @param scene 当前可用且与上一张不同的完整正视帧，坐标单位 px，收帧时间单位 ms。
 * @return 需要从选块、跟踪及挡路判断排除的条目位图。
 */
static uint32_t App_BlockCrowd_Update_Safe_Tracks(const RescueScene *scene) {
    uint32_t excluded = 0U;
    uint32_t matched_tracks = 0U;
    for (uint8_t i = 0U; i < RESCUE_MAX_OBJECTS; ++i) {
        SafeBlockTrack *track = &safe_block_history.tracks[i];
        if (track->type == 0U) {
            continue;
        }
        if (scene->received_ms - track->received_ms >= BLOCK_TRACK_HOLD_MS) {
            track->type = 0U;
            continue;
        }

        const uint8_t match = App_BlockCrowd_Match_Safe_Track(track, scene, excluded);
        if (match < scene->object_count) {
            track->cx = scene->objects[match].cx;
            track->cy = scene->objects[match].cy;
            track->received_ms = scene->received_ms;
            excluded |= 1UL << match;
            matched_tracks |= 1UL << i;
        }
    }

    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if ((excluded & (1UL << i)) != 0U || block->type < RESCUE_OBJECT_SUPPLY ||
            block->type > RESCUE_OBJECT_DANGER || App_BlockCrowd_Is_In_Safe_Zone(scene, block) == 0U) {
            continue;
        }
        excluded |= 1UL << i;
        const uint8_t slot = App_BlockCrowd_Find_Safe_Slot(matched_tracks, scene->received_ms);
        if (slot < RESCUE_MAX_OBJECTS) {
            safe_block_history.tracks[slot] = (SafeBlockTrack){
                .received_ms = scene->received_ms, .cx = block->cx, .cy = block->cy, .type = block->type,
            };
            matched_tracks |= 1UL << slot;
        }
    }
    return excluded;
}

/**
 * @brief 从用于选块的场景副本移除已判为区内的物块，保留其余条目的顺序。
 * @param scene 调用方读取的有效正视帧副本，坐标单位 px。截断帧保留原检测条目。
 * @note 同帧重复读取时复用位图，低头复检应直接读取原始场景。
 */
void App_BlockCrowd_Filter_Safe_Blocks(RescueScene *scene) {
    if ((scene->flags & RESCUE_SCENE_TRUNCATED) != 0U) {
        return;
    }
    if (scene->view_id != safe_block_history.view_id || scene->image_width != safe_block_history.width ||
        scene->image_height != safe_block_history.height) {
        App_BlockCrowd_Safe_Tracks_Init();
        safe_block_history.view_id = scene->view_id;
        safe_block_history.width = scene->image_width;
        safe_block_history.height = scene->image_height;
    }
    if (safe_block_history.has_frame == 0U || scene->frame_id != safe_block_history.frame_id ||
        scene->capture_ms != safe_block_history.capture_ms) {
        safe_block_history.excluded_objects = App_BlockCrowd_Update_Safe_Tracks(scene);
        safe_block_history.frame_id = scene->frame_id;
        safe_block_history.capture_ms = scene->capture_ms;
        safe_block_history.has_frame = 1U;
    }

    uint8_t count = 0U;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        if ((safe_block_history.excluded_objects & (1UL << i)) == 0U) {
            scene->objects[count++] = scene->objects[i];
        }
    }
    scene->object_count = count;
}

/**
 * @brief 从当前帧选择区外观察目标，优先选中心 Y 最大的可得分物块，同 Y 比分值。
 * @param scene 当前已解码的正视场景，调用方先确认时效和视角，检测框单位为 px。
 * @param green_score 一块绿色普通物资的分值，单位为分。
 * @param casualty_score 一块橙色伤员的分值，单位为分。
 * @return 返回指向本帧所选条目的只读指针，帧被覆盖前有效。场景不可用或无候选时返回 NULL。
 * @note 只读取本帧。同 Y 同分保留列表靠前者，拥挤情况留到观察位判断。
 */
const RescueObject *App_BlockCrowd_Select_Target(const RescueScene *scene, uint16_t green_score,
                                                uint16_t casualty_score) {
    if (scene == NULL || (scene->flags & RESCUE_SCENE_IMAGE_VALID) == 0U ||
        (scene->flags & RESCUE_SCENE_TRUNCATED) != 0U || scene->object_count == 0U ||
        scene->object_count > RESCUE_MAX_OBJECTS) {
        return NULL;
    }

    const RescueObject *selected = NULL;
    uint16_t best_score = 0U;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *candidate = &scene->objects[i];
        if ((candidate->type != RESCUE_OBJECT_SUPPLY && candidate->type != RESCUE_OBJECT_CASUALTY) ||
            App_BlockCrowd_Is_In_Safe_Zone(scene, candidate) != 0U) {
            continue;
        }

        const uint16_t score = candidate->type == RESCUE_OBJECT_SUPPLY ? green_score : casualty_score;
        if (selected == NULL || candidate->cy > selected->cy ||
            (candidate->cy == selected->cy && score > best_score)) {
            selected = candidate;
            best_score = score;
        }
    }
    return selected;
}

/**
 * @brief 按抓取复检失败的固定直行时长启动打乱动作。
 * @note 电机、轮速环和前框舵机初始化后调用。动作进行中重复调用时保持当前轮速及计时。
 */
void App_BlockCrowd_Impact_Init(void) {
    App_BlockCrowd_Impact_Init_With_Forward_Time(BLOCK_CROWD_IMPACT_FORWARD_TIME_MS);
}

/**
 * @brief 按正视复判时的目标 Y 计算打乱直行时长。
 * @param target_cy 目标中心 Y，单位 px。计算时限制在 190～620 px。
 * @return 四舍五入后的时长，单位 ms。240 px 对应 1000 ms，620 px 对应 0 ms。
 */
uint32_t App_BlockCrowd_Impact_Forward_Time_Ms(uint16_t target_cy) {
    if (target_cy < BLOCK_CROWD_MIN_CY_PX) {
        target_cy = BLOCK_CROWD_MIN_CY_PX;
    } else if (target_cy >= IMPACT_NEAR_CY_PX) {
        return 0U;
    }

    const uint32_t span = IMPACT_NEAR_CY_PX - IMPACT_FAR_CY_PX;
    return ((IMPACT_NEAR_CY_PX - target_cy) * IMPACT_FAR_TIME_MS + span / 2U) / span;
}

/**
 * @brief 等待有效 IMU 航向，记录回正目标后启动原地左转。
 * @note 直行到时、时长为 0 或停车等待航向时调用。航向无效时双轮置零。
 */
static void App_BlockCrowd_Impact_Start_Turn(void) {
    float yaw_deg;
    if (IMU_GetFreshYaw(&yaw_deg, IMPACT_YAW_MAX_AGE_MS) == 0U) {
        App_Speed_Set(0.0f, 0.0f);
        impact_phase = IMPACT_WAIT_START_YAW;
        return;
    }

    impact_turn_start_yaw_deg = yaw_deg;
    impact_turn_last_yaw_deg = yaw_deg;
    impact_turn_progress_deg = 0.0f;
    App_Speed_Set(-IMPACT_TURN_SPEED_CM_S, IMPACT_TURN_SPEED_CM_S);
    impact_phase = IMPACT_TURN_LEFT;
    App_Speed_Pro();
}

/**
 * @brief 落框后按指定直行时长启动打乱。
 * @param forward_time_ms 直行时长，单位 ms。为 0 时直接进入转向阶段。
 * @note 前框已落下或落框等待结束时调用。动作进行中重复调用时沿用本轮状态。
 */
void App_BlockCrowd_Impact_Init_With_Forward_Time(uint32_t forward_time_ms) {
    if (impact_phase != IMPACT_IDLE) {
        return;
    }

    App_Servo_SetAngle(&servo_1, SERVO1_FALL);
    if (forward_time_ms == 0U) {
        App_BlockCrowd_Impact_Start_Turn();
        return;
    }

    impact_forward_time_ms = forward_time_ms;
    App_Speed_Set(BLOCK_CROWD_IMPACT_FORWARD_SPEED_CM_S, BLOCK_CROWD_IMPACT_FORWARD_SPEED_CM_S);
    impact_phase_start_ms = HAL_GetTick();
    impact_phase = IMPACT_FORWARD;
    App_Speed_Pro();
}

/**
 * @brief 每轮推进直冲、按 IMU 转角左右摆动和角度闭环回正。
 * @return 进行中或停车等待航向时返回 0。回正并停车或空闲时返回 1。
 * @note 左转达到单侧摆幅时换向，右转达到摆幅两倍时启动回正，前框保持落下。
 */
uint8_t App_BlockCrowd_Impact_Pro(void) {
    float yaw_deg;
    switch (impact_phase) {
        case IMPACT_IDLE:
            return 1U;
        case IMPACT_FORWARD:
            if (HAL_GetTick() - impact_phase_start_ms >= impact_forward_time_ms) {
                App_BlockCrowd_Impact_Start_Turn();
            } else {
                App_Speed_Pro();
            }
            break;
        case IMPACT_WAIT_START_YAW:
            App_BlockCrowd_Impact_Start_Turn();
            break;
        case IMPACT_TURN_LEFT:
        case IMPACT_TURN_RIGHT: {
            if (IMU_GetFreshYaw(&yaw_deg, IMPACT_YAW_MAX_AGE_MS) == 0U) {
                App_Speed_Set(0.0f, 0.0f);
                break;
            }
            // 累加相邻读数的航向差，跨越 ±180 度时保持实际转向符号。
            impact_turn_progress_deg += remainderf(yaw_deg - impact_turn_last_yaw_deg, 360.0f);
            impact_turn_last_yaw_deg = yaw_deg;
            const float configured_angle_deg = impact_turn_angle_deg;
            const float swing_deg = (configured_angle_deg > 0.0f && configured_angle_deg <= IMPACT_TURN_MAX_ANGLE_DEG)
                ? configured_angle_deg : IMPACT_TURN_DEFAULT_ANGLE_DEG;

            if (impact_phase == IMPACT_TURN_LEFT) {
                if (impact_turn_progress_deg >= swing_deg) {
                    impact_phase = IMPACT_TURN_RIGHT;
                    impact_turn_progress_deg = 0.0f;
                }
            } else if (impact_turn_progress_deg <= -2.0f * swing_deg) {
                App_Speed_Set(0.0f, 0.0f);
                Set_Angle_Target(impact_turn_start_yaw_deg);
                impact_phase = IMPACT_RESTORE_YAW;
                break;
            }

            if (impact_phase == IMPACT_TURN_LEFT) {
                App_Speed_Set(-IMPACT_TURN_SPEED_CM_S, IMPACT_TURN_SPEED_CM_S);
            } else {
                App_Speed_Set(IMPACT_TURN_SPEED_CM_S, -IMPACT_TURN_SPEED_CM_S);
            }
            App_Speed_Pro();
            break;
        }
        case IMPACT_RESTORE_YAW:
            if (IMU_GetFreshYaw(&yaw_deg, IMPACT_YAW_MAX_AGE_MS) == 0U) {
                App_Speed_Set(0.0f, 0.0f);
                break;
            }
            if (App_Angle_Pro() == 1U) {
                impact_phase = IMPACT_IDLE;
                return 1U;
            }
            break;
    }

    return 0U;
}

/**
 * @brief 首次复检失败时停车抬框，开始恢复动作的计时。
 * @param multi_item 多物品失败传 1，普通失败传 0。正在处理时沿用本轮结果。
 */
void App_ReCheck_React_Init(uint8_t multi_item) {
    if (recheck_react_phase != RECHECK_REACT_IDLE) {
        return;
    }

    recheck_react_multi_item = multi_item;
    App_Speed_Set(0.0f, 0.0f);
    App_Servo_SetAngle(&servo_1, SERVO1_UP);
    recheck_react_start_ms = HAL_GetTick();
    recheck_react_phase = RECHECK_REACT_WAIT_UP;
}

/**
 * @brief 每轮推进抬框等待、后退、落框等待和多物品打乱。
 * @return 动作进行中返回 0，停车完成或空闲时返回 1。
 */
uint8_t App_ReCheck_React(void) {
    const uint32_t elapsed_ms = HAL_GetTick() - recheck_react_start_ms;
    switch (recheck_react_phase) {
        case RECHECK_REACT_IDLE:
            return 1U;
        case RECHECK_REACT_WAIT_UP:
            if (elapsed_ms >= RECHECK_RAISE_SETTLE_MS) {
                App_Speed_Set(-RECHECK_REVERSE_SPEED_CM_S, -RECHECK_REVERSE_SPEED_CM_S);
                recheck_react_start_ms = HAL_GetTick();
                recheck_react_phase = RECHECK_REACT_REVERSE;
                App_Speed_Pro();
            }
            break;
        case RECHECK_REACT_REVERSE:
            if (elapsed_ms >= RECHECK_REVERSE_TIME_MS) {
                App_Speed_Set(0.0f, 0.0f);
                App_Servo_SetAngle(&servo_1, SERVO1_FALL);
                recheck_react_start_ms = HAL_GetTick();
                recheck_react_phase = RECHECK_REACT_WAIT_DOWN;
            } else {
                App_Speed_Pro();
            }
            break;
        case RECHECK_REACT_WAIT_DOWN:
            if (recheck_react_multi_item != 0U) {
                if (elapsed_ms >= RECHECK_IMPACT_SETTLE_MS) {
                    App_BlockCrowd_Impact_Init();
                    recheck_react_phase = RECHECK_REACT_IMPACT;
                }
            } else if (elapsed_ms >= RECHECK_LOWER_SETTLE_MS) {
                recheck_react_phase = RECHECK_REACT_IDLE;
                return 1U;
            }
            break;
        case RECHECK_REACT_IMPACT:
            if (App_BlockCrowd_Impact_Pro() != 0U) {
                recheck_react_phase = RECHECK_REACT_IDLE;
                return 1U;
            }
            break;
    }

    return 0U;
}
