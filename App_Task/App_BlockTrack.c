#include "App_BlockTrack.h"

#include <math.h>
#include <stddef.h>

#include "App_BlockCrowd.h"

#define BLOCK_TRACK_DISTANCE_TIE_PX 5.0f // 最近两候选与上次目标的中心距离差不超过该值时判为歧义。

/**
 * @brief 清空单个物块的跟踪实例，在开始一轮搜索前调用。
 * @param track 待初始化的跟踪实例。
 */
void App_BlockTrack_Init(AppBlockTrack *track) {
    *track = (AppBlockTrack){0};
}

/**
 * @brief 记录本次关联的检测框和帧时间，同时清除漏检计时。
 * @param track 正在使用的跟踪实例。
 * @param scene 关联成功的完整场景，received_ms 为 STM32 收帧时间，单位 ms。
 * @param target 指向该场景内的目标条目，检测框坐标和尺寸单位为 px。
 */
static void App_BlockTrack_Save_Match(AppBlockTrack *track, const RescueScene *scene,
                                      const RescueObject *target) {
    track->target = *target;
    track->target_index = (uint8_t)(target - scene->objects);
    track->target_received_ms = scene->received_ms;
    track->last_frame_id = scene->frame_id;
    track->last_capture_ms = scene->capture_ms;
    track->holding = 0U;
    track->missing_since_ms = 0U;
}

/**
 * @brief 锁定由调用方初选的区外物块，在首次对准前调用。
 * @param track 待锁定的跟踪实例。
 * @param scene 选中目标所在的完整有效帧。
 * @param target 指向该场景内的选中条目。
 * @param match_x_px 无跟踪 ID 时的横向匹配容差，非负，单位 px，含边界。
 * @param match_y_px 无跟踪 ID 时的纵向匹配容差，非负，单位 px，含边界。
 */
void App_BlockTrack_Lock(AppBlockTrack *track, const RescueScene *scene, const RescueObject *target,
                         float match_x_px, float match_y_px) {
    track->match_x_px = match_x_px;
    track->match_y_px = match_y_px;
    track->locked = 1U;
    track->match_mode = BLOCK_TRACK_MATCH_ID_OR_POSITION;
    App_BlockTrack_Save_Match(track, scene, target);
}

/**
 * @brief 在后续批次首次对准前锁定目标，后续按同类物块中心位置关联。
 * @param track 待锁定的跟踪实例。
 * @param scene 初选目标所在的完整有效帧。
 * @param target 指向该帧中选中的区外物块。
 * @param match_x_px 单帧目标中心横向位移上限，单位 px，非负且含边界。
 * @param match_y_px 单帧目标中心纵向位移上限，单位 px，非负且含边界。
 */
void App_BlockTrack_Lock_Nearest(AppBlockTrack *track, const RescueScene *scene, const RescueObject *target,
                                float match_x_px, float match_y_px) {
    App_BlockTrack_Lock(track, scene, target, match_x_px, match_y_px);
    track->match_mode = BLOCK_TRACK_MATCH_NEAREST_UNAMBIGUOUS;
}

/**
 * @brief 在首次对准前锁定目标，后续按容差内同类区外物块的最近中心关联。
 * @param track 待锁定的跟踪实例。
 * @param scene 初选目标所在的完整有效帧。
 * @param target 指向该帧中选中的区外物块。
 * @param match_x_px 相对上次成功关联中心的横向容差，单位 px，含边界。
 * @param match_y_px 相对上次成功关联中心的纵向容差，单位 px，含边界。
 */
void App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(AppBlockTrack *track, const RescueScene *scene,
                                                  const RescueObject *target, float match_x_px, float match_y_px) {
    App_BlockTrack_Lock(track, scene, target, match_x_px, match_y_px);
    track->match_mode = BLOCK_TRACK_MATCH_NEAREST_OUTSIDE_SAFE_ZONE;
}

/**
 * @brief 在新帧中按跟踪策略查找容差内中心最近的同类目标。
 * @param track 含上次成功关联检测框和匹配容差的已锁定实例，坐标单位为 px。
 * @param scene 当前完整有效的新帧。
 * @param excluded_objects 要跳过的帧内条目位图，最低位对应首个条目。
 * @return 返回符合策略的最近条目，区外匹配等距时取帧内靠前者，无匹配时返回 NULL。
 */
static const RescueObject *App_BlockTrack_Match_Nearest(const AppBlockTrack *track, const RescueScene *scene,
                                                        uint32_t excluded_objects) {
    const uint8_t outside_only = track->match_mode == BLOCK_TRACK_MATCH_NEAREST_OUTSIDE_SAFE_ZONE;
    const RescueObject *matched = NULL;
    float nearest_sq = INFINITY;
    float second_nearest_sq = INFINITY;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if ((excluded_objects & (1UL << i)) != 0U || block->type != track->target.type ||
            (outside_only != 0U && App_BlockCrowd_Is_In_Safe_Zone(scene, block) != 0U)) {
            continue;
        }

        const float dx = (float)block->cx - track->target.cx;
        const float dy = (float)block->cy - track->target.cy;
        if (fabsf(dx) > track->match_x_px || fabsf(dy) > track->match_y_px) {
            continue;
        }

        const float distance_sq = dx * dx + dy * dy;
        if (distance_sq < nearest_sq) {
            second_nearest_sq = nearest_sq;
            nearest_sq = distance_sq;
            matched = block;
        } else if (distance_sq < second_nearest_sq) {
            second_nearest_sq = distance_sq;
        }
    }

    if (outside_only == 0U && matched != NULL &&
        sqrtf(second_nearest_sq) - sqrtf(nearest_sq) <= BLOCK_TRACK_DISTANCE_TIE_PX) {
        return NULL;
    }
    return matched;
}

/**
 * @brief 按已锁定类别和身份关联新帧中的物块。
 * @param track 含上次成功关联检测框和匹配容差的跟踪实例。
 * @param scene 调用方传入的完整有效帧。
 * @param excluded_objects 要跳过的帧内条目位图，最低位对应首个条目。
 * @return 同类别同 ID 的条目，或无 ID 时中心在容差内的唯一条目。无匹配时返回 NULL。
 */
static const RescueObject *App_BlockTrack_Match(const AppBlockTrack *track, const RescueScene *scene,
                                                 uint32_t excluded_objects) {
    const RescueObject *matched = NULL;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *block = &scene->objects[i];
        if ((excluded_objects & (1UL << i)) != 0U || block->type != track->target.type) {
            continue;
        }
        if (track->target.track_id != 0U) {
            if (block->track_id == track->target.track_id) {
                return block;
            }
            continue;
        }

        if (fabsf((float)block->cx - track->target.cx) <= track->match_x_px &&
            fabsf((float)block->cy - track->target.cy) <= track->match_y_px) {
            if (matched != NULL) {
                return NULL;
            }
            matched = block;
        }
    }
    return matched;
}

/**
 * @brief 记录首次漏检，并按首次漏检的时间判断保持是否到期。
 * @param track 正在使用的跟踪实例。
 * @param now_ms STM32 当前时间，单位 ms。
 * @return 未满 BLOCK_TRACK_HOLD_MS 返回 BLOCK_TRACK_HOLD，到期返回 BLOCK_TRACK_LOST。
 */
static AppBlockTrackResult App_BlockTrack_Wait(AppBlockTrack *track, uint32_t now_ms) {
    if (track->holding == 0U) {
        track->holding = 1U;
        track->missing_since_ms = now_ms;
    }
    return now_ms - track->missing_since_ms < BLOCK_TRACK_HOLD_MS ? BLOCK_TRACK_HOLD : BLOCK_TRACK_LOST;
}

/**
 * @brief 每轮关联物块并判断短时漏检或丢失，供调用方决定运动和重搜。
 * @param track 已锁定目标的跟踪实例。
 * @param scene 经过调用方视角、有效性和轮次检查的完整帧，不可用时传 NULL。
 * @param now_ms STM32 当前时间，单位 ms。
 * @param matched 输出本帧内可用于控制的条目，仅在返回 BLOCK_TRACK_TRACKED 时非 NULL。
 * @return BLOCK_TRACK_TRACKED 可继续控制，BLOCK_TRACK_HOLD 等待目标，BLOCK_TRACK_LOST 应重新搜索。
 */
AppBlockTrackResult App_BlockTrack_Pro(AppBlockTrack *track, const RescueScene *scene, uint32_t now_ms,
                                      const RescueObject **matched) {
    return App_BlockTrack_Pro_Excluding(track, scene, now_ms, 0U, matched);
}

/**
 * @brief 执行原跟踪及漏检处理，匹配时跳过调用方标记的当前帧条目。
 * @param track 已锁定目标的跟踪实例。
 * @param scene 当前完整有效帧，无可用帧传 NULL。
 * @param now_ms STM32 当前时间，单位 ms。
 * @param excluded_objects 当前帧排除位图，最低位对应首个条目。
 * @param matched 输出当前帧匹配条目，仅跟踪成功时非 NULL。
 * @return BLOCK_TRACK_TRACKED 可继续控制，BLOCK_TRACK_HOLD 等待，BLOCK_TRACK_LOST 已丢失。
 */
AppBlockTrackResult App_BlockTrack_Pro_Excluding(AppBlockTrack *track, const RescueScene *scene,
                                                uint32_t now_ms, uint32_t excluded_objects,
                                                const RescueObject **matched) {
    *matched = NULL;
    if (track->locked == 0U) {
        return BLOCK_TRACK_LOST;
    }

    if (scene == NULL || now_ms - scene->received_ms >= BLOCK_TRACK_HOLD_MS) {
        if (track->holding == 0U && now_ms - track->target_received_ms >= BLOCK_TRACK_HOLD_MS) {
            return BLOCK_TRACK_LOST;
        }
        return App_BlockTrack_Wait(track, now_ms);
    }

    if (scene->frame_id == track->last_frame_id && scene->capture_ms == track->last_capture_ms) {
        if (track->holding != 0U || (excluded_objects & (1UL << track->target_index)) != 0U) {
            return App_BlockTrack_Wait(track, now_ms);
        }
        if (now_ms - track->target_received_ms >= BLOCK_TRACK_HOLD_MS) {
            return BLOCK_TRACK_LOST;
        }
        *matched = &scene->objects[track->target_index];
        return BLOCK_TRACK_TRACKED;
    }

    const RescueObject *target = track->match_mode == BLOCK_TRACK_MATCH_ID_OR_POSITION
        ? App_BlockTrack_Match(track, scene, excluded_objects)
        : App_BlockTrack_Match_Nearest(track, scene, excluded_objects);
    if (target == NULL) {
        track->last_frame_id = scene->frame_id;
        track->last_capture_ms = scene->capture_ms;
        return App_BlockTrack_Wait(track, now_ms);
    }
    if (App_BlockCrowd_Is_In_Safe_Zone(scene, target) != 0U) {
        return BLOCK_TRACK_LOST;
    }

    // 到期当毫秒收到的目标仍可恢复。用当前 Tick 换算两个事件的间隔以处理回绕。
    const uint32_t missing_ms = now_ms - track->missing_since_ms;
    if (track->holding != 0U && missing_ms > BLOCK_TRACK_HOLD_MS &&
        now_ms - scene->received_ms < missing_ms - BLOCK_TRACK_HOLD_MS) {
        return BLOCK_TRACK_LOST;
    }

    App_BlockTrack_Save_Match(track, scene, target);
    *matched = target;
    return BLOCK_TRACK_TRACKED;
}
