#include "App_BlockTrack.h"

#include <stddef.h>

#include "App_BlockCrowd.h"
#include "main.h"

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
 * @brief 锁定初选的检测框，后续按同类最近中心关联。
 * @param track 待锁定实例。
 * @param scene 包含目标的有效场景。
 * @param target 指向场景内目标，中心坐标单位 px。
 */
void App_BlockTrack_Lock(AppBlockTrack *track, const RescueScene *scene, const RescueObject *target) {
    track->locked = 1U;
    track->outside_only = 0U;
    App_BlockTrack_Save_Match(track, scene, target);
}

/**
 * @brief 锁定区外物块，后续匹配也排除区内及贴边物块。
 * @param track 待锁定实例。
 * @param scene 包含目标的有效场景。
 * @param target 指向场景内的区外目标，中心坐标单位 px。
 */
void App_BlockTrack_Lock_Nearest_Outside_Safe_Zone(AppBlockTrack *track, const RescueScene *scene,
                                                  const RescueObject *target) {
    App_BlockTrack_Lock(track, scene, target);
    track->outside_only = 1U;
}

/**
 * @brief 使用全工程统一的同类别最近中心匹配，两个容差端点都包含。
 * @param scene 当前有效场景。
 * @param type 上次匹配的检测类别。
 * @param cx 上次匹配的中心 X，单位 px。
 * @param cy 上次匹配的中心 Y，单位 px。
 * @param excluded_objects 当前帧排除位图，第 0 位对应首个条目。
 * @param outside_only 非零时排除区内及贴边物块。
 * @return 窗口内最近的同类条目，等距取帧内靠前者，无匹配返回 NULL。
 */
const RescueObject *App_BlockTrack_Match_Center(const RescueScene *scene, uint8_t type, uint16_t cx, uint16_t cy,
                                                uint32_t excluded_objects, uint8_t outside_only) {
    const RescueObject *matched = NULL;
    uint32_t nearest_sq = UINT32_MAX;
    for (uint8_t i = 0U; i < scene->object_count; ++i) {
        const RescueObject *object = &scene->objects[i];
        if ((excluded_objects & (1UL << i)) != 0U || object->type != type ||
            (outside_only != 0U && App_BlockCrowd_Is_In_Safe_Zone(scene, object) != 0U)) {
            continue;
        }
        const int32_t dx = (int32_t)object->cx - cx;
        const int32_t dy = (int32_t)object->cy - cy;
        if (dx < -BLOCK_TRACK_MATCH_X_PX || dx > BLOCK_TRACK_MATCH_X_PX ||
            dy < -BLOCK_TRACK_MATCH_Y_PX || dy > BLOCK_TRACK_MATCH_Y_PX) {
            continue;
        }
        const uint32_t distance_sq = (uint32_t)(dx * dx + dy * dy);
        if (distance_sq < nearest_sq) {
            nearest_sq = distance_sq;
            matched = object;
        }
    }
    return matched;
}

/**
 * @brief 连续对准时先关联已选目标，新阶段或判丢后按原目标 X 初选。
 * @param track 当前对准阶段独立的跟踪实例。
 * @param scene 当前有效场景，无可用场景传 NULL。
 * @param type 当前阶段所需类别，切换类别时重新初选。
 * @param target_x 初选使用的中心 X，单位 px。
 * @param outside_only 非零时只选区外物块。
 * @return 当前帧可用于对准的条目，无匹配时返回 NULL。
 */
const RescueObject *App_BlockTrack_Align_Target(AppBlockTrack *track, const RescueScene *scene,
                                               uint8_t type, float target_x, uint8_t outside_only) {
    const RescueObject *target = NULL;
    if (track->locked != 0U && (track->target.type != type || track->outside_only != outside_only)) {
        App_BlockTrack_Init(track);
    }
    if (track->locked != 0U) {
        const AppBlockTrackResult result = App_BlockTrack_Pro(track, scene, HAL_GetTick(), &target);
        if (result != BLOCK_TRACK_LOST) {
            return target;
        }
        App_BlockTrack_Init(track);
        return NULL;
    }
    if (scene != NULL) {
        float best = 0.0f;
        for (uint8_t i = 0U; i < scene->object_count; ++i) {
            const RescueObject *object = &scene->objects[i];
            if (object->type != type ||
                (outside_only != 0U && App_BlockCrowd_Is_In_Safe_Zone(scene, object) != 0U)) {
                continue;
            }
            float error = (float)object->cx - target_x;
            if (error < 0.0f) {
                error = -error;
            }
            if (target == NULL || error < best) {
                best = error;
                target = object;
            }
        }
        if (target != NULL) {
            App_BlockTrack_Lock(track, scene, target);
            track->outside_only = outside_only;
        }
    }
    return target;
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

    const RescueObject *target = App_BlockTrack_Match_Center(scene, track->target.type, track->target.cx,
                                                            track->target.cy, excluded_objects, track->outside_only);
    if (target == NULL) {
        track->last_frame_id = scene->frame_id;
        track->last_capture_ms = scene->capture_ms;
        return App_BlockTrack_Wait(track, now_ms);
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
