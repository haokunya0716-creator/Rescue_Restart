/* Host adapter: application code runs unchanged; replace only hardware I/O. */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app_motor.h"
#include "app_encoder.h"
#include "app_speed.h"
#include "app_servo.h"
#include "app_line_pid.h"
#include "rescue_usart2.h"
#include "gx_delay.h"
#include "JY901S.h"
#include "app_button.h"
#include "drv8701.h"
#include "tim.h"
#include "App_Task.c"
#include "state_names.h"

int Sim_VisionFlags(void);
unsigned Sim_TargetId(void);

static uint32_t tick;
static uint16_t requested_view;
static RescueScene scene;
static int have_scene;
static float gyro_z_rate;
static float yaw_deg, distance_l, distance_r, wheel_l, wheel_r;
static int timer_instance;
TIM_HandleTypeDef htim5 = { .Instance = &timer_instance };
int key1_flag, key2_flag, key3_flag;
static uint8_t key2_press_pending;
AppVisionData app_vision;
static int speed_sampled;

static void Report(void);
static int ReadTick(void);

void Motor_Init(void) { wheel_l = wheel_r = 0.0f; }
void Motor_Cmd(uint8_t enabled) { if (!enabled) { wheel_l = wheel_r = 0.0f; } }
void App_Button_Init(void)
{
    key1_flag = key2_flag = key3_flag = 0;
    key2_press_pending = 0U;
}

/**
 * @brief 在宿主中读取并消费模拟的 KEY2 按下事件。
 * @return 有待处理按下事件时返回 1，否则返回 0。
 */
uint8_t App_Button_TakeKey2Press(void)
{
    const uint8_t pressed = key2_press_pending;
    key2_press_pending = 0U;
    return pressed;
}
/* 模拟启动单击时，返回输入的初始校准航向，单位度。 */
float App_Button_Key2PressedYaw(void) { return yaw_deg; }

/**
 * @brief 查询模拟 KEY2 按下时航向是否有效。
 * @return 每次模拟按下都携带有效航向，返回 1。
 */
uint8_t App_Button_Key2PressedYawIsValid(void) { return 1U; }

void App_Speed_Init(void) { wheel_l = wheel_r = 0.0f; }

uint32_t HAL_GetTick(void) { return tick; }
uint64_t gx_GetUs(void) { return (uint64_t)tick * 1000U; }

void App_USART1_Printf(const char *format, ...)
{
    char buf[1024];
    va_list args;
    va_start(args, format);
    vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    for (char *line = strtok(buf, "\r\n"); line != NULL; line = strtok(NULL, "\r\n")) {
        printf("L %s\n", line);
    }
}

uint8_t Rescue_Usart2_SendViewContext(uint16_t id, int16_t yaw)
{
    (void)yaw;
    requested_view = id;
    return 1;
}

uint8_t Rescue_Usart2_GetScene(RescueScene *out)
{
    if (!have_scene || tick - scene.received_ms >= RESCUE_VISION_TIMEOUT_MS) {
        return 0;
    }
    *out = scene;
    return 1;
}

void App_Speed_Set(float left, float right) { wheel_l = left; wheel_r = right; }
void App_Speed_Reset(void) {}
void App_Speed_Pro(void)
{
    /* A second call before the task returns means this task is still polling
     * the wheel loop. Advance the plant and clock without leaving the C call. */
    if (speed_sampled) {
        Report();
        if (!ReadTick()) {
            exit(feof(stdin) ? EXIT_SUCCESS : EXIT_FAILURE);
        }
    }
    speed_sampled = 1;
}

void IMU_GetAnglesCalibrated(float *roll, float *pitch, float *yaw)
{
    if (roll) { *roll = 0; }
    if (pitch) { *pitch = 0; }
    if (yaw) { *yaw = yaw_deg; }
}

void IMU_GetAnglesSnapshot(float *roll, float *pitch, float *yaw)
{
    IMU_GetAnglesCalibrated(roll, pitch, yaw);
}

void IMU_GetGyroZSnapshot(float *rate) { if (rate) { *rate = gyro_z_rate; } }

/**
 * @brief 读取本轮模型随时钟一起更新的航向。
 * @param yaw 航向输出，单位度。
 * @param max_age_ms 帧接收年龄上限，单位 ms。模拟航向与当前时钟同步。
 * @return 年龄上限大于零时返回 1，否则返回 0。
 */
uint8_t IMU_GetFreshYaw(float *yaw, uint32_t max_age_ms)
{
    if (max_age_ms == 0U) {
        return 0U;
    }
    *yaw = yaw_deg;
    return 1U;
}

float App_Encoder_GetPos_L(void) { return distance_l * 360.0f / (PI * WHEEL_DIAMETER / 10.0f); }
float App_Encoder_GetPos_R(void) { return distance_r * 360.0f / (PI * WHEEL_DIAMETER / 10.0f); }
int64_t App_Encoder_GetEncoder_L(void) { return (int64_t)(distance_l * 10.0f / PULSE_TO_DISTANCE_RATIO); }
int64_t App_Encoder_GetEncoder_R(void) { return (int64_t)(distance_r * 10.0f / PULSE_TO_DISTANCE_RATIO); }

/**
 * @brief 读取同一仿真时刻的左右轮编码器累计值。
 * @param left 左轮累计值，单位脉冲。
 * @param right 右轮累计值，单位脉冲。
 */
void App_Encoder_GetCounts(int64_t *left, int64_t *right)
{
    *left = App_Encoder_GetEncoder_L();
    *right = App_Encoder_GetEncoder_R();
}

static int ReadScene(unsigned count)
{
    ++scene.frame_id;
    scene.view_id = requested_view;
    scene.capture_ms = tick;
    scene.received_ms = tick;
    scene.image_width = 640;
    scene.image_height = 480;
    scene.flags = RESCUE_SCENE_IMAGE_VALID;
    scene.object_count = count > RESCUE_MAX_OBJECTS ? RESCUE_MAX_OBJECTS : count;
    scene.flags |= count > RESCUE_MAX_OBJECTS ? RESCUE_SCENE_TRUNCATED : 0;
    for (unsigned i = 0; i < count; ++i) {
        unsigned type, id, x, y, width, height;
        if (scanf("%u %u %u %u %u %u", &type, &id, &x, &y, &width, &height) != 6) {
            return 0;
        }
        if (i < scene.object_count) {
            scene.objects[i] = (RescueObject){
                .type = type, .confidence = 100, .track_id = id,
                .cx = x, .cy = y, .width = width, .height = height
            };
        }
    }
    have_scene = 1;
    return 1;
}

static void Report(void)
{
    int lowered = fabsf(servo_1.Angle - SERVO1_FALL) < 0.01f;
    printf("S %d %s %.6f %.6f %.2f %.2f %d %u %d %u %u %u\n",
           (int)task_state, Sim_StateName(task_state), wheel_l, wheel_r, servo_1.Angle,
           servo_2.Angle, lowered, (unsigned)requested_view,
           Sim_VisionFlags(), Sim_TargetId(), (unsigned)scene.frame_id,
           have_scene ? (unsigned)scene.object_count : 0);
    fflush(stdout);
}

static int ReadTick(void)
{
    char command;
    int count;
    unsigned ms;
    float next_yaw;
    if (scanf(" %c %u %f %f %f %d", &command, &ms, &next_yaw, &distance_l, &distance_r, &count) != 6
        || command != 't') {
        return 0;
    }
    gyro_z_rate = ms > tick ? 1000.0f * remainderf(next_yaw - yaw_deg, 360.0f) / (ms - tick) : 0.0f;
    yaw_deg = next_yaw;
    tick = ms;
    return count < 0 || ReadScene((unsigned)count);
}

static void StepTask(void)
{
    RescueScene current_scene;
    app_vision.object_count = 0U;
    if (Rescue_Usart2_GetScene(&current_scene)) {
        for (uint8_t i = 0U; i < current_scene.object_count; ++i) {
            const RescueObject *object = &current_scene.objects[i];
            app_vision.objects[i] = (AppVisionObject){
                .type = object->type,
                .cx = object->cx,
                .cy = object->cy,
                .width = object->width,
                .height = object->height,
            };
        }
        app_vision.view_id = current_scene.view_id;
        app_vision.object_count = current_scene.object_count;
    }
    speed_sampled = 0;
    App_Task_Pro();
}

int main(void)
{
    char command;
    int blue;
    if (scanf(" %c %d %f", &command, &blue, &yaw_deg) != 3 || command != 's') {
        return EXIT_FAILURE;
    }
    (void)blue;  /* Team changes the map marker; the current task has no team branch. */
    App_Task_Init();
    requested_view = GREEN_CAPTURE_FRONT_VIEW_ID;
    key2_press_pending = 1U;
    key2_flag = 1;  /* Simulate the start click consumed by the new task. */
    StepTask();
    Report();
    while (ReadTick()) {
        StepTask();
        Report();
    }
    return feof(stdin) ? EXIT_SUCCESS : EXIT_FAILURE;
}

