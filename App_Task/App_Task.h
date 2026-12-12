//
// Created by gaoxu on 2026/11/21.
//

#ifndef INTELLIGENT_RESCUE_APP_TASK_H
#define INTELLIGENT_RESCUE_APP_TASK_H // 头文件包含保护，避免重复声明。

#include "rescue_usart2.h"

//这个文件用来存放一些任务相关的宏定义和函数,以及逻辑代码

/* 主任务状态。App_Task_Pro() 每轮按当前状态执行一步，并在满足条件时切换。 */
typedef enum
{
    TASK_WAIT_START,          // 上电等待 KEY2 单击，按模式启动任务。
    TASK_TURN_45,             // 执行角度闭环，到位后进入第一段直行。
    TASK_FORWARD,             // 抬框沿起步航向直行，到时停车并下发落框。
    TASK_FIND_FIVE_FIRST,     // 首趟绿块搜索、观察和捕捉。
    TASK_FIND_FIVE,           // 后续寻块、靠近观察、捕捉和失败恢复。
    TASK_CHECK_FIRST,         // 首趟落框等待、后退和停车后的单次复检。
    TASK_CHECK,               // 后续落框等待、后退、单次复检及通过后的镜头回正。
    TASK_FIND_SAFE_SUPPLIES,  // 复检确认物资，搜索红区并对准物资放置位置。
    TASK_FIND_SAFE_INJURED,    // 后续复检确认伤员，搜索红区并对准伤员放置位置。
    TASK_END,                 // 预留任务结束状态。
    TASK_START_ALIGN_BLOCKS,   // 原地对准区外物块中位 X，到位后锁定第二段直行航向。
    TASK_MESS_UP_ALL,          // 首次复检失败后的抬框、后退、落框及可选打乱。
    TASK_SAFE_WAIT_FRAME_UP,   // 放置 Y 到位后已下发抬框，停车等待舵机动作。
    TASK_RESTORE_FRONT_VIEW,   // 首次复检通过后停车等待镜头回正。
    TASK_SAFE_FORWARD,         // 抬框等待结束后沿安全区航向推送 700 ms。
    TASK_SAFE_TURN_OPPOSITE,   // 横向对准后保持落框，转到初始航向的对面。
    TASK_SAFE_WAIT_PLACE_VIEW, // 转向后停车，等镜头回正稳定后进入放置对准。
    TASK_SAFE_APPROACH_PLACE,  // 保持落框，按红区 Y 前进或倒车。
    TASK_SAFE_PAUSE,           // 放置后前进结束，停车等待再后退。
    TASK_SAFE_BACKWARD,        // 识别或重推后的最终定时后退。
    TASK_FORWARD_SECOND,      // 沿物块中心对准后的航向直行，到时下发相对左转 90°。
    TASK_WAIT_FOLLOWUP_VIEW,  // 后续测试启动后停车等待正视画面。
    TASK_FOLLOWUP_SIMULATE_PLACE, // 后续测试复检通过后原地停车，模拟投放。
    TASK_START_WAIT_FRAME_DOWN, // 起步落框后停车等待舵机动作，再开始物块中心对准。
    TASK_START_BACKWARD,      // 沿第二次左转的目标航向倒车，到时开始搜索绿块。
    TASK_START_TURN_90,       // 第二段直行后执行相对左转 90°，到位后沿目标航向前进。
    TASK_START_FORWARD_AFTER_TURN, // 沿第二次左转的目标航向定时前进，到时切换为倒车。
    TASK_SAFE_TURN_TO_SEARCH,    // 第一次复检通过后转到安全区搜索的基准航向。
    TASK_SAFE_WAIT_BEFORE_RECHECK, // 转向到位并停车后等待车身稳定。
    TASK_SAFE_RECHECK,           // 搜索安全区前保持落框复检。
    TASK_SAFE_RECHECK_WAIT_FRONT, // 复检通过后等待镜头回正。
    TASK_SAFE_RECHECK_RECOVER,   // 转向后复检失败，执行原恢复动作。
    TASK_SAFE_BACKOFF,          // 放置后先以 30 cm/s 后退 1050 ms。
    TASK_SAFE_CHECK_REPUSH,     // 停车等 100 ms，再按整张正视画面的区外物块判断重推。
    TASK_SAFE_REPUSH,           // 沿安全区航向重推一次，1400 ms 后直接进入最终后退。
} TaskState;

/* App_Find() 根据搜索模式调用对应的找块流程。 */
typedef enum {
    FIND_FIRST_GREEN,  // 首趟只筛选普通绿块，优先选择中心 X 最接近对准位置的一块。
    FIND_NORMAL        // 后续搜索模式，目标筛选和转运流程待实现。
} FindMode;

/* 找块流程内部的子阶段，在主任务仍处于搜索状态时跨主循环保留。 */
typedef enum {
    FIND_ROTATE_SEARCH,  // 没有可用绿块时原地旋转，找到后从 X 对准开始。
    FIND_ALIGN,          // 只对准目标 X，横向到位停车后进入 XY 靠近。
    FIND_APPROACH,       // 使用目标 X、Y 调整轮速，两轴都到位后停车。
    FIND_LOWER_FRAME     // 预留落框子阶段。当前首次搜索在 XY 到位的同一轮下发落框角度。
} FindState;


#define TASK_FORWARD_TIME 2000U // 起步第一段直行时长，单位 ms。
#define TASK_FORWARD_SECOND_TIME 2500U // 物块中心对准后第二段直行时长，单位 ms。
#define TASK_START_FORWARD_AFTER_TURN_TIME_MS 500U // 第二次左转后前进时长，单位 ms。
#define TASK_START_BACKWARD_TIME_MS 1300U // 起步前进后的倒车时长，单位 ms。
#define SERVO1_FALL 15.0f // 前框正常落下的舵机目标角，单位度。
#define SERVO1_FALL_ALL 25.0f // 橙块捕捉到位后、后退结束前的前框目标角，单位度。
#define SERVO1_UP 135.0f // 前框抬起的舵机目标角，单位度，用于初始化、捕捉前、复检失败和放置 Y 到位。

#define SERVO2_FIND 63.0f // 摄像头正视寻找目标时的俯仰舵机角，单位度，初始化和复检结束时下发。
#define SERVO2_CHECK 63.0f // 摄像头低头观察前框内物品时的俯仰舵机角，单位度。

#define SAFE_SIDE_SERVO_DEG 136.0f // 镜头朝车身右侧时的偏航舵机设定角，单位度。
#define BASIC_SERVO_3_DEG 45.0f // 镜头朝车身前方时的偏航舵机设定角，单位度。

#define CHECK_SERVO_DOWN 0U // 下发摄像头低头角度后，到开始收集复检帧前的等待时间，单位 ms。
#define CHECK_FRAME_TIMEOUT_MS 500U // 低头等待结束后，收集有效复检帧的最长时间，单位 ms。

// 低头复检画面中的前框范围。使用检测中心坐标判断是否在框内，含边界。
#define CHECK_MIN_X 420 // 复检时前框内检测中心 cx 的下界，单位 px，含边界。
#define CHECK_MAX_X 888 // 复检时前框内检测中心 cx 的上界，单位 px，含边界。
#define CHECK_MIN_Y 430 // 复检时前框内检测中心 cy 的下界，单位 px，含边界。
#define CHECK_MAX_Y 640 // 复检时前框内检测中心 cy 的上界，单位 px，含边界。

#define FIND_SAFE_Y 240.0f // 正视粗靠近安全区时，红区检测框中心 cy 的目标值，单位 px。
#define FIND_SAFE_X 622.0f // 正视筛选和对准安全区时，红区检测框中心 cx 的目标值，单位 px。
// 对准安全区时允许的最大误差，以检测框中心和正视目标坐标的差值判断。


#define FIND_SAFE_ERR_MAX_X  50 // 原地对准和粗靠近时，cx 偏离目标 X 的双向容差，单位 px，含边界。
#define FIND_SAFE_ERR_MIN_Y  18.0f // 粗靠近时，cy 偏离目标 Y 的双向容差，单位 px，含边界。
#define SAFE_ALIGN_TARGET_TYPE RESCUE_OBJECT_RED_SAFE_ZONE // 正视找区、右视红区对准和放置 Y 判定使用的类别，红色安全区整体（type=5）。

/* 复检单次调用的返回值，供捕捉流程判断要继续等待还是收尾。 */
typedef enum {
    FIRST_CHECK_PENDING, // 等待摄像头或继续收帧。
    FIRST_CHECK_PASSED,  // 已确认本趟允许转运的载荷。
    FIRST_CHECK_FAILED,  // 未能确认本趟允许转运的载荷，执行普通恢复。
    FIRST_CHECK_FAILED_MULTI_ITEM, // 已确认须在恢复后打乱的载荷。
    FIRST_CHECK_FAILED_EMPTY, // 收满复检帧且空框达到门槛，直接重搜。
} FirstCheckResult;

/* 两个有效去向直接对应正式任务的红区放置入口。 */
typedef enum {
    APP_TRANSFER_NO_DESTINATION = 0,
    APP_TRANSFER_SUPPLIES = TASK_FIND_SAFE_SUPPLIES,
    APP_TRANSFER_INJURED = TASK_FIND_SAFE_INJURED,
} AppTransferDestination;

FirstCheckResult App_Check_First_Pro(uint16_t front_view_id);
FirstCheckResult App_Check_Followup_Pro(uint16_t front_view_id, AppTransferDestination *destination);

void App_Task_Init(void);// 底层外设初始化后调用一次，设置驱动、控制器、舵机和按键初始状态。
void App_Task_Init_WithFrameAngle(float front_frame_deg);
void App_Task_Followup_Test_Init(void);
void App_Task_Pro(void);// 主循环更新视觉后调用一次，输出状态日志并推进当前任务。

uint8_t App_Find(FindMode mode);  // 分派首趟或后续搜索。首趟返回 1 表示已停车并下发落框角度。

// 从当前帧选中心 X 最接近 X_CENTER 的普通绿块。返回帧内条目的只读指针，无绿块时返回 NULL。
const AppVisionObject *App_Select_First_Green(const AppVisionData *vision);

/* 按类别选中心 X 最接近目标的条目，同距取列表靠前者。 */
const AppVisionObject *App_Select_Find_Target(const AppVisionData *vision, uint8_t type, float target_x);

/* 每轮对准 X。target 为 NULL 时原地搜索，到位停车返回 1。 */
uint8_t App_Find_Target_X_Pro(const AppVisionObject *target, float target_x, float max_x_error);

/* 按搜索、对 X、XY 靠近的顺序推进，靠近时使用传入的 Y 比例系数和基础速度上限。 */
uint8_t App_Find_Target_XY_Pro(FindState *state, const AppVisionObject *target, float target_x,
                               float target_y, float max_x_error, float max_y_error,
                               float y_kp, float max_base_speed);


uint8_t App_Find_First_Pro(void);// 每轮推进首次搜索。0 表示仍在找块或对准，1 表示已停车并下发落框角度。

uint8_t App_Find_Pro(void);// 后续搜索预留入口。实现后用 0 表示仍在寻找，1 表示已接近到位并停车。
#endif //INTELLIGENT_RESCUE_APP_TASK_H
