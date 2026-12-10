#include "app_manual.h"

#include <math.h>

#include "App_Task.h"
#include "app_encoder.h"
#include "app_servo.h"
#include "app_speed.h"
#include "rescue_protocol.h"
#include "usart.h"

#define MANUAL_CMD_CONTROL 0x30U
#define MANUAL_CMD_STATUS 0x31U
#define MANUAL_CONTROL_SIZE 4U
#define MANUAL_STATUS_SIZE 3U
#define MANUAL_MAX_SPEED_CODE 253U
#define MANUAL_LEGACY_MAX_SPEED_CODE 213U // 旧档位按整数 rpm 换算，最高档截齐到 60 cm/s。
#define MANUAL_LEGACY_MAX_SPEED_CM_S 60.0f
#define MANUAL_EXTENDED_SPEED_STEP_CM_S 0.5f
#define MANUAL_TIMEOUT_MS 250U

#define KEY_W 0x01U
#define KEY_S 0x02U
#define KEY_A 0x04U
#define KEY_D 0x08U
#define KEY_MASK (KEY_W | KEY_S | KEY_A | KEY_D)

enum { SERVO_KEEP = 0, SERVO_UP, SERVO_DOWN };

typedef struct {
    uint32_t received_ms;
    uint8_t sequence;
    uint8_t keys;
    uint8_t speed_code;
    uint8_t frame_servo;
    uint8_t pitch_servo;
} ManualCommand;

static RescueParser parser;
static uint8_t rx_byte;
static volatile uint8_t rx_active;
static uint32_t last_byte_ms;
static ManualCommand latest_command;
static volatile uint8_t command_pending;

static uint8_t ready;
static uint32_t last_command_ms;
static float left_target;
static float right_target;

static void ArmReceiver(void)
{
    rx_active = HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) == HAL_OK ||
                huart1.RxState == HAL_UART_STATE_BUSY_RX;
}

void App_Manual_RxCallback(void)
{
    static RescueFrame frame;
    const uint8_t byte = rx_byte;
    const uint32_t now = HAL_GetTick();
    const uint32_t error = huart1.ErrorCode;

    ArmReceiver();
    if (error != HAL_UART_ERROR_NONE) {
        Rescue_ParserInit(&parser);
        return;
    }
    if (now - last_byte_ms >= MANUAL_TIMEOUT_MS) {
        Rescue_ParserInit(&parser);
    }
    last_byte_ms = now;

    const RescueParseResult result = Rescue_ParserFeed(&parser, byte, &frame);
    if (parser.count == 6U && (parser.bytes[3] != MANUAL_CMD_CONTROL ||
                              parser.bytes[5] != MANUAL_CONTROL_SIZE)) {
        Rescue_ParserInit(&parser);
    }
    if (result != RESCUE_PARSE_FRAME || frame.command != MANUAL_CMD_CONTROL ||
        frame.length != MANUAL_CONTROL_SIZE || (frame.payload[0] & ~KEY_MASK) != 0U ||
        frame.payload[1] > MANUAL_MAX_SPEED_CODE || frame.payload[2] > SERVO_DOWN ||
        frame.payload[3] > SERVO_DOWN) {
        return;
    }

    /* 只保留最新的完整状态，主循环不用追赶无线链路积压的旧指令。 */
    latest_command = (ManualCommand){
        .received_ms = now,
        .sequence = frame.sequence,
        .keys = frame.payload[0],
        .speed_code = frame.payload[1],
        .frame_servo = frame.payload[2],
        .pitch_servo = frame.payload[3],
    };
    command_pending = 1U;
}

void App_Manual_ErrorCallback(void)
{
    Rescue_ParserInit(&parser);
    ArmReceiver();
}

static uint8_t TakeCommand(ManualCommand *command)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint8_t pending = command_pending;
    if (pending != 0U) {
        *command = latest_command;
        command_pending = 0U;
    }
    __set_PRIMASK(irq_state);
    return pending;
}

static void SetWheels(float left, float right)
{
    if (left != left_target || right != right_target) {
        left_target = left;
        right_target = right;
        App_Speed_Set(left, right);
    }
}

static void Drive(const ManualCommand *command)
{
    const int forward = ((command->keys & KEY_W) != 0U) - ((command->keys & KEY_S) != 0U);
    const int turn = ((command->keys & KEY_D) != 0U) - ((command->keys & KEY_A) != 0U);
    const float speed = command->speed_code <= MANUAL_LEGACY_MAX_SPEED_CODE
        ? fminf(command->speed_code * WHEEL_PERIMETER / 600.0f, MANUAL_LEGACY_MAX_SPEED_CM_S)
        : MANUAL_LEGACY_MAX_SPEED_CM_S +
          (command->speed_code - MANUAL_LEGACY_MAX_SPEED_CODE) * MANUAL_EXTENDED_SPEED_STEP_CM_S;
    float base = speed * forward;
    float differential = speed * turn;

    if (forward != 0 && turn != 0) {
        /* 组合转弯时外轮用网页选定的转弯轮速，内轮为外轮的一半。 */
        base *= 0.75f;
        differential *= 0.25f;
    }

    SetWheels(base + differential, base - differential);
}

static void SetServo(Servo_t *servo, uint8_t command, float up, float down)
{
    if (command != SERVO_KEEP) {
        const float target = command == SERVO_UP ? up : down;
        if (servo->Angle != target) {
            App_Servo_SetAngle(servo, target);
        }
    }
}

static void ReportStatus(uint8_t sequence)
{
    static uint8_t bytes[RESCUE_FRAME_OVERHEAD + MANUAL_STATUS_SIZE];
    if (huart1.gState != HAL_UART_STATE_READY) {
        return;
    }
    const RescueFrame status = {
        .command = MANUAL_CMD_STATUS,
        .sequence = sequence,
        .length = MANUAL_STATUS_SIZE,
        .payload = {ready, (uint8_t)servo_1.Angle, (uint8_t)servo_2.Angle},
    };
    const size_t length = Rescue_Encode(&status, bytes, sizeof(bytes));
    (void)HAL_UART_Transmit_IT(&huart1, bytes, (uint16_t)length);
}

void App_Manual_Process(void)
{
    if (rx_active == 0U) {
        const uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        ArmReceiver();
        __set_PRIMASK(irq_state);
    }

    ManualCommand command;
    const uint8_t pending = TakeCommand(&command);
    const uint32_t now = HAL_GetTick();
    if (ready != 0U && now - last_command_ms >= MANUAL_TIMEOUT_MS) {
        ready = 0U;
        SetWheels(0.0f, 0.0f);
    }
    if (pending != 0U && now - command.received_ms < MANUAL_TIMEOUT_MS) {
        /* 上电和超时后先收一次全松状态，仍按住的旧方向不会让车重新起步。 */
        if (ready != 0U || command.keys == 0U) {
            ready = 1U;
            last_command_ms = command.received_ms;
            Drive(&command);
            SetServo(&servo_1, command.frame_servo, SERVO1_UP, SERVO1_FALL);
            SetServo(&servo_2, command.pitch_servo, SERVO2_FIND, SERVO2_CHECK);
        }
        ReportStatus(command.sequence);
    }

    if (left_target != 0.0f || right_target != 0.0f) {
        App_Speed_Pro();
    }
}
