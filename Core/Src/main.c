/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>

#include "App_Assist.h"
#include "app_button.h"
#include "app_encoder.h"
#include "app_usart.h"
#include "app_uart_rx.h"
#include "task.h"
#include "drv8701.h"
#include "gx_delay.h"

#include "app_servo.h"
#include "app_motor.h"
#include "app_pwm.h"
#include "app_speed.h"
#include "App_Task.h"
#include "JY901S.h"
#include "rescue_usart2.h"
#include "App_Manual/app_manual.h"
#define RESCUE_MODE_TASK  0  // KEY2 启动比赛
#define RESCUE_MODE_X     1  // KEY2 测试 X
#define RESCUE_MODE_XY    2  // KEY2 测试 XY
#define RESCUE_MODE_WEB   3  // 网页遥控
#define RESCUE_MODE_TURN_TEST 4  // KEY2 按下搜索红区，正视 XY 到位停车

#define RESCUE_MODE_REPEAT_TURN_TEST 5  // KEY2 两次单击启动，停车后通过 Ozone 重测
//repeat_divider_x_px修改中心值，repeat_align_don为0重新开始对准
#define RESCUE_MODE_GREEN_ALIGN_TEST 6  // 检出绿块后自动对准，供视觉 PID 调参
#define RESCUE_MODE_GREEN_SELECT_TEST 7 // KEY2 启动独立物块筛选测试
#define RESCUE_MODE_FOLLOWUP_TEST 8 // KEY2 从正式第二趟寻块开始测试
#define RESCUE_MODE_VIO_SAFE_TEST 9 // USART2 VIO 安全区路线测试
#ifndef RESCUE_MODE
#define RESCUE_MODE RESCUE_MODE_TASK
#endif

#if RESCUE_MODE == RESCUE_MODE_WEB && !defined(RESCUE_MANUAL_CONTROL)
#define RESCUE_MANUAL_CONTROL
#endif
#ifndef RESCUE_MANUAL_CONTROL
#include "oled_hardware_i2c.h"
#endif
#if RESCUE_MODE == RESCUE_MODE_VIO_SAFE_TEST
#include "VioSafeTest/App_VioSafeTest.h"
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VISION_TYPE_PRINT_ENABLE  // 注释此行关闭 50 ms 视觉类别打印。

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/*
 *调试用变量
 */
float duty_l = 0;
float duty_r = 0;
float angle_1 = 0.0f;
float angle_2 = 48.0f;
float angle_3 = 95.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if defined(VISION_TYPE_PRINT_ENABLE) && !defined(RESCUE_MANUAL_CONTROL)
/**
 * @brief 从主循环将最新有效视觉帧的视角和类别通过 USART1 打印为一行。
 * @note 每 50 ms 调用一次。尚无有效帧时打印状态，发送超时沿用串口打印接口。
 */
static void Print_Vision_Types(void)
{
  RescueScene scene;
  if (Rescue_Usart2_GetScene(&scene) == 0U) {
    App_USART1_Printf("[vision] no_valid_frame\r\n");
    return;
  }

  /* 每个条目为三位类别编号和一个分隔逗号预留空间。 */
  char type_list[4U * RESCUE_MAX_OBJECTS + 1U] = "";
  size_t type_list_length = 0U;
  for (uint8_t i = 0U; i < scene.object_count; ++i) {
    type_list_length += (size_t)snprintf(type_list + type_list_length,
                                        sizeof(type_list) - type_list_length,
                                        "%s%u", (i == 0U) ? "" : ",",
                                        (unsigned)scene.objects[i].type);
  }

  App_USART1_Printf("[vision] view=%u types=[%s]\r\n", (unsigned)scene.view_id, type_list);
}
#endif

#if RESCUE_MODE == RESCUE_MODE_VIO_SAFE_TEST
/**
 * @brief 通过 USART1 报告 VIO 测试中新增的 USART2 协议接收错误。
 */
static void Report_Vio_Protocol_Errors(void)
{
  static uint32_t last_parse_errors, last_bad_data, last_dropped;
  const uint32_t parse_errors = Rescue_Usart2_ParseErrorCount();
  const uint32_t bad_data = Rescue_Usart2_BadDataCount();
  const uint32_t dropped = Rescue_Usart2_DroppedCount();

  if (parse_errors != last_parse_errors) {
    App_USART1_Printf("USART2 帧格式或 CRC 校验错误\r\n");
    last_parse_errors = parse_errors;
  }
  if (bad_data != last_bad_data) {
    App_USART1_Printf("USART2 消息类型或载荷不合法\r\n");
    last_bad_data = bad_data;
  }
  if (dropped != last_dropped) {
    App_USART1_Printf("USART2 接收队列已满\r\n");
    last_dropped = dropped;
  }
}
#endif

#if !defined(RESCUE_MANUAL_CONTROL) && (RESCUE_MODE == RESCUE_MODE_TASK || RESCUE_MODE == RESCUE_MODE_FOLLOWUP_TEST)
static void Show_Task_Status(void)
{
  static const uint_least16_t *const labels[] = {
    [TASK_WAIT_START] = u"等待启动",
    [TASK_TURN_45] = u"转向",
    [TASK_FORWARD] = u"定时前进",
    [TASK_FIND_FIVE_FIRST] = u"寻找绿块",
    [TASK_FIND_FIVE] = u"寻找下一批",
    [TASK_CHECK_FIRST] = u"首次复检",
    [TASK_CHECK] = u"后续复检",
    [TASK_FIND_SAFE_SUPPLIES] = u"寻找安全区",
    [TASK_FIND_SAFE_INJURED] = u"寻找伤员区",
    [TASK_END] = u"任务结束",
    [TASK_START_ALIGN_BLOCKS] = u"对准中",
    [TASK_MESS_UP_ALL] = u"复检失败",
    [TASK_SAFE_WAIT_FRAME_UP] = u"等待",
    [TASK_RESTORE_FRONT_VIEW] = u"摄像头回正",
    [TASK_SAFE_FORWARD] = u"定时前进",
    [TASK_SAFE_TURN_OPPOSITE] = u"转向",
    [TASK_SAFE_WAIT_PLACE_VIEW] = u"等待正视",
    [TASK_SAFE_APPROACH_PLACE] = u"前后对准",
    [TASK_SAFE_PAUSE] = u"前进后等待",
    [TASK_SAFE_BACKWARD] = u"向后",
    [TASK_FORWARD_SECOND] = u"第二段直行",
    [TASK_WAIT_FOLLOWUP_VIEW] = u"等待正视",
    [TASK_FOLLOWUP_SIMULATE_PLACE] = u"模拟投放",
    [TASK_START_WAIT_FRAME_DOWN] = u"等待",
    [TASK_START_BACKWARD] = u"向后",
    [TASK_START_TURN_90] = u"左转90度",
    [TASK_START_FORWARD_AFTER_TURN] = u"定时前进",
  };
  static int last_state = -1;
  const TaskDisplayStatus status = App_Task_Get_Display_Status();

  if ((int)status.state != last_state) {
    OLED_ShowChineseLine(0U, labels[status.state]);
    last_state = (int)status.state;
  }
}
#elif !defined(RESCUE_MANUAL_CONTROL) && (RESCUE_MODE == RESCUE_MODE_X || RESCUE_MODE == RESCUE_MODE_XY)
static void Show_Safe_Align_Test_Status(void)
{
  static const uint_least16_t *const labels[] = {
    [SAFE_ALIGN_TEST_IDLE] = u"",
    [SAFE_ALIGN_TEST_SEARCHING] = u"寻找安全区",
    [SAFE_ALIGN_TEST_ALIGNING] = u"对准中",
    [SAFE_ALIGN_TEST_ALIGNED] = u"已到位",
  };
  static SafeAlignTestStatus last_status = SAFE_ALIGN_TEST_IDLE;
  const SafeAlignTestStatus status = App_Get_Safe_Align_Test_Status();

  if (status != last_status) {
    OLED_ShowChineseLine(0U, labels[status]);
    last_status = status;
  }
}
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART6_UART_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM5_Init();
  MX_TIM4_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */

  imu_rx.last_byte_ms = HAL_GetTick();
  (void)App_UartRx_Arm(&imu_rx);

#if RESCUE_MODE == RESCUE_MODE_GREEN_SELECT_TEST && !defined(RESCUE_MANUAL_CONTROL)
  App_Task_Init_WithFrameAngle(SERVO1_FALL);
  App_Green_Select_Test_Init();
#elif RESCUE_MODE == RESCUE_MODE_FOLLOWUP_TEST && !defined(RESCUE_MANUAL_CONTROL)
  App_Task_Followup_Test_Init();
#else
  App_Task_Init();//其他的相关初始化
#endif
#ifndef RESCUE_MANUAL_CONTROL
  OLED_Init();
#endif
  /*
   * TIM1 以 1 MHz 计数并开启更新中断，供 gx_GetUs() 提供
   * 64 位微秒时间戳。TIM1 的自动重装载值为 65535，因此每次
   * 更新中断对应 65536 us 的软件累计。
   */
  /*
   * 启动前显式清零计数器和更新标志，避免个别复位状态下遗留的
   * UIF 标志被 gx_GetUs() 当成一次真实的 16 位计数器溢出。
   */

  HAL_TIM_Base_Start_IT(&htim1);
  uint8_t initial_view_pending = !Rescue_Usart2_Start();
  if (!initial_view_pending) {
    (void)Rescue_Usart2_SendViewContext(GREEN_CAPTURE_FRONT_VIEW_ID, 0);
  }
#if RESCUE_MODE == RESCUE_MODE_VIO_SAFE_TEST
  App_VioSafeTest_Init();
#endif
  App_USART1_Printf("start!\n");
  //Motor_Set_R(-30);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    // PERIODIC_START(PRINTF_ANGLE,50)
    // //App_USART1_Printf("%f,%f,%f,%f\n",speed_l_measure,speed_l_ref,speed_r_measure,speed_r_ref);
    // App_USART1_Printf("%f,%f\n",angle_yaw,angle_yaw_target);
    // PERIODIC_END
    // App_Angle_Pro();
#if RESCUE_MODE != RESCUE_MODE_VIO_SAFE_TEST
    PERIODIC_START(PRINT,50)
    //App_USART1_Printf("%d\n",green_select_test_state);
    PERIODIC_END
#endif
    PERIODIC_START(KEY_DETECT,20)
    App_Button_Proc();
    PERIODIC_END

    PERIODIC_START(Toggle_LED,500)
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    PERIODIC_END

    App_Speed_Pro();

    (void)App_UartRx_Arm(&imu_rx);
    const uint8_t camera_active = Rescue_Usart2_Process();
    if (initial_view_pending && camera_active) {
      (void)Rescue_Usart2_SendViewContext(GREEN_CAPTURE_FRONT_VIEW_ID, 0);
      initial_view_pending = 0U;
    }
    App_Vision_Update();
#if defined(VISION_TYPE_PRINT_ENABLE) && !defined(RESCUE_MANUAL_CONTROL)
    PERIODIC_START(Print_Vision, 50U)
    Print_Vision_Types();
    PERIODIC_END
#endif
#ifdef RESCUE_MANUAL_CONTROL
    App_Manual_Process();
#elif RESCUE_MODE == RESCUE_MODE_VIO_SAFE_TEST
    App_VioSafeTest_Pro();
#elif RESCUE_MODE == RESCUE_MODE_TURN_TEST
    App_Key2_Turn_Test_Pro();
#elif RESCUE_MODE == RESCUE_MODE_REPEAT_TURN_TEST
    App_Key2_Repeat_Turn_Test_Pro();
#elif RESCUE_MODE == RESCUE_MODE_GREEN_ALIGN_TEST
    App_Green_Align_Test_Pro();
#elif RESCUE_MODE == RESCUE_MODE_GREEN_SELECT_TEST
  App_Green_Select_Test_Pro();
#elif RESCUE_MODE == RESCUE_MODE_X || RESCUE_MODE == RESCUE_MODE_XY
    static uint8_t safe_align_test_running = 0U;

    if (key2_flag == 1) {
      key2_flag = 0;
      safe_align_test_running = 1U;
    }

    if (safe_align_test_running != 0U) {
#if RESCUE_MODE == RESCUE_MODE_X
      const uint8_t aligned = App_Align_Safe_X_Pro();
#else
      const uint8_t aligned = App_Align_Safe_XY_Pro();
#endif
      if (aligned == 1U) {
        safe_align_test_running = 0U;
      }
    }
    PERIODIC_START(Safe_Align_OLED, 100U)
    Show_Safe_Align_Test_Status();
    PERIODIC_END
#elif RESCUE_MODE == RESCUE_MODE_TASK || RESCUE_MODE == RESCUE_MODE_FOLLOWUP_TEST
    App_Task_Pro();
    PERIODIC_START(Task_OLED, 100U)
    Show_Task_Status();
    PERIODIC_END
#endif
#if !defined(RESCUE_MANUAL_CONTROL) && RESCUE_MODE == RESCUE_MODE_VIO_SAFE_TEST
    App_UartRx_ReportChinese(&camera_rx, "USART2");
    App_UartRx_ReportChinese(&imu_rx, "USART3");
    Report_Vio_Protocol_Errors();
#elif !defined(RESCUE_MANUAL_CONTROL) && RESCUE_DEBUG_ENABLE
    PERIODIC_START(Camera_Uart_Report, 50U)
    App_UartRx_Report(&camera_rx, "USART2");
    PERIODIC_END
    PERIODIC_START(Imu_Uart_Report, 50U)
    App_UartRx_Report(&imu_rx, "USART3");
    PERIODIC_END
#endif

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART3) {
    const uint8_t byte = imu_rx.byte;
    App_UartRx_ByteSeen(&imu_rx, HAL_GetTick());
    if (huart->ErrorCode == HAL_UART_ERROR_NONE) {
      (void)App_UartRx_Arm(&imu_rx);
      IMU_PutByte(byte);
    }
  } else if (huart->Instance == USART2) {
    /* USART2 的组帧和缓存由协议模块负责；这里不执行电机或舵机动作。 */
    Rescue_Usart2_RxCallback();
#ifdef RESCUE_MANUAL_CONTROL
  } else if (huart->Instance == USART1) {
    App_Manual_RxCallback();
#endif
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    /* ORE 等阻塞错误会结束 HAL 接收；协议模块清掉残帧并重新挂接收。 */
    Rescue_Usart2_ErrorCallback();
  } else if (huart->Instance == USART3) {
    IMU_bufferIdx = 0U;
    App_UartRx_HandleError(&imu_rx);
#ifdef RESCUE_MANUAL_CONTROL
  } else if (huart->Instance == USART1) {
    App_Manual_ErrorCallback();
#endif
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
