/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motors.h"
#include "host_runtime.h"
#include "usart.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static struct host_runtime s_host_runtime;
osThreadId_t hostTaskHandle;
osThreadId_t motorControlTaskHandle;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

static const osThreadAttr_t hostTask_attributes = {
  .name = "hostMotorTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

static const osThreadAttr_t motorControlTask_attributes = {
  .name = "motorControlTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartHostTask(void *argument);
void StartMotorControlTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
}
/* USER CODE END 4 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /*
   * Board 层初始化 RS485、Modbus 和三个电机轴。
   * 总线失败是系统级错误；单轴失败会保留为 NULL 句柄，主机服务仍继续
   * 启动，以便返回该轴 NOT_INITIALIZED 并诊断其他可用轴。
   */
  if (motors_board_init() != MOTOR_OK) {
    Error_Handler();
  }

  {
    struct motor_base *host_axes[HOST_DISPATCH_AXIS_COUNT] = {
      g_motor_stepper_1,
      g_motor_stepper_2,
      g_motor_era
    };

    /* USART1 主机链路在调度器启动前完成绑定并启动 DMA+IDLE 接收。 */
    if (host_runtime_init_async(&s_host_runtime, &huart1, host_axes,
                                HAL_GetTick()) != HOST_RUNTIME_OK) {
      Error_Handler();
    }
  }
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of motorControlTask */
  motorControlTaskHandle = osThreadNew(StartMotorControlTask, NULL,
                                       &motorControlTask_attributes);
  if (motorControlTaskHandle == NULL) {
    /* 调度器尚未启动，当前任务尚未运行，可以安全释放主机运行时。 */
    (void)host_runtime_deinit(&s_host_runtime);
    Error_Handler();
  }

  /* creation of hostMotorTask */
  hostTaskHandle = osThreadNew(StartHostTask, NULL, &hostTask_attributes);
  if (hostTaskHandle == NULL) {
    /* HostTask 创建失败时先撤销 MotorControlTask，再释放其队列和 Worker。 */
    (void)osThreadTerminate(motorControlTaskHandle);
    motorControlTaskHandle = NULL;
    (void)host_runtime_deinit(&s_host_runtime);
    Error_Handler();
  }

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

void StartMotorControlTask(void *argument)
{
  (void)argument;

  for (;;) {
    /* 真正的电机调用只在此任务上下文执行；空闲/忙是正常瞬态。 */
    (void)host_runtime_motor_control_step(&s_host_runtime);
    osDelay(1);
  }
}

void StartHostTask(void *argument)
{
  (void)argument;

  for (;;) {
    (void)host_runtime_poll(&s_host_runtime, HAL_GetTick());
    osDelay(1);
  }
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

