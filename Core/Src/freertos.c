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
#include <string.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motors.h"
#include "host_runtime.h"
#include "diagnostics_worker.h"
#include "demo_axis_sequence.h"
#include "usart.h"
#include "spi.h"
#include "board_pwm_controls.h"
#include "board_services.h"
/* USER CODE END Includes */

extern volatile int32_t g_boot_init_result[3];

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
static struct diagnostics_worker s_diagnostics_worker;
static SemaphoreHandle_t s_diagnostics_mutex;
static volatile uint32_t s_diagnostics_worker_ready;
static volatile uint32_t s_host_runtime_ready;
static volatile uint32_t s_diagnostics_attached;
osThreadId_t hostTaskHandle;
osThreadId_t motorControlTaskHandle;
osThreadId_t hostStorageTaskHandle;
  static const osThreadAttr_t hostStorageTask_attributes = {
    .name = "hostStorageTask",
    .stack_size = 1024 * 6,   /* C8 根因(2KB 溢出)+真机水位(4KB 仅剩 836B) ⇒ 6KB */
    .priority = (osPriority_t) osPriorityBelowNormal,
  };
#if DEMO_AXIS_SEQUENCE
osThreadId_t demoTaskHandle;
  /*
   * 演示任务优先级低于 motorControlTask：电机 Job 由 MotorControlTask
   * 统一执行，演示任务只通过 motor_base 公共接口排队，不抢总线。
   * 栈 3KB：演示任务会经 motor_get_status 下沉到 Modbus 事务层。
   */
  static const osThreadAttr_t demoTask_attributes = {
    .name = "demoAxisSequence",
    .stack_size = 1024 * 3,
    .priority = (osPriority_t) osPriorityBelowNormal,
  };
#endif
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 1024 * 1,   /* P0：512B 过小(仅剩 384B) ⇒ 1KB */
  .priority = (osPriority_t) osPriorityNormal,
};

static const osThreadAttr_t hostTask_attributes = {
  .name = "hostMotorTask",
  .stack_size = 1024 * 6,   /* C8 修复：4KB → 6KB（异步应答路径栈不足） */
  .priority = (osPriority_t) osPriorityAboveNormal,
};

static const osThreadAttr_t motorControlTask_attributes = {
  .name = "motorControlTask",
  .stack_size = 1024 * 8,   /* P0：水位普查显示仅剩 764B(81% 用量) ⇒ 4KB -> 8KB */
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartHostStorageTask(void *argument);
/* 上位机是否有待处理命令；演示任务据此让出总线。 */
bool host_runtime_demo_busy(void);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartHostTask(void *argument);
void StartMotorControlTask(void *argument);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
/*
 * C8 修复：原钩子为空——溢出时静默返回，系统带着已损坏的栈继续运行，
 * 最终踩出 INVSTATE 硬 fault。现在：先记录任务名（供 J-Link 读取定位），
 * 再关中断停住，避免带病运行。
 */
static volatile uint32_t g_stack_overflow_flag = 0U;
static volatile char g_stack_overflow_task[16] = {0};

void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
  uint32_t i;

  (void)xTask;
  if (pcTaskName != NULL) {
    for (i = 0U; i < 15U && pcTaskName[i] != 0; ++i) {
      g_stack_overflow_task[i] = pcTaskName[i];
    }
    g_stack_overflow_task[i] = 0;
  }
  g_stack_overflow_flag = 1U;
  __disable_irq();
  for (;;) {
  }
}

static void diagnostics_lock(void *context)
{
  (void)context;
  (void)xSemaphoreTake(s_diagnostics_mutex, portMAX_DELAY);
}

static void diagnostics_unlock(void *context)
{
  (void)context;
  (void)xSemaphoreGive(s_diagnostics_mutex);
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
   * B0/C9 修复：主机运行时由 HostTask 启动；电机总线和 W25Q64 初始化分别
   * 在调度器启动后的专用任务中执行，避免无设备或总线故障时的阻塞式初始化
   * 延迟主机协议上线。这里只创建任务，不做任何可能阻塞的初始化。
   */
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
  /* W25Q64/SPI transactions run outside the protocol task. */
  {
    hostStorageTaskHandle = osThreadNew(StartHostStorageTask, NULL,
                                        &hostStorageTask_attributes);
    if (hostStorageTaskHandle == NULL) {
      (void)osThreadTerminate(hostTaskHandle);
      hostTaskHandle = NULL;
      (void)osThreadTerminate(motorControlTaskHandle);
      motorControlTaskHandle = NULL;
      (void)host_runtime_deinit(&s_host_runtime);
      if (s_diagnostics_mutex != NULL) {
        vSemaphoreDelete(s_diagnostics_mutex);
        s_diagnostics_mutex = NULL;
      }
      Error_Handler();
    }
  }

#if DEMO_AXIS_SEQUENCE
  /*
   * 上电演示：任务自己轮询 Board 层发布的轴指针，等不到就自行退出，
   * 不影响正常协议功能。
   * 注意：不能在调度器启动前把 g_motor_* 复制到本地数组——这些指针要等
   * motors_board_init_axis() 里 motor_init() 成功之后才会被赋值，此处仍为
   * NULL。因此把 NULL 传给任务，由任务每轮重新读取全局指针。
   */
  demoTaskHandle = osThreadNew(demo_axis_sequence_task, NULL,
                               &demoTask_attributes);
  /* 演示任务创建失败不阻断系统启动，只是本次上电不执行演示。 */
#endif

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

/* ===== 启动编排：协议先上线，电机和存储在各自任务中后台就绪 ===== */
#define MOTOR_AXIS_COUNT                 3U
#define MOTOR_AXIS_RETRY_INITIAL_MS     1000U
#define MOTOR_AXIS_RETRY_MAX_MS        30000U
#define MOTOR_INIT_GATE_RECHECK_MS       100U
/* Strict ordering: retry the current axis up to this many consecutive
 * failures before letting the next axis have a turn. */
#define MOTOR_AXIS_STRICT_MAX_FAILURES     3U
#define STORAGE_RETRY_INITIAL_MS       1000U
#define STORAGE_RETRY_MAX_MS           30000U

#define MOTOR_GATE_WORKER_ACTIVE         (1U << 0)
#define MOTOR_GATE_SAFETY_PENDING        (1U << 1)
#define MOTOR_GATE_CANCEL_PENDING       (1U << 2)
#define MOTOR_GATE_COMPLETION_PENDING   (1U << 3)
#define MOTOR_GATE_NOT_IDLE             (1U << 4)
#define MOTOR_GATE_PHYSICAL_RUNNING     (1U << 5)
#define MOTOR_GATE_STATUS_READ_FAILED   (1U << 6)
#define MOTOR_GATE_SHADOW_MOTION        (1U << 7)

/* 临时诊断全局量（C9/诊断就绪定位用，非产品代码） */
volatile int32_t g_dbg_ready_a = -1;   /* HostTask 绑定诊断服务时的 diagnostics_ready */
volatile int32_t g_dbg_err_a = -99;    /* 入口处的 last_error */
volatile int32_t g_dbg_ready_b = -1;   /* 落盘之后的 diagnostics_ready */
volatile int32_t g_dbg_err_b = -99;    /* 落盘之后的 last_error */
volatile int32_t g_dbg_persist_rc = -99;
volatile int32_t g_dbg_recover_rc = -99;
volatile int32_t g_dbg_migration_rc = -99;
volatile int32_t g_dbg_boot_rc = -99;
volatile int32_t g_dbg_storage_step_rc = -99;
volatile int32_t g_dbg_host_attach_rc = -99;
volatile int32_t g_dbg_motor_step_rc = -99;
volatile int32_t g_dbg_motor_axis_rc[MOTOR_AXIS_COUNT] = {-99, -99, -99};
volatile int32_t g_dbg_motor_axis_attach_rc[MOTOR_AXIS_COUNT] = {-99, -99, -99};
volatile int32_t g_dbg_slave_scan_rc[8] = {-99, -99, -99, -99, -99, -99, -99, -99};
#define G_DBG_KM_REG_COUNT 23
volatile int32_t g_dbg_km_rc[2][G_DBG_KM_REG_COUNT];
volatile uint32_t g_dbg_km_val[2][G_DBG_KM_REG_COUNT];
volatile int32_t g_dbg_era_rc[8];
volatile uint32_t g_dbg_era_val[8];
volatile uint32_t g_dbg_motor_init_gate_block_reason = 0U;
volatile uint32_t g_dbg_canary = 0;   /* C8 调试：金丝雀触发槽位(0=未触发) */
volatile uint32_t g_dbg_guard_addr = 0;
/* C8 后续：任务栈水位普查（单位：字，1 字 = 4 字节；越小越危险） */
volatile uint32_t g_hwm_default = 0xFFFFFFFFu;
volatile uint32_t g_hwm_motor = 0xFFFFFFFFu;
volatile uint32_t g_hwm_host = 0xFFFFFFFFu;
volatile uint32_t g_hwm_storage = 0xFFFFFFFFu;
volatile uint32_t g_hwm_boot = 0xFFFFFFFFu;   /* 后台启动路径完成时的快照 */
volatile uint32_t g_hwm_count = 0;   /* 各任务据此等待初始化完成 */

static uint8_t s_motor_axis_attached[MOTOR_AXIS_COUNT];
static uint8_t s_motor_axis_fail_streak[MOTOR_AXIS_COUNT];
static bool s_slave_scan_done = false;
static uint8_t s_motor_axis_cursor;
static uint32_t s_motor_axis_next_retry_ms[MOTOR_AXIS_COUNT];
static uint32_t s_motor_axis_retry_ms[MOTOR_AXIS_COUNT] = {
  MOTOR_AXIS_RETRY_INITIAL_MS,
  MOTOR_AXIS_RETRY_INITIAL_MS,
  MOTOR_AXIS_RETRY_INITIAL_MS
};
static uint32_t s_motor_gate_next_check_ms;
static uint32_t s_motor_gate_cached_reason;
static uint8_t s_motor_gate_cached_valid;

static uint8_t s_storage_migration_done;
static uint8_t s_storage_reset_done;

static struct motor_base *motor_for_axis(uint8_t logical_axis)
{
  switch (logical_axis) {
  case 1U: return g_motor_stepper_1;
  case 2U: return g_motor_stepper_2;
  case 3U: return g_motor_era;
  default: return NULL;
  }
}

static int host_runtime_boot_init(void)
{
  struct motor_base *host_axes[HOST_DISPATCH_AXIS_COUNT] = {0};
  struct host_runtime_config runtime_config = {0};
  board_pwm_controls_init(HAL_GetTick());
  runtime_config.dc_motor = board_pwm_grinder();
  runtime_config.vehicle = board_pwm_vehicle();

  /* 协议服务只依赖已完成 GPIO 安全初始化的辅助 IO；诊断存储稍后装配。 */
  if (board_services_aux_io_is_ready()) {
    runtime_config.aux_io = board_services_aux_io();
  }
  return host_runtime_init_async_with_config(&s_host_runtime, &huart1,
                                             host_axes, HAL_GetTick(),
                                             &runtime_config);
}

static int time_reached(uint32_t now_ms, uint32_t deadline_ms)
{
  return (int32_t)(now_ms - deadline_ms) >= 0;
}

static uint32_t retry_backoff_next(uint32_t current_ms, uint32_t max_ms)
{
  if (current_ms >= max_ms / 2U) return max_ms;
  return current_ms * 2U;
}

static void motor_axis_schedule_retry(uint8_t axis_index, uint32_t now_ms)
{
  uint32_t delay_ms = s_motor_axis_retry_ms[axis_index];

  s_motor_axis_next_retry_ms[axis_index] = now_ms + delay_ms;
  s_motor_axis_retry_ms[axis_index] =
      retry_backoff_next(delay_ms, MOTOR_AXIS_RETRY_MAX_MS);
}

static void motor_axis_mark_ready(uint8_t axis_index)
{
  s_motor_axis_attached[axis_index] = 1U;
  s_motor_axis_fail_streak[axis_index] = 0U;
  s_motor_axis_next_retry_ms[axis_index] = 0U;
  s_motor_axis_retry_ms[axis_index] = MOTOR_AXIS_RETRY_INITIAL_MS;
}

/*
 * 轴初始化顺序：严格按 1→2→3，前一个轴不成功就继续重试它。
 * 这样边际总线上能把有限的重试机会集中在一个轴上，尽快拿到
 * 一笔干净事务。连续失败达到上限后让位给下一个轴，避免某台
 * 真正缺失的驱动器把后面的轴永久堵死（与“单轴失败隔离”一致）。
 */
static void motor_axis_retry_or_advance(uint8_t axis_index)
{
  if (s_motor_axis_fail_streak[axis_index] < MOTOR_AXIS_STRICT_MAX_FAILURES) {
    ++s_motor_axis_fail_streak[axis_index];
    s_motor_axis_cursor = axis_index;
    return;
  }
  s_motor_axis_fail_streak[axis_index] = 0U;
  s_motor_axis_cursor = (uint8_t)((axis_index + 1U) % MOTOR_AXIS_COUNT);
}

static uint32_t motor_init_gate_reason(void)
{
  const struct host_motor_async_port *port = &s_host_runtime.motor_async_port;
  uint32_t reason = 0U;
  uint8_t axis;

  if (!host_motor_async_port_is_initialized(port)) {
    return MOTOR_GATE_WORKER_ACTIVE;
  }
  if (port->executing) reason |= MOTOR_GATE_WORKER_ACTIVE;
  if (port->pending_cancel_valid) reason |= MOTOR_GATE_CANCEL_PENDING;
  if (port->pending_completion_valid ||
      host_motor_worker_pending_completions(&port->worker) != 0U) {
    reason |= MOTOR_GATE_COMPLETION_PENDING;
  }
  if (host_motor_worker_pending_safety(&port->worker) != 0U) {
    reason |= MOTOR_GATE_SAFETY_PENDING;
  }
  if (host_motor_worker_pending_normal(&port->worker) != 0U) {
    reason |= MOTOR_GATE_WORKER_ACTIVE;
  }
  if (!host_motor_worker_is_idle(&port->worker)) {
    reason |= MOTOR_GATE_NOT_IDLE;
  }

  /*
   * Worker idle only means no queued/executing job.  It does not prove that
   * an already connected axis has stopped on the physical bus.  Query each
   * connected axis before touching a previously offline axis.  This is
   * deliberately conservative: a status read error blocks discovery.
   */
  for (axis = 1U; axis <= MOTOR_AXIS_COUNT; ++axis) {
    struct motor_base *motor = motor_for_axis(axis);
    struct motor_status status;
    int ret;

    if (motor == NULL) continue;
    if (motor->motion_requested) {
      reason |= MOTOR_GATE_SHADOW_MOTION;
    }
    memset(&status, 0, sizeof(status));
    ret = motor_get_status(motor, &status);
    if (ret != MOTOR_OK) {
      reason |= MOTOR_GATE_STATUS_READ_FAILED;
      continue;
    }
    if ((status.state_flags & (MOTOR_STATE_RUNNING | MOTOR_STATE_BUSY)) != 0U) {
      reason |= MOTOR_GATE_PHYSICAL_RUNNING;
    }
  }
  return reason;
}

static int motor_init_gate_allows(uint32_t now_ms)
{
  if (s_motor_gate_cached_valid &&
      !time_reached(now_ms, s_motor_gate_next_check_ms)) {
    return s_motor_gate_cached_reason == 0U;
  }

  s_motor_gate_cached_reason = motor_init_gate_reason();
  s_motor_gate_cached_valid = 1U;
  s_motor_gate_next_check_ms = now_ms + MOTOR_INIT_GATE_RECHECK_MS;
  g_dbg_motor_init_gate_block_reason = s_motor_gate_cached_reason;
  return s_motor_gate_cached_reason == 0U;
}

static void storage_worker_dispose(void)
{
  s_diagnostics_worker_ready = 0U;
  s_diagnostics_attached = 0U;
  memset(&s_diagnostics_worker, 0, sizeof(s_diagnostics_worker));
  if (s_diagnostics_mutex != NULL) {
    vSemaphoreDelete(s_diagnostics_mutex);
    s_diagnostics_mutex = NULL;
  }
  board_services_deinit_storage();
}

static int storage_worker_try_start(void)
{
  int ret;

  ret = board_services_init_storage(&hspi2, GPIOB, GPIO_PIN_12);
  g_boot_init_result[2] = ret;
  g_dbg_recover_rc = BOARD_SERVICES_OK;
  if (ret != BOARD_SERVICES_OK && board_services_w25q64_is_present()) {
    g_dbg_recover_rc = board_services_recover_journal();
    if (g_dbg_recover_rc == BOARD_SERVICES_OK) {
      ret = BOARD_SERVICES_OK;
      g_boot_init_result[2] = ret;
    }
  }

  g_dbg_ready_a = (int32_t)board_services_diagnostics_is_ready();
  g_dbg_err_a = board_services_last_error();
  if (ret != BOARD_SERVICES_OK || !board_services_diagnostics_is_ready()) {
    ret = ret != BOARD_SERVICES_OK ? ret : BOARD_SERVICES_ERR_DIAGNOSTICS;
    goto fail;
  }

  s_diagnostics_mutex = xSemaphoreCreateMutex();
  if (s_diagnostics_mutex == NULL) {
    ret = BOARD_SERVICES_ERR_DIAGNOSTICS;
    goto fail;
  }
  diagnostics_worker_init(&s_diagnostics_worker,
                          board_services_diagnostics());
  ret = diagnostics_worker_bind_lock(&s_diagnostics_worker,
                                     diagnostics_lock,
                                     diagnostics_unlock,
                                     NULL);
  if (ret != DIAGNOSTICS_OK) {
    ret = BOARD_SERVICES_ERR_DIAGNOSTICS;
    goto fail;
  }

  /*
   * Worker readiness is independent from migration/reset persistence.  A
   * migration failure must not make HostTask believe that the worker does
   * not exist; StorageTask retries those operations independently below.
   */
  s_diagnostics_worker_ready = 1U;
  g_dbg_ready_b = (int32_t)board_services_diagnostics_is_ready();
  g_dbg_err_b = board_services_last_error();
  g_boot_init_result[2] = BOARD_SERVICES_OK;
  return BOARD_SERVICES_OK;

fail:
  storage_worker_dispose();
  g_dbg_ready_b = (int32_t)board_services_diagnostics_is_ready();
  g_dbg_err_b = ret;
  g_boot_init_result[2] = ret;
  return ret;
}

static void motor_control_try_init_one_axis(uint32_t now_ms)
{
  uint8_t offset;

  for (offset = 0U; offset < MOTOR_AXIS_COUNT; ++offset) {
    uint8_t axis_index = (uint8_t)((s_motor_axis_cursor + offset) %
                                   MOTOR_AXIS_COUNT);
    uint8_t logical_axis = (uint8_t)(axis_index + 1U);
    struct motor_base *motor = motor_for_axis(logical_axis);
    int ret;

    if (s_motor_axis_attached[axis_index] != 0U) continue;
    if (motor == NULL && !time_reached(now_ms,
                                       s_motor_axis_next_retry_ms[axis_index])) {
      continue;
    }
    if (!motor_init_gate_allows(now_ms)) {
      return;
    }

    if (motor == NULL) {
      /* At most one bus probe/axis construction attempt per task iteration. */
      ret = motors_board_init_axis(logical_axis);
      g_dbg_motor_axis_rc[axis_index] = ret;
      s_motor_gate_cached_valid = 0U;
      motor = motor_for_axis(logical_axis);
      if (ret != MOTOR_OK || motor == NULL) {
        motor_axis_retry_or_advance(axis_index);
        motor_axis_schedule_retry(axis_index, now_ms);
        return;
      }
    }

    ret = host_runtime_attach_motor_axis(&s_host_runtime, logical_axis, motor);
    g_dbg_motor_axis_attach_rc[axis_index] = ret;
    s_motor_gate_cached_valid = 0U;
    if (ret == HOST_RUNTIME_OK) {
      motor_axis_mark_ready(axis_index);
      s_motor_axis_cursor = (uint8_t)((axis_index + 1U) % MOTOR_AXIS_COUNT);
    } else {
      /* The motor object is retained; only the runtime attachment is retried. */
      motor_axis_retry_or_advance(axis_index);
      motor_axis_schedule_retry(axis_index, now_ms);
    }
    return;
  }
}

void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    /* C8 后续：周期采样各任务栈剩余水位（字），取历史最小值 */
    g_hwm_default = uxTaskGetStackHighWaterMark((TaskHandle_t)defaultTaskHandle);
    g_hwm_motor = uxTaskGetStackHighWaterMark((TaskHandle_t)motorControlTaskHandle);
    g_hwm_host = uxTaskGetStackHighWaterMark((TaskHandle_t)hostTaskHandle);
    g_hwm_storage = uxTaskGetStackHighWaterMark((TaskHandle_t)hostStorageTaskHandle);
    ++g_hwm_count;
    osDelay(200);
  }
  /* USER CODE END StartDefaultTask */
}

void StartMotorControlTask(void *argument)
{
  uint32_t now_ms;

  (void)argument;

  /*
   * HostTask owns runtime boot.  MotorControlTask only consumes the already
   * published runtime and performs one bounded motor-control step per loop.
   */
  for (;;) {
    if (s_host_runtime_ready == 0U) {
      osDelay(1);
      continue;
    }

    /* One-shot debug: which slave IDs answer on the RS485 bus. */
    if (!s_slave_scan_done) {
      motors_board_debug_scan(g_dbg_slave_scan_rc, 8U);
      motors_board_debug_read_km(1U, g_dbg_km_rc[0], g_dbg_km_val[0],
                                 G_DBG_KM_REG_COUNT);
      motors_board_debug_read_km(2U, g_dbg_km_rc[1], g_dbg_km_val[1],
                                 G_DBG_KM_REG_COUNT);
      motors_board_debug_read_era(3U, g_dbg_era_rc, g_dbg_era_val, 8U);
      s_slave_scan_done = true;
    }

    /* 真正的电机调用只在此任务上下文执行；返回值保留供诊断读取。 */
    now_ms = HAL_GetTick();
    g_dbg_motor_step_rc = host_runtime_motor_control_step(&s_host_runtime, now_ms);
    motor_control_try_init_one_axis(now_ms);
    osDelay(1);
  }
}

/*
 * 该作业是否会与演示争用电机控制权。
 *
 * 查询类（GET_STATUS / GET_MODE / GET_DEVICE_INFO / READ_REGISTER）和
 * CLEAR_WATCHDOG 只是读状态或清锁存，不与演示的运动冲突，不应打断演示；
 * 使能、禁用、停止、运动、改速度/模式等才需要让路。
 */
static bool demo_job_claims_motor(enum host_motor_job_operation operation)
{
  switch (operation) {
  case HOST_MOTOR_JOB_ENABLE:
  case HOST_MOTOR_JOB_DISABLE:
  case HOST_MOTOR_JOB_STOP:
  case HOST_MOTOR_JOB_STOP_ALL:
  case HOST_MOTOR_JOB_MOVE_RELATIVE:
  case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
  case HOST_MOTOR_JOB_MOVE_RELATIVE_DEGREES:
  case HOST_MOTOR_JOB_MOVE_ABSOLUTE_DEGREES:
  case HOST_MOTOR_JOB_SET_VELOCITY:
  case HOST_MOTOR_JOB_SET_MODE:
  case HOST_MOTOR_JOB_SET_POSITION:
  case HOST_MOTOR_JOB_SET_ZERO:
  case HOST_MOTOR_JOB_CLEAR_FAULT:
    return true;
  default:
    return false;
  }
}

bool host_runtime_demo_busy(void)
{
  struct host_service *service = &s_host_runtime.service;

  if (s_host_runtime_ready == 0U) {
    /* 运行时还没起来时不构成竞争，允许演示继续等轴就绪。 */
    return false;
  }

  /*
   * 只有“会与演示争用电机控制权”的上位机命令才让路。
   *
   * 不能把所有待处理作业都算进来：
   *   - 固件每 500 ms 提交的内部状态采样作业会让 Worker 经常处于忙状态；
   *   - 台架没有上位机心跳时通信看门狗会锁存并提交内部 STOP 作业；
   *   - 上位机常见的 CLEAR_WATCHDOG / GET_STATUS 轮询也不控制运动。
   * 把这些都当成“上位机占用”，演示会在启动阶段就被反复打断而退出。
   */
  if (service->pending_command_valid &&
      demo_job_claims_motor(service->pending_command.operation)) {
    return true;
  }
  if (service->pending_user_safety_valid &&
      demo_job_claims_motor(service->pending_user_safety.operation)) {
    return true;
  }
  return false;
}

void StartHostTask(void *argument)
{
  uint32_t boot_retry_ms = STORAGE_RETRY_INITIAL_MS;
  uint32_t next_boot_ms = 0U;
  uint32_t attach_retry_ms = STORAGE_RETRY_INITIAL_MS;
  uint32_t next_attach_ms = 0U;

  (void)argument;

  for (;;) {
    volatile uint32_t guard[16];
    uint32_t i;
    uint32_t now_ms = HAL_GetTick();

    /* Protocol runtime comes up independently of motors and W25Q64. */
    if (s_host_runtime_ready == 0U) {
      if (time_reached(now_ms, next_boot_ms)) {
        g_dbg_boot_rc = host_runtime_boot_init();
        if (g_dbg_boot_rc == HOST_RUNTIME_OK) {
#if DEMO_AXIS_SEQUENCE
          /* 演示模式：没有上位机发心跳，由固件自己维持租约，
           * 避免通信看门狗锁存后下发内部 STOP_ALL 打断演示动作。 */
          host_service_set_watchdog_keepalive(&s_host_runtime.service, true);
#endif
          s_host_runtime_ready = 1U;
          boot_retry_ms = STORAGE_RETRY_INITIAL_MS;
        } else {
          (void)host_runtime_deinit(&s_host_runtime);
          next_boot_ms = now_ms + boot_retry_ms;
          boot_retry_ms = retry_backoff_next(boot_retry_ms,
                                             STORAGE_RETRY_MAX_MS);
        }
      }
      osDelay(1);
      continue;
    }

    /* Bind diagnostics only after both runtime and StorageTask are ready. */
    if (s_diagnostics_attached == 0U &&
        s_diagnostics_worker_ready != 0U &&
        time_reached(now_ms, next_attach_ms)) {
      struct diagnostics *diagnostics = board_services_diagnostics();

      if (diagnostics != NULL) {
        g_dbg_host_attach_rc = host_runtime_attach_diagnostics_worker(
            &s_host_runtime, diagnostics, &s_diagnostics_worker);
        if (g_dbg_host_attach_rc == HOST_RUNTIME_OK) {
          s_diagnostics_attached = 1U;
          attach_retry_ms = STORAGE_RETRY_INITIAL_MS;
        } else {
          next_attach_ms = now_ms + attach_retry_ms;
          attach_retry_ms = retry_backoff_next(attach_retry_ms,
                                               STORAGE_RETRY_MAX_MS);
        }
      }
    }

    /* C8 调试：本帧金丝雀 */
    for (i = 0U; i < 16U; ++i) {
      guard[i] = 0x5A5A5A5AU;
    }
    g_dbg_guard_addr = (uint32_t)(uintptr_t)&guard[0];

    (void)host_runtime_poll(&s_host_runtime, now_ms);

    for (i = 0U; i < 16U; ++i) {
      if (guard[i] != 0x5A5A5A5AU) {
        g_dbg_canary = i + 1U;      /* 记录被踩槽位，然后停住 */
        __disable_irq();
        for (;;) {
        }
      }
    }
    osDelay(1);
  }
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void StartHostStorageTask(void *argument)
{
  uint32_t worker_retry_ms = STORAGE_RETRY_INITIAL_MS;
  uint32_t next_worker_retry_ms = 0U;
  uint32_t migration_retry_ms = STORAGE_RETRY_INITIAL_MS;
  uint32_t next_migration_retry_ms = 0U;
  uint32_t reset_retry_ms = STORAGE_RETRY_INITIAL_MS;
  uint32_t next_reset_retry_ms = 0U;

  (void)argument;

  for (;;) {
    uint32_t now_ms = HAL_GetTick();

    /* StorageTask is the sole owner of storage init/recovery and worker I/O. */
    if (s_diagnostics_worker_ready == 0U) {
      if (time_reached(now_ms, next_worker_retry_ms)) {
        int ret = storage_worker_try_start();

        if (ret == BOARD_SERVICES_OK) {
          worker_retry_ms = STORAGE_RETRY_INITIAL_MS;
          s_storage_migration_done = 0U;
          s_storage_reset_done = 0U;
          migration_retry_ms = STORAGE_RETRY_INITIAL_MS;
          reset_retry_ms = STORAGE_RETRY_INITIAL_MS;
          next_migration_retry_ms = now_ms;
          next_reset_retry_ms = now_ms;
        } else {
          next_worker_retry_ms = now_ms + worker_retry_ms;
          worker_retry_ms = retry_backoff_next(worker_retry_ms,
                                               STORAGE_RETRY_MAX_MS);
        }
      }
      osDelay(10);
      continue;
    }

    /* Migration and reset persistence have independent, slow retry schedules. */
    if (s_storage_migration_done == 0U &&
        time_reached(now_ms, next_migration_retry_ms)) {
      g_dbg_migration_rc = diagnostics_worker_complete_migration(
          &s_diagnostics_worker);
      if (g_dbg_migration_rc == DIAGNOSTICS_OK) {
        s_storage_migration_done = 1U;
        migration_retry_ms = STORAGE_RETRY_INITIAL_MS;
      } else {
        next_migration_retry_ms = now_ms + migration_retry_ms;
        migration_retry_ms = retry_backoff_next(migration_retry_ms,
                                                 STORAGE_RETRY_MAX_MS);
      }
    }
    if (s_storage_migration_done != 0U &&
        s_storage_reset_done == 0U &&
        time_reached(now_ms, next_reset_retry_ms)) {
      g_dbg_persist_rc = board_services_persist_reset_reason();
      if (g_dbg_persist_rc == BOARD_SERVICES_OK) {
        s_storage_reset_done = 1U;
        reset_retry_ms = STORAGE_RETRY_INITIAL_MS;
      } else {
        next_reset_retry_ms = now_ms + reset_retry_ms;
        reset_retry_ms = retry_backoff_next(reset_retry_ms,
                                            STORAGE_RETRY_MAX_MS);
      }
    }

    /* Bounded worker progress; maintenance failures do not disable the worker. */
    g_dbg_storage_step_rc = diagnostics_worker_step_at(
        &s_diagnostics_worker, now_ms);
    g_dbg_ready_b = (int32_t)board_services_diagnostics_is_ready();
    g_dbg_err_b = board_services_last_error();
    osDelay(10);
  }
}

/* USER CODE END Application */
