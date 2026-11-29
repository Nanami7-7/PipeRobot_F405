/**
 * @file    host_runtime.h
 * @brief   STM32 主机电机服务运行时胶水层。
 *
 * 本模块把平台无关的 host_service、单所有者电机 Worker 和 USART1 DMA+IDLE
 * 适配层连接起来。可选的辅助 IO、诊断存储和健康/IWDG 通过显式依赖表接入，
 * 不在运行时推断板级引脚，也不直接依赖 RTOS 或具体 IWDG HAL。
 */
#ifndef HOST_RUNTIME_H
#define HOST_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>

#include "aux_io.h"
#include "diagnostics.h"
#include "host_motor_executor.h"
#include "host_motor_async_port.h"
#include "host_motor_port.h"
#include "host_motor_worker.h"
#include "host_service.h"
#include "host_transport_stm32.h"

#ifdef __cplusplus
extern "C" {
#endif

enum host_runtime_error {
    HOST_RUNTIME_OK = 0,
    HOST_RUNTIME_STATUS_DROPPED = 1,
    HOST_RUNTIME_ERR_INVALID_ARGUMENT = -1,
    HOST_RUNTIME_ERR_NOT_INITIALIZED = -2,
    HOST_RUNTIME_ERR_ALREADY_INITIALIZED = -3,
    HOST_RUNTIME_ERR_NOT_SUPPORTED = -4,
    HOST_RUNTIME_MOTOR_IDLE = 2,
    HOST_RUNTIME_MOTOR_BUSY = 3
};

/* 健康依赖收到的 component 值与 host_health_watchdog 的公共位定义一致。 */
#define HOST_RUNTIME_HEALTH_COMPONENT_HOST_SERVICE UINT32_C(0x00000001)
#define HOST_RUNTIME_HEALTH_COMPONENT_MOTOR_TASK UINT32_C(0x00000002)
#define HOST_RUNTIME_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE UINT32_C(0x00000004)
#define HOST_RUNTIME_HEALTH_PROGRESS_WINDOW_MS UINT32_C(500)

/*
 * 可注入的运行时依赖生命周期。context 由调用方拥有；回调可以是实际
 * aux/diagnostics/IWDG 适配器，也可以是纯 C mock。init 返回 0 才会继续
 * 后续初始化；poll 在运行时任务上下文执行；deinit 失败时保留依赖状态，
 * 允许调用方再次 host_runtime_deinit() 重试。
 */
typedef int (*host_runtime_dependency_init_fn)(void *context,
                                                uint32_t now_ms);
typedef int (*host_runtime_dependency_deinit_fn)(void *context);
typedef int (*host_runtime_dependency_poll_fn)(void *context,
                                                uint32_t now_ms);
typedef int (*host_runtime_dependency_mark_progress_fn)(void *context,
                                                         uint32_t component,
                                                         uint32_t now_ms);

struct host_runtime_dependency {
    void *context;
    host_runtime_dependency_init_fn init;
    host_runtime_dependency_deinit_fn deinit;
    host_runtime_dependency_poll_fn poll;
    /* 仅 health_dependency 使用；其他依赖可置 NULL。 */
    host_runtime_dependency_mark_progress_fn mark_progress;
};

/*
 * 可选组件装配配置：
 * - aux_io/diagnostics 是 host_service 的 typed attachment；传 NULL 表示
 *   不接入该扩展，host service 仍可运行基础电机协议。
 * - dependency 提供其初始化、轮询、清理和（健康依赖的）推进通知。
 * - runtime 从不猜测 Q0.0/Q0.1/Q0.2 的端口、引脚或有效电平；真实板级
 *   映射必须由 aux_io dependency 自己通过 aux_io_config 提供。
 */
struct host_runtime_config {
    struct vehicle_drive *vehicle;
    struct dc_motor *dc_motor;
    struct aux_io *aux_io;
    struct diagnostics *diagnostics;
    struct host_runtime_dependency aux_io_dependency;
    struct host_runtime_dependency diagnostics_storage_dependency;
    struct host_runtime_dependency health_dependency;
};

struct host_runtime {
    struct vehicle_drive default_vehicle;
    struct vehicle_drive *vehicle;
    struct dc_motor default_dc_motor;
    struct dc_motor *dc_motor;
    SemaphoreHandle_t dc_mutex;
    /* 当前运行时拥有同步兼容组件或异步 Port；Worker 只在唯一执行上下文访问。 */
    struct host_motor_worker motor_worker;
    struct host_motor_executor motor_executor;
    struct host_motor_job_port motor_job_port;
    struct host_motor_sync_port motor_sync_port;
    struct host_motor_async_port motor_async_port;

    struct host_service service;
    struct host_transport_stm32 transport_stm32;
    struct host_transport_stm32 transport_stm32_2;

    /* 可选的 board-neutral 扩展；对象由调用方拥有，runtime 只管理装配关系。 */
    struct aux_io *aux_io;
    struct diagnostics *diagnostics;
    struct host_runtime_dependency aux_io_dependency;
    struct host_runtime_dependency diagnostics_storage_dependency;
    struct host_runtime_dependency health_dependency;

    /* 部分初始化失败时保留各层生命周期状态，允许显式 deinit 重试清理。 */
    uint8_t worker_ready;
    uint8_t executor_ready;
    uint8_t executor_bound;
    uint8_t sync_port_ready;
    uint8_t async_port_ready;
    uint8_t service_ready;
    uint8_t transport_ready;
    uint8_t transport2_ready;
    uint8_t aux_io_attached;
    uint8_t diagnostics_attached;
    uint8_t aux_dependency_ready;
    uint8_t diagnostics_dependency_ready;
    uint8_t health_dependency_ready;
    uint8_t initialized;
    uint32_t last_now_ms;
    uint32_t health_progress_seen_mask;
    uint32_t health_last_progress_ms[3];
    int last_error;
};

/*
 * 无可选扩展的兼容初始化入口。它不会创建或推断任何 GPIO 配置，保持
 * 旧调用方行为；需要 aux/diagnostics/health 时使用 *_with_config 入口。
 */
int host_runtime_init(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms);

int host_runtime_init_with_config(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms,
    const struct host_runtime_config *config);

/*
 * 初始化真正的跨任务 Job Port。HostTask 只负责 USART1/协议服务，
 * MotorControlTask 必须周期调用 host_runtime_motor_control_step() 执行
 * 已入队的电机 Job。该接口与 host_runtime_init() 互斥，不能重复调用。
 */
int host_runtime_init_async(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms);

int host_runtime_init_async_with_config(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms,
    const struct host_runtime_config *config);

/*
 * 停止并按依赖逆序解除 USART1、可选扩展、同步/异步 Port、Executor 和
 * Worker。调用前必须停止所有使用该运行时的任务；部分 init 失败后也可
 * 调用以重试回滚。aux IO 清理至少请求方向输出停止，补光灯不被隐式关闭。
 */
int host_runtime_deinit(struct host_runtime *runtime);

/* Attach a newly initialized Modbus axis to the running async runtime. */
int host_runtime_attach_motor_axis(struct host_runtime *runtime,
                                   uint8_t logical_axis,
                                   struct motor_base *motor);

/* Attach diagnostics after the storage owner has initialized its worker. */
int host_runtime_attach_diagnostics_worker(
    struct host_runtime *runtime,
    struct diagnostics *diagnostics,
    struct diagnostics_worker *worker);

/*
 * 在当前唯一的 Host Runtime 轮询上下文执行一次完整轮询：
 * 1. 交接 DMA/IDLE 收到的字节块；
 * 2. 准备并通过同步 Job Port 执行电机命令及状态采样；
 * 3. 轮询可选诊断/健康依赖；
 * 4. 尝试发送待发送响应或状态上报。
 * 该接口适用于同步兼容入口；异步入口中 HostTask 不执行电机 Job，
 * 由 host_runtime_motor_control_step() 所在任务消费队列。
 */
int host_runtime_poll(struct host_runtime *runtime, uint32_t now_ms);

/* 在健康依赖存在时，显式报告一个任务/组件已经推进。 */
int host_runtime_mark_health_progress(struct host_runtime *runtime,
                                      uint32_t component,
                                      uint32_t now_ms);

/* Must be called from the same task context as host_runtime_poll(). */
int host_runtime_freeze_prefault(struct host_runtime *runtime);
/* The caller owns serialization with host_runtime_poll(). */
int host_runtime_read_prefault_snapshot(
    const struct host_runtime *runtime,
    struct diagnostics_prefault_sample *out,
    size_t capacity,
    size_t *out_count);

/*
 * 在唯一的 MotorControlTask 上下文执行至多一笔 Job。
 * HOST_RUNTIME_MOTOR_IDLE/_BUSY 是正常的瞬态结果，不表示电机错误。
 */
int host_runtime_motor_control_step(struct host_runtime *runtime,
                                    uint32_t now_ms);

int host_runtime_last_error(const struct host_runtime *runtime);

#ifdef __cplusplus
}
#endif

#endif /* HOST_RUNTIME_H */
