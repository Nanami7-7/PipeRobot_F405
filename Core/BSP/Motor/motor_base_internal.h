/**
 * @file    motor_base_internal.h
 * @brief   motor_base 与设备专属扩展之间的内部锁接口。
 *
 * 这些函数只供驱动扩展实现使用，不对普通业务层公开。扩展操作必须在
 * 获取对象锁后完成完整的请求、响应解析和缓存更新，避免绕过公共并发规则。
 */
#ifndef MOTOR_BASE_INTERNAL_H
#define MOTOR_BASE_INTERNAL_H

#include "motor_base.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 检查对象并获取对象锁；失败时不会持有锁。 */
int motor_base_lock_for_extension(struct motor_base *me);

/* 释放由 motor_base_lock_for_extension 获取的对象锁。 */
void motor_base_unlock_for_extension(struct motor_base *me);

/* 记录扩展操作的最终结果，保持与公共包装函数一致的诊断语义。 */
int motor_base_store_result_for_extension(struct motor_base *me, int ret);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_BASE_INTERNAL_H */
