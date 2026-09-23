#ifndef TEST_SUPPORT_H
#define TEST_SUPPORT_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"

struct fake_semaphore {
    unsigned id;
    int deleted;
    int take_result;
};

extern unsigned fake_mutex_created;
extern unsigned fake_mutex_deleted;
extern unsigned fake_mutex_take_count;
extern TickType_t fake_last_wait_ticks;
extern int fake_mutex_create_fails;
extern int fake_scheduler_running;

void fake_freertos_reset(void);

#endif
