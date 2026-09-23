#include <stdlib.h>
#include "test_support.h"
#include "task.h"

unsigned fake_mutex_created;
unsigned fake_mutex_deleted;
unsigned fake_mutex_take_count;
TickType_t fake_last_wait_ticks;
int fake_mutex_create_fails;
int fake_scheduler_running;
static unsigned next_mutex_id;

void fake_freertos_reset(void)
{
    fake_mutex_created = 0U;
    fake_mutex_deleted = 0U;
    fake_mutex_take_count = 0U;
    fake_last_wait_ticks = 0U;
    fake_mutex_create_fails = 0;
    fake_scheduler_running = 0;
    next_mutex_id = 1U;
}

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    struct fake_semaphore *mutex;
    if (fake_mutex_create_fails) return NULL;
    mutex = (struct fake_semaphore *)calloc(1U, sizeof(*mutex));
    if (mutex == NULL) return NULL;
    mutex->id = next_mutex_id++;
    mutex->take_result = pdTRUE;
    fake_mutex_created++;
    return mutex;
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t ticks)
{
    fake_mutex_take_count++;
    fake_last_wait_ticks = ticks;
    return mutex != NULL && !mutex->deleted ? mutex->take_result : pdFALSE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t mutex)
{
    return mutex != NULL && !mutex->deleted ? pdTRUE : pdFALSE;
}

void vSemaphoreDelete(SemaphoreHandle_t mutex)
{
    if (mutex != NULL && !mutex->deleted) {
        mutex->deleted = 1;
        fake_mutex_deleted++;
        free(mutex);
    }
}

int xTaskGetSchedulerState(void)
{
    return fake_scheduler_running ? taskSCHEDULER_RUNNING : taskSCHEDULER_NOT_STARTED;
}
