#ifndef TEST_TASK_H
#define TEST_TASK_H
#define taskSCHEDULER_NOT_STARTED 0
#define taskSCHEDULER_RUNNING 2
int xTaskGetSchedulerState(void);
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#endif
