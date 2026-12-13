#ifndef ROVER_DIAG_H
#define ROVER_DIAG_H

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#ifdef __cplusplus
extern "C" {
#endif

void rover_diag_init(TaskHandle_t core0_task_h, TaskHandle_t ui_task_h);
void rover_diag_poll_serial(void);

#ifdef __cplusplus
}
#endif

#endif // ROVER_DIAG_H
