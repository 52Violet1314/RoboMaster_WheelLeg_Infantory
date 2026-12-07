#ifndef APP_GIMBALLINK_TASK_H
#define APP_GIMBALLINK_TASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
void app_GimbalLink_Task(void *pvParameters);
void GimbalLink_RxFromISR(uint32_t id, const uint8_t data[8]);
#ifdef __cplusplus
}
#endif
#endif
