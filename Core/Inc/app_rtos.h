#ifndef APP_RTOS_H
#define APP_RTOS_H

#include <stdint.h>
#include "cmsis_os.h"

#define MS_TO_TICKS(ms)      (((uint32_t)(ms) * osKernelGetTickFreq()) / 1000U)

/* CubeMX defines these objects in main.c. */
extern osThreadId_t defaultTaskHandle;
extern osThreadId_t flightControlHandle;
extern osThreadId_t imuReadingHandle;
extern osThreadId_t rcInputHandle;
extern osThreadId_t uartTxTaskHandle;
extern osThreadId_t hitlRxHandle;
extern osMessageQueueId_t ppmFrameQueueHandle;
extern osMessageQueueId_t imuDataQueueHandle;
extern osMessageQueueId_t rcInputQueueHandle;
extern osMessageQueueId_t telemetryQueueHandle;

/* Application queues defined in app_rtos.c. */
extern osMessageQueueId_t hitlRxQueueHandle;
extern osMessageQueueId_t hitlTxQueueHandle;
extern osMessageQueueId_t virtualRcQueueHandle;
extern osMessageQueueId_t altitudeQueueHandle;

/* Call once after CubeMX queue creation, before creating threads.
 * Starts RC capture at the original point in startup. */
void AppRTOS_Init(void);

/* Task context only. Single producer, one-slot queues. Non-atomic replacement. */
void Queue_Overwrite(osMessageQueueId_t q, const void *msg);

// Monitor stack space
void AppRTOS_MonitorStacks(void);

#endif
