#include "main.h"
#include "app_rtos.h"
#include "receiver.h"
#include "servo.h"
#include "flight_types.h"
#include "flight_config.h"
#include "rc_input.h"

osMessageQueueId_t hitlRxQueueHandle;
osMessageQueueId_t hitlTxQueueHandle;
osMessageQueueId_t virtualRcQueueHandle;
osMessageQueueId_t altitudeQueueHandle;

static void CheckQueue(osMessageQueueId_t queue, uint32_t item_size)
{
    if (queue == NULL || osMessageQueueGetMsgSize(queue) != item_size)
        Error_Handler();
}

static osMessageQueueId_t CreateQueue(uint32_t depth, uint32_t item_size)
{
    osMessageQueueId_t queue = osMessageQueueNew(depth, item_size, NULL);
    CheckQueue(queue, item_size);
    return queue;
}

void AppRTOS_Init(void)
{
    /* Catch queue item type changes after CubeMX regeneration. */
    CheckQueue(ppmFrameQueueHandle, sizeof(PpmFrame_t));
    CheckQueue(imuDataQueueHandle, sizeof(ImuData_t));
    CheckQueue(rcInputQueueHandle, sizeof(RCInput));
    CheckQueue(telemetryQueueHandle, sizeof(Telemetry_t));

    altitudeQueueHandle = CreateQueue(1, sizeof(AltitudeData_t));
#if HITL_MODE
    hitlTxQueueHandle = CreateQueue(1, sizeof(Telemetry_t));
#endif

    RCInput_Init();

    /* Preserve the existing allocation in both physical and HITL builds. */
    hitlRxQueueHandle = CreateQueue(4, sizeof(HitlRxSample_t));
#if HITL_VIRTUAL_RC
    virtualRcQueueHandle = CreateQueue(1, sizeof(RCInput));
#endif
}

/* For length-1 "latest value" queues: replace whatever is there with msg. */
void Queue_Overwrite(osMessageQueueId_t q, const void *msg)
{
  if (osMessageQueuePut(q, msg, 0U, 0U) != osOK)
  {
    osMessageQueueReset(q);
    osMessageQueuePut(q, msg, 0U, 0U);
  }
}

// Stack monitoring (see how much space we're using)
volatile uint32_t stack_free_control;
volatile uint32_t stack_free_imu;
volatile uint32_t stack_free_rc;
volatile uint32_t stack_free_uart;
volatile uint32_t stack_free_hitl;
volatile uint32_t stack_free_default;

void AppRTOS_MonitorStacks(void)
{
    stack_free_control =
        osThreadGetStackSpace(flightControlHandle);

    stack_free_imu =
        osThreadGetStackSpace(imuReadingHandle);

    stack_free_rc =
        osThreadGetStackSpace(rcInputHandle);

    stack_free_uart =
        osThreadGetStackSpace(uartTxTaskHandle);

#if HITL_MODE
    stack_free_hitl =
        osThreadGetStackSpace(hitlRxHandle);
#endif

    stack_free_default =
        osThreadGetStackSpace(defaultTaskHandle);
}
