#include "telemetry.h"
#include "main.h"
#include "cmsis_os.h"
#include "app_rtos.h"
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "receiver.h"
#include "servo.h"
#include "flight_types.h" // queue message types + NUM_CHANNELS
#include "flight_config.h"

extern UART_HandleTypeDef huart2;

#define UART_TX_DONE        (1U << 0)
#define UART_TX_TIMEOUT_MS  20U
static uint8_t uart_tx_buffer[2 + sizeof(Telemetry_t)];
static volatile uint32_t hitl_tx_count = 0;
static volatile uint32_t hitl_tx_errors = 0;
volatile uint32_t dbg_tx_task_started = 0;
volatile uint32_t dbg_tx_dequeued = 0;
volatile uint32_t dbg_tx_ok = 0;
volatile uint32_t dbg_tx_busy = 0;
volatile uint32_t dbg_tx_error = 0;
volatile uint32_t dbg_tx_complete = 0;

/** Wake the telemetry task when the UART DMA transfer completes. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2 &&
        uartTxTaskHandle != NULL)
    {
        osThreadFlagsSet(uartTxTaskHandle, UART_TX_DONE);
    }
}

/** Add the telemetry header and start a DMA transmission. */
static HAL_StatusTypeDef StartTransmission(const Telemetry_t *packet)
{
    uart_tx_buffer[0] = 0xAA;
    uart_tx_buffer[1] = 0x55;
    memcpy(&uart_tx_buffer[2], packet, sizeof(*packet));
    osThreadFlagsClear(UART_TX_DONE);
    return HAL_UART_Transmit_DMA(&huart2, uart_tx_buffer, sizeof(uart_tx_buffer));
}

/** Send queued telemetry packets over UART without blocking the control loop. */
void Telemetry_Run(void)
{
    Telemetry_t packet;
#if HITL_MODE
    osThreadSetPriority(
        osThreadGetId(), osPriorityAboveNormal
    );

    osMessageQueueId_t txQueue = hitlTxQueueHandle;
#else
    osThreadSetPriority(
        osThreadGetId(), osPriorityLow
    );

    osMessageQueueId_t txQueue = telemetryQueueHandle;
#endif

    dbg_tx_task_started++;
    for (;;)
    {
        if (osMessageQueueGet(txQueue, &packet, NULL, osWaitForever) != osOK)
            continue;

        dbg_tx_dequeued++;
        if (StartTransmission(&packet) != HAL_OK)
        {
            hitl_tx_errors++;
            dbg_tx_error++;
            continue;
        }
        dbg_tx_ok++;

        /* Keep the DMA buffer unchanged until completion or successful abort. */
        uint32_t flags = osThreadFlagsWait(
            UART_TX_DONE, osFlagsWaitAny, MS_TO_TICKS(UART_TX_TIMEOUT_MS));
        if (flags & osFlagsError)
        {
            hitl_tx_errors++;
            if (HAL_UART_AbortTransmit(&huart2) != HAL_OK)
                osThreadExit();
            continue;
        }
        hitl_tx_count++;
    }
}
