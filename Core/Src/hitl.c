#include "hitl.h"
#include "main.h"
#include "cmsis_os.h"
#include "app_rtos.h"
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "receiver.h"
#include "servo.h"
#include "flight_types.h"   // queue message types + NUM_CHANNELS
#include "flight_config.h"

extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_rx;

#define HITL_TYPE_SENSOR  0x3C
#define HITL_TYPE_RC      0x3D
#define UART_RX_EVENT       (1U << 0)
#define UART_RX_ERROR       (1U << 1)
#define HITL_RX_BUFFER_SIZE 512
static uint8_t uart_rx_dma_buffer[HITL_RX_BUFFER_SIZE];
static volatile uint32_t hitl_rx_count = 0;
static volatile uint32_t hitl_rx_errors = 0;
static volatile uint32_t hitl_rx_dropped = 0;
static volatile uint32_t hitl_rx_overruns = 0;

/** Wake the HITL task when new UART bytes arrive. */
void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef *huart,
    uint16_t Size)
{
    (void)Size;
    if (huart->Instance == USART2 &&
        hitlRxHandle != NULL)
    {
        osThreadFlagsSet(hitlRxHandle, UART_RX_EVENT);
    }
}

/** Wake the HITL task so it can restart a failed UART receive. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2 &&
        hitlRxHandle != NULL)
    {
        osThreadFlagsSet(hitlRxHandle, UART_RX_ERROR);
    }
}

#if HITL_VIRTUAL_RC

/** Validate and queue a virtual RC command received from the simulator. */
static void Publish_VirtualRC(const uint8_t *payload)
{
    RCInput rc;

    memcpy(&rc, payload, sizeof(RCInput));

    /* Validate incoming values */
    if (rc.roll     < 1000 || rc.roll     > 2000 ||
        rc.pitch    < 1000 || rc.pitch    > 2000 ||
        rc.yaw      < 1000 || rc.yaw      > 2000 ||
        rc.throttle < 1000 || rc.throttle > 2000 ||
        rc.aux1     < 1000 || rc.aux1     > 2000 ||
        rc.aux2     < 1000 || rc.aux2     > 2000)
    {
        return;
    }

    /* Use local reception time for freshness */
    rc.tick_ms = HAL_GetTick();

    Queue_Overwrite(virtualRcQueueHandle, &rc);
}

#endif


/* One parser for the single RX task. Partial frames span DMA wakeups. */
typedef struct
{
    uint8_t payload[sizeof(SensorPacket_t) > sizeof(RCInput)
                    ? sizeof(SensorPacket_t) : sizeof(RCInput)];
    uint16_t used, length;
    uint8_t matched, type;
} Parser;

/** Send a parsed HITL packet to the queue that owns its data type. */
static void DispatchPacket(uint8_t type, const uint8_t *payload)
{
    if (type == HITL_TYPE_SENSOR)
    {
        HitlRxSample_t sample;
        memcpy(&sample.sensors, payload, sizeof(SensorPacket_t));
        sample.rx_tick_ms = HAL_GetTick();
        if (osMessageQueuePut(hitlRxQueueHandle, &sample, 0U, 0U) == osOK)
            hitl_rx_count++;
        else
            hitl_rx_dropped++;
    }
#if HITL_VIRTUAL_RC
    else if (type == HITL_TYPE_RC)
        Publish_VirtualRC(payload);
#endif
}

/** Feed one UART byte into the small HITL frame parser. */
static void ParseByte(Parser *p, uint8_t byte)
{
    static const uint8_t prefix[] = {0xA5, 0x5A, 0xC3};
    if (p->matched < sizeof(prefix))
    {
        if (byte == prefix[p->matched])
            p->matched++;
        else
            p->matched = (byte == prefix[0]);
        return;
    }

    if (p->length == 0)
    {
        switch (byte)
        {
            case HITL_TYPE_SENSOR: p->length = sizeof(SensorPacket_t); break;
            case HITL_TYPE_RC:     p->length = sizeof(RCInput); break;
            default:
                p->matched = (byte == prefix[0]);
                return;
        }
        p->type = byte;
        return;
    }

    p->payload[p->used++] = byte;
    if (p->used == p->length)
    {
        DispatchPacket(p->type, p->payload);
        p->used = p->length = p->matched = 0;
    }
}

/** Start receiving HITL bytes into the circular DMA buffer. */
static void StartReception(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, uart_rx_dma_buffer,
                                     HITL_RX_BUFFER_SIZE) != HAL_OK)
    {
        hitl_rx_errors++;
        osThreadExit();
    }
}

/** Drain the HITL UART buffer and dispatch complete packets. */
void HITL_Run(void)
{
    if (!HITL_MODE)
        osThreadExit();

    Parser parser = {0};
    uint16_t read_pos = 0;
    StartReception();
    uint32_t last_drain_ms = HAL_GetTick();

    for (;;)
    {
        uint32_t flags = osThreadFlagsWait(
            UART_RX_EVENT | UART_RX_ERROR, osFlagsWaitAny, MS_TO_TICKS(5));
        if (!(flags & osFlagsError) && (flags & UART_RX_ERROR))
        {
            hitl_rx_errors++;
            if (HAL_UART_AbortReceive(&huart2) != HAL_OK)
                osThreadExit();

            read_pos = 0;
            parser = (Parser){0};
            osThreadFlagsClear(UART_RX_EVENT | UART_RX_ERROR);
            StartReception();
            last_drain_ms = HAL_GetTick();
            continue;
        }

        uint16_t write_pos = (HITL_RX_BUFFER_SIZE -
            __HAL_DMA_GET_COUNTER(&hdma_usart2_rx)) % HITL_RX_BUFFER_SIZE;
        uint32_t now_ms = HAL_GetTick();

        /* At 115200 baud, discard a potentially overwritten DMA window. */
        if ((uint32_t)(now_ms - last_drain_ms) >= 40U)
        {
            hitl_rx_overruns++;
            read_pos = write_pos;
            parser = (Parser){0};
        }
        last_drain_ms = now_ms;

        while (read_pos != write_pos)
        {
            uint8_t byte = ((volatile uint8_t *)uart_rx_dma_buffer)[read_pos];
            read_pos = (read_pos + 1) % HITL_RX_BUFFER_SIZE;
            ParseByte(&parser, byte);
        }
    }
}
