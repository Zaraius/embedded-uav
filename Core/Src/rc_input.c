#include "rc_input.h"
#include "main.h"
#include "cmsis_os.h"
#include "app_rtos.h"
#include <stdint.h>
#include "receiver.h"
#include "servo.h"
#include "flight_types.h"
#include "flight_config.h"


#if !HITL_VIRTUAL_RC
extern TIM_HandleTypeDef htim1;
#endif

volatile uint32_t count_RC_in = 0;

/** Start the physical PPM capture when virtual RC is disabled. */
void RCInput_Init(void)
{
#if !HITL_VIRTUAL_RC
  // Start PPM capture only once the queue the ISR writes into exists
  if (HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
#endif
}

#if !HITL_VIRTUAL_RC
/* ---- PPM receiver (TIM1 input capture, 1 tick = 1 us) ---- */
#define SYNC_GAP_US          3000
#define MIN_PULSE_US         900
#define MAX_PULSE_US         2100
/* ---- PPM decoder state (ISR only) ---- */
static uint16_t ppm_buffer[NUM_CHANNELS];
static uint8_t  ppm_channel_idx = 0;
static uint8_t  ppm_synced = 0;

/**
  * PPM decoder. TIM1 runs at 1 MHz in slave-reset mode, so CCR1 holds the time
  * since the previous rising edge in microseconds. A gap > SYNC_GAP_US marks the
  * start of a frame; a complete frame is pushed to ppmFrameQueue.
  *
  * NOTE: this calls an RTOS API from an ISR, so the TIM1 capture IRQ priority must be
  * numerically >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5 by default in Cube).
  * Tick "Uses FreeRTOS functions" for TIM1 CC in the NVIC settings.
  */
/** Decode each captured PPM interval and queue complete frames. */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM1 ||
      htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1)
    return;

  count_RC_in++;
  uint32_t dt = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);

  if (dt > SYNC_GAP_US)
  {
    // Publish the previous frame if it was complete
    if (ppm_synced && ppm_channel_idx == NUM_CHANNELS && ppmFrameQueueHandle != NULL)
    {
      PpmFrame_t frame;
      for (int i = 0; i < NUM_CHANNELS; i++)
        frame.ch[i] = ppm_buffer[i];
      frame.tick_ms = HAL_GetTick();

      // Timeout must be 0 in an ISR. If the queue is full this frame is dropped.
      osMessageQueuePut(ppmFrameQueueHandle, &frame, 0U, 0U);
    }

    ppm_channel_idx = 0;
    ppm_synced = 1;
  }
  else if (ppm_synced)
  {
    if (ppm_channel_idx < NUM_CHANNELS &&
        dt >= MIN_PULSE_US &&
        dt <= MAX_PULSE_US)
    {
      ppm_buffer[ppm_channel_idx++] = (uint16_t)dt;
    }
    else
    {
      // Invalid frame; wait for next sync gap
      ppm_synced = 0;
    }
  }
}

/** Map receiver channel order into the named RC input fields. */
static RCInput RC_FromPpm(const PpmFrame_t *frame)
{
  // Positional initializer: order must match the RCInput fields in receiver.h
  RCInput rc = {
    frame->ch[3], frame->ch[1], frame->ch[0],
    frame->ch[2], frame->ch[4], frame->ch[5], frame->tick_ms
  };
  return rc;
}
#endif

/** Read physical or virtual RC frames and publish the latest command. */
void RCInput_Run(void)
{
  RCInput rc;

#if !HITL_VIRTUAL_RC
  PpmFrame_t frame;
#endif
  /* Infinite loop */
  for(;;)
  {

#if HITL_VIRTUAL_RC

    /* Receive virtual RC command from UART */
    if (osMessageQueueGet(
            virtualRcQueueHandle,
            &rc,
            NULL,
            osWaitForever) != osOK)
    {
        continue;
    }

#else

    /* Receive decoded physical PPM frame */
    if (osMessageQueueGet(
            ppmFrameQueueHandle,
            &frame,
            NULL,
            osWaitForever) != osOK)
    {
        continue;
    }

    /* Convert PPM channels into RCInput */
    rc = RC_FromPpm(&frame);

#endif

    /* Publish latest RC command */
    Queue_Overwrite(rcInputQueueHandle, &rc);
  }
}
