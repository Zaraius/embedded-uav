#ifndef RC_RECEIVER_H
#define RC_RECEIVER_H

#include <stdint.h>

typedef struct {
    uint16_t roll;
    uint16_t pitch;
    uint16_t yaw;
    uint16_t throttle;
    uint16_t aux1;
    uint16_t aux2;
    uint32_t tick_ms;
} RCInput;
#endif
