#ifndef RC_INPUT_H
#define RC_INPUT_H

/* Call after creating the PPM queue. Virtual RC skips hardware capture. */
void RCInput_Init(void);

/* Entry point for the CubeMX receiver task. */
void RCInput_Run(void);

#endif
