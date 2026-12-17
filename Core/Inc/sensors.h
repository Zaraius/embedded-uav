#ifndef SENSORS_H
#define SENSORS_H

/* Configure physical sensors before starting the scheduler. */
void Sensors_Init(void);

/* Run the physical or simulated acquisition loop in the IMU task. */
void Sensors_Run(void);

#endif
