# Embedded UAV

Custom flight control software for an electric RC MQ-9 Reaper model.

![Demo video](demo.gif)

## First (and last) flight!!

![First Flight](first_and_last_flight.gif)

## Project overview

We started with an almost-ready-to-fly balsa and wood kit, then added the motor, electronics, sensors, and flight control software ourselves. The controller implements Fly-By-Wire A: stick inputs set roll and pitch targets, while a control loop reads the IMU and commands the servos to hold those targets.

## Wiring

![Wiring diagram](wiring_diagram.png)

## System diagram

![System Diagram](uav_system_diagram.png)

## Parts

| Part | Component |
|---|---|
| Airframe | Balsa and wood kit |
| IMU | Pololu AltIMU-10 v6 |
| Motor | SunnySky X2216 brushless motor, 880 KV |
| ESC | ZTW Beatles Series 60A ESC SBEC |
| Propeller | APC 09045EP Thin Electric Pusher Propeller, 9 x 4.5 |
| Battery | HOOVO 3S LiPo, 11.1 V 3000 mAh |
| Microcontroller | STM32 Nucleo-F446RE |
| Buck converter | LM2596 |
| Servos | 4x EMAX ES09MD |
| Receiver | FlySky FS-iA6B |
| Transmitter | FlySky FS-i6 |

And super glue. A lot of super glue.



## RTOS tasks

The code uses FreeRTOS tasks to keep sensor reads, control, telemetry, and hardware input from blocking one another.

- `flightControl`: runs the stabilization and altitude-hold control loop, applies failsafe rules, mixes the servo commands, and refreshes the watchdog.
- `imuReading`: reads the accelerometer and gyroscope, estimates roll and pitch, and publishes IMU samples.
- `rcInput`: decodes PPM pulses from the receiver or receives virtual RC input in HITL mode.
- `uartTxTask`: sends telemetry packets through UART, using the HITL queue in HITL mode and the normal telemetry queue otherwise.
- `hitlRx`: receives HITL sensor and RC packets from the UART link.
- `defaultTask`: periodically records free stack space for the application tasks.

The main data queues are:

- `ppmFrameQueue`: complete PPM frames from the timer capture interrupt.
- `imuDataQueue`: the latest IMU sample and attitude estimate.
- `rcInputQueue`: the latest converted RC input.
- `telemetryQueue`: telemetry snapshots for UART transmission.
- `altitudeQueue`: the latest barometric altitude estimate.

The queues that hold one item use overwrite behavior, so an old control sample cannot delay newer sensor or RC data.

## Code layout

- `main.c` initializes the STM32 peripherals and starts the RTOS threads and queues.
- `sensors.c` initializes and reads the IMU, magnetometer, and barometer. It also runs the complementary attitude filter.
- `rc_input.c` contains the PPM decoder and passes RC data into the control system.
- `flight_control.c` checks sensor and RC freshness, handles arming and failsafe behavior, and applies stabilization.
- `servo.c` maps control outputs to the two ailerons and two V-tail surfaces, with per-servo trim, limits, and reversal settings.
- `telemetry.c` builds and sends the telemetry packets.
- `hitl.c` handles the HITL UART packet interface for simulated sensors and virtual RC input.
- `app_rtos.c` creates and checks RTOS queues and records stack usage.

## Building and flashing

We used STM32CubeIDE to build the firmware and flash it to the STM32 Nucleo-F446RE.

## Servo setup and testing

The `servo_test_update()` method is still in the code. We used it to move each surface repeatedly between its measured limits. We set all surfaces to `1500 us`, connected the servo horns at the neutral position, and then cycled a single selected servo between minimum and maximum every second. This gave us a quick way to check direction, trim, travel, and whether a surface was binding.

## HITL and flight simulation

HITL sends simulated sensor and RC packets over UART to the Nucleo. The UART receiver and HITL tasks handle packet framing and publish the received samples to the normal flight-control queues. Our JSBSim test script, `test_jsb.py`, helped us tune the stabilization gains before testing the physical plane.

To run the simulation, install JSBSim, Matplotlib, PySerial, and NumPy, and connect the computer to an STM32 board over UART. Make sure to set SERIAL_PORT to your device if you get an error about could not open port.

![HITL Simulator](hitl_simulator.png)




## Reflection and AI usage

### Challenges

One of the interesting challenges we ran into was refactoring the large `main.c` into smaller subcomponents. After doing this, the HITL simulation did not work --- RC inputs were not received and passed to the servos, and the simulator did not update. Though we were initially unable to find significant code that had changed, we realized that the default stack sizes we were giving to each task may not have been sufficient. In particular, by breaking up larger functions into many smaller functions, the average number of function calls on the stack would grow. With that, the stack usage would grow, and a stack overflow could cause unpredictable behavior, including the lack of functionality we were seeing. We initially quadrupled all the stack sizes to see if that would fix the problem, and it did. To double-check, we realized that we could check this directly: `osThreadGetStackSpace()` gives us the free space in a task's stack. We started computing this in the unused default task with a fairly slow update interval and found that the IMU task was using 12 bytes more than its initially allocated 512, causing an overflow.

We also had to deal with some control-loop discrepancies between the simulation and reality. For our simulation, we didn't have time to compute the actual aerodynamic properties of our plane, so we used a provided model that was already loaded into the simulator. It had different lift and drag versus angle-of-attack curves and a different IMU. In particular, the inaccuracy of the accelerometer was enough in the simulator that a complementary-filter coefficient of 0.999 (using only 0.1% of the accelerometer estimate and the rest from the gyroscope) worked best for avoiding persistent drift. However, when the plane was stationary on the table and providing real data, the accelerometer worked fairly well for estimating roll angle, and we had to change the coefficient to 0.95 to stop gyro drift from compounding.

Also, working with the RC receiver was interesting, as none of us had worked with (or been aware of) PPM before. This protocol is fairly easy to understand, and we were able to get it working with what basically amounted to a pulse-width reader surrounded by some simple state variables for holding the different pulse widths in the PPM frame, but it was still interesting to work with.

Mechanically, the plane was also not the easiest to assemble, and it was important for us to map servo position to control-surface angle so that we did not push the control surfaces too much or too little.

### Next Steps

There are many changes to this project or code that would make it more robust or sophisticated and could be implemented if time permitted:

- Graceful degradation of control modes. Altitude hold mode should, upon losing barometer, simply fall back to stabilized control. Both of those, upon losing IMU, should fall back to non-stabilized (manual) control. Only upon losing RC should the fallback state be triggered.
- Use a second Nucleo on board, communicating with the first, as an extra form of robustness in case one fails.
- More sophisticated sensor fusion. Currently, the roll estimate is simply a weighting of the accelerometer estimate (direct but inaccurate during turns) and the gyro estimate (which drifts over time). Common approaches include using an EKF or something similar and bringing in magnetometer readings.
- Checks on I2C communication, potentially forcing a peripheral reset if it gets stuck in a bad state.




### AI usage

We used AI considerably for this project --- ChatGPT was used for initial drafting of the code and functions, bugfixing, and large-scale refactoring to break the initially massive `main.c` into more manageable sections, as well as elsewhere.
