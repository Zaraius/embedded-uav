# Embedded UAV

Custom flight control software for an electric RC MQ-9 Reaper model.

![Demo video](demo.gif)

## Project overview

We started with an almost-ready-to-fly balsa and wood kit, then added the motor, electronics, sensors, and flight control software ourselves. The controller implements Fly-By-Wire A: stick inputs set roll and pitch targets, while a control loop reads the IMU and commands the servos to hold those targets.

## Parts

| Part | Component |
|---|---|
| Airframe | Balsa and wood kit |
| IMU | Pololu AltIMU-10 v6 |
| Motor | SunnySky X2216 brushless motor, 880 KV |
| ESC | ZTW Beatle Series 60A ESC SBEC |
| Propeller | APC 09045EP Thin Electric Pusher Propeller, 9 x 4.5 |
| Battery | HOOVO 3S LiPo, 11.1 V 3000 mAh |
| Microcontroller | STM32 Nucleo-F446RE |
| Buck converter | LM2596 |
| Servos | 4x EMAX ES09MD |
| Receiver | FlySky FS-iA6B |
| Transmitter | FlySky FS-i6 |

And super glue. A lot of super glue.

## Wiring

![Wiring diagram](wiring_diagram.png)

## RTOS tasks

The code uses FreeRTOS tasks to keep sensor reads, control, telemetry, and hardware input from blocking one another.

- `flightControl`: runs the stabilization and altitude-hold control loop, applies failsafe rules, mixes the servo commands, and refreshes the watchdog.
- `imuReading`: reads the accelerometer and gyroscope, estimates roll and pitch, and publishes IMU samples.
- `rcInput`: decodes PPM pulses from the receiver or receives virtual RC input in HITL mode.
- `uartTxTask`: sends telemetry packets through UART in HITL mode or through the normal telemetry queue.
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

## Servo setup and testing

The servo test mode moved each surface repeatedly between its measured limits. We set all surfaces to `1500 us`, connected the servo horns at the neutral position, and then cycled a single selected servo between minimum and maximum every second. This gave us a quick way to check direction, trim, travel, and whether a surface was binding.

## HITL and flight simulation

HITL sends simulated sensor and RC packets over UART to the Nucleo. The UART receiver and HITL tasks handle packet framing and publish the received samples to the normal flight-control queues. Our JSBSim test script, `test_jsb.py`, provides the simulation side and is useful for checking control behavior without moving the physical plane.
![HITL Simulaor](hitl_simulator.png)
Add simulator captures and video or GIFs here.

## System diagram

Add a diagram showing the PPM receiver, UART/HITL link, RTOS tasks, queues, sensors, control loop, and actuator outputs.

## Reflection and AI usage:

### Challenges

One of the interesting challenges we ran into was when refactoring the code and breaking the old large `main.c` into smaller subcomponents. Upon doing this, the HITL simulation did not work --- RC inputs were not received and passed to the servos, and the simulator did not update. Though we were initially unable to find significant code that had changed, we realized that the default stack sizes we were giving to each of the tasks may not have been sufficient. In particular, by breaking up larger functions into many smaller functions, the average number of function calls on the stack would grow. With that, the stack usage would grow, and a stack overflow could cause unpredictable behavior, including the lack of functionality we were seeing. We initially quadrupled all the stack sizes in order to see if the problem would be fixed, and it was. After this, to double-check, we realized that we could check this directly --- `osThreadGetStackSpace()` would give us the free space in a task's stack. We started computing this in the unused default task with a fairly slow cooldown, and found the IMU task was trying to go 12 bytes over the initially allocated 512, causing an overflow.

We also had to deal with some control loop discrepancy between the simulation and reality. For our simulation, we didn't have time to compute the actual aerodynamic properties of our plane, and instead used a provided model already loaded into the simulator. This has different lift and drag versus angle of attack curves, but also, towards this point, had a different IMU. In particular, the inaccuracy of the accelerometer was enough in the simulator that an EMA coefficient of 0.999 (i.e. make only 0.1% of the next guess for the roll angle be from the accelerometer, and to the rest from the gyroscope) was best for avoiding persistent drift. However, when the plane was stationary on the table and providing real data, the accelerometer worked fairly well for getting roll angle, and we had to change to a coefficient of 0.95 in order to stop gyro drift from compounding. 

Also, working with the RC receiver was interesting, as none of us had worked with (or been aware of) PPM before. This protocol is fairly easy to understand, and we were able to get it working with what basically amounted to a PWM reader surrounded by some simple state variables for holding the different component duty cycles of the PPM frame, but it was still interesting to work with.

Mechanically, the plane was also not the easiest to assemble, and it was important for us to do the mapping between servo position and control surface angle so as to not push the control surfaces too much or too little. 

### Next Steps

There are many changes to this project or code that would make it more robust or sophisticated, and could be implemented if time permitted;
- Graceful degradation of control modes. Altitude hold mode should, upon losing barometer, simply fall back to stabilized control. Both of those, upon losing IMU, should fall back to non-stabilized (manual) control. Only upon losing RC should the fallback state be triggered.
- Use of a second Nucleo on board, communicating with the first, as an extra form of robustness in case one fails. 
- More sophisticated sensor fusion. Currently, roll estimate is simply a weighting of accelerometer estimate (direct but inaccurate during turns) and gyro estimate (drifts over time). Common approaches are using an EKF or something similar, and also bringing in magnetometer readings.
- Checks on I2C communication, potentially forcing a peripheral reset if it gets stuck in a bad state.




###

### AI Usage

We used AI considerably for this project --- ChatGPT was used for initial drafting of the code and functions, bugfixing, and large-scale refactoring to break the initially massive `main.c` into more manageable sections, as well as elsewhere. 