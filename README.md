# Embedded UAV

A custom flight control software for Electric predator B UAV RC plane

demo video

# Project Overview

In this project we took an Almost-Ready-To-Fly model of the MQ-9 Reaper and made it, well, fly.
We assembled the kit and added our own microcontroller with flight controling software as well as sensors and motors. We implmented our own version of Fly-By-Wire A where it translates the stick and throttle inputs into coordinated pitch, roll, yaw, and speed commands while actively stabilizing the airframe.

BOM:
Bulsa and wood kit
IMU: Pololu AltIMU-10 v6
Motor: SunnySky X2216 Brushless Motor (880 KV)
ESC: ZTW Beatle Series 60A ESC SBEC

Propeller: APC 09045EP Thin Electric Pusher Propeller, 9 x 4.5
Battery: HOOVO 3S Lipo Battery, 11.1V 3000mAh
MicroController: Nucleo F446RE
Buck Converter: lm2596
Servo: 4x Emax es09MD
RC Receiver: FlySky FS-i A6B
RC Transmitter: Flysky FS-i6

(in small font) super glue. lots and lots of super glue

RTOS:
We have rtos tasks, 1,2,3... queues(1,2,3)

Servo stuff. setting trim of motors, briefly talk about how we tested this. set them to 1500 and then connected the horn and in servo test mode switched between min and max with a period of 1 second


### HITL
maybe combine hitl and flight sim idk prob not
mention uart here
### Flight sim testing

talk about test_jsb.py... 
add some images or gifs

### System diagram:

Diagram with RTOS components:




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