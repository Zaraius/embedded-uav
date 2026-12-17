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




Reflection and AI usage: