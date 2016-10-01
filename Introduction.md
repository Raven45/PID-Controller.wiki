PID-Controller library has its roots in a Senior Design project at Harding University: the CARE-Drone project. The CARE-Drone project used at least four digital PID controllers for controlling the throttle and attitude of the aircraft during flight. Because of the versatility required, a generic C++ class was developed according to the project's technical requirements.

Since the CARE-Drone project, the PID-Controller has been redesigned and re-coded in order to be re-used by any project in need of a discreet time control system in hopes that another project may find it useful.

## Features
* Fully configurable proportional, integral, and derivative controllers.
* Fully configurable anti-windup algorithm with dedicated feedback gain (Ks).
* Integrated saturation filter for PID output.
* Can use custom C++ classes as the control input/output signals. 

## Supported Environments
* Microchip PIC32
* Atmel SAM
* Arduino
* Windows (through Visual Studio)
* Unix/Linux (through gmake)