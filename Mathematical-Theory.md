A PID controller is simply a transfer function within the context of a larger control algorithm. The controller implemented by the PID-Controller library is a discreet time transfer function, meaning that time must be accounted for and tracked across the time that the controller is active. Typically this is done by a single, unsigned integer called "DeltaTime." Assuming that the PID controller is being updated on a regular basis, DeltaTime is the amount of time between updates. DeltaTime can be fixed or it can be variable, depending on the application and the method used to update the PID controller. 

## Equations used
The output from the controller implemented by the PID-Controller library is a superposition between the proportional, integral, and derivative controllers. Ymax and Ymin are the upper and lower limits of the saturation filter. Mathematically Ymax and Ymin are assumed to be infinity and negative infinity respectively if the saturation filter is turned off; however the actual code will ignore these values if the saturation filter is turned off.

![](http://i.imgur.com/LH2eXib.png)

### Integral Controller

The integral controller is estimated in discreet time using Simpson's 3/8th's rule. This is so the controller behaves more like a continuous time controller despite it being a discreet time controller. This design also allows future code expansions to incorporate non-linear errors in future versions.

The integral controller uses an anti-windup algorithm to curve the integral controller in the event of output saturation. Ks is the gain for a feedback loop that cancels out the Error input to the integral controller in event of saturation. A gain of zero disables the anti-windup algorithm and a gain of one turns off the integral controller in the event of saturation. The variable ShortComing is the difference between the ideal output and the actual output of the controller when the controller is saturated. It is zero when the controller is not in saturation.

![](http://i.imgur.com/dFWIver.png)

### Derivative Controller

The derivative controller is a simple discreet time controller; it takes the instantaneous difference in errors and divides it by the change in time.

![](http://i.imgur.com/LrjZFIx.png)

### Variables




## Fixed DeltaTime controller.
A fixed DeltaTime controller is a PID controller implemented using this library of which the Update function is called on a regular and constant time interval (where DeltaTime is a constant). An example implementation of this type of controller is a MCU that calls the Update function through a timer ISR (Interrupt Service Routine). Another example is through the use of a timer event within an existing framework, such as the timer.tick event in the .Net framework. This method is typically used in order to guarantee a constant sample rate.

## Variable DeltaTime controller.
A variable DeltaTime controller is a PID controller implemented using this library of which the Update function is called within a loop that is running freely without any kind of throttle control; the update function is being called as fast as the system is able. This is common in MCU environments where the MCU is being dedicated to running the PID controller as part of some kind of larger system (a common example is a motor controller). This type of controller requires that the system keep track of the time it takes to execute the loop of which the update function is being called from. This time is typically the DeltaTime.