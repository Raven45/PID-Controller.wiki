The input dead band filter filters the input error to the PID controller; if the change in input is within a certain range as defined by the upper and lower limits of the dead band filter, then the input will be the same as the previous input.

This allows the PID controller to ignore small changes in the input signal that should not affect the controlled system, and requires a change in error to fall outside of the dead band area in order to register. Please note that this is in reference to input dead band, and not the output dead band (they are two different things). Output dead band compensation is not performed internally.

The input dead band filter is turned off by default. Before being enabled, it requires that an upper limit, lower limit, and a zero point be define. 