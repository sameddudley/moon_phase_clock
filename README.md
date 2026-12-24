# moon_phase_clock
A clock that tracks the moon phase and moonrise.

<img src="clock.jpg" alt="exampleoutput" width="400"/>

## Moon phases
The moon takes 29.5 days to complete a full cycle, from new moon to new moon. To track it, here is a handy gadget. The hand on the clock points toward the rough current moon phase.
The clock is *sort of* accurate and it's more of an estimation than an exact measure (especially during waning crescent due to the cheapness of the servo). 

## The clock
The hand points toward the current moon phase in Los Osos, CA. The lights on the back indicate when the moon is up.
Yellow lights mean the moon is below the horizon.
Green lights mean the moon is within one hour of rising.
Blue lights mean the moon is above the horizon.

<img src="glow.jpg" alt="exampleoutput" width="400"/>

## Hardware
The clock is powered by an ESP32 C3 SuperMini development board and attaches to a MicroServo SG90 and nine LEDs. The three LEDs are attached to pins on the development board and are wired in parallel with their own resistor.
The servo is wired to the microcontroller and is attached to the hand and secured (poorly) to the back of the clock face. The board accesses wifi and gets updates from the MET Norway API.