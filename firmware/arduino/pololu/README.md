Vendored subset of the Pololu Romi32U4 library (https://github.com/pololu/romi-32u4-arduino-library,
MIT licence, see LICENSE.txt): FastGPIO.h, USBPause.h, Romi32U4Motors and Romi32U4Encoders, unmodified except
that the `#include <...>` lines between these files use quotes.

Why vendored (ticket 018): an Arduino library is compiled and linked as a whole, so using it through
`#include <Romi32U4.h>` also links the buzzer (a Timer4 interrupt plus note-parsing code, about 1.5 KB of
flash that this firmware never uses), the pushbutton classes and the LCD. The motor and encoder code, which
is all the HAL needs, is a few hundred bytes.
