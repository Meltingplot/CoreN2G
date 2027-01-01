/*
 * AnalogOut.h
 *
 *  Created on: 9 Jul 2019
 *      Author: David
 */

#ifndef SRC_HARDWARE_ANALOGOUT_H_
#define SRC_HARDWARE_ANALOGOUT_H_

#include <CoreIO.h>

namespace AnalogOut
{
	// Initialise this module
	extern void Init() noexcept;

	// Write a PWM value to the specified pin. 'val' will be constrained to be between 0.0 and 1.0 in this module.
	extern void Write(Pin pin, float val, PwmFrequency freq = 500) noexcept;

#if SAME70 || SAM4E || SAME5x || SAMC21
	// Write a PWM value with a frequency given in thousandths of 1Hz. Setting the frequency to zero does the same as in Write.
	extern void WriteMilliHz(Pin pin, float val, uint32_t milliHz) noexcept;

	// Return the frequency in Hz that the specified pin really produces when WriteMilliHz is asked for 'milliHz', or zero if the pin doesn't support PWM
	extern float GetActualFrequencyMilliHz(Pin pin, uint32_t milliHz) noexcept;

	// The same for a frequency given to Write
	inline float GetActualFrequency(Pin pin, PwmFrequency freq) noexcept { return GetActualFrequencyMilliHz(pin, (uint32_t)freq * 1000); }
#endif

#if SAME5x || SAMC21
	// Set the beeper to produce a tone using 2 pins as differential outputs. Set frequency to zero to stop the beeper.
	extern void Beep(Pin pin1, Pin pin2, PwmFrequency freq) noexcept;
#endif
}

#endif /* SRC_HARDWARE_ANALOGOUT_H_ */
