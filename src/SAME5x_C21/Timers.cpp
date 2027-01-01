/*
 * Timers.cpp
 *
 *  Created on: 21 Dec 2025
 *      Author: David
 */

#include "Timers.h"

static const unsigned int PrescalerShifts[] = { 0, 1, 2, 3, 4, 6, 8, 10 };		// available prescalers are 1 2 4 8 16 64 256 1024

// Choose the most appropriate TC or TCC prescaler for the PWM frequency we want.
// Some TCs and TCCs share a clock selection, so we always use the same GCLK
// 'counterBits' is 16 or 24 but we might also use 8 in future
// The frequency is in thousandths of 1Hz
// Return the prescaler register value
uint32_t Timers::ChoosePrescaler(uint32_t milliHz, unsigned int counterBits, uint32_t& top) noexcept
{
	for (uint32_t i = 0; i < ARRAY_SIZE(PrescalerShifts); ++i)
	{
		const uint64_t counterClock = ((uint64_t)TcGclkFreq * 1000) >> PrescalerShifts[i];
		if ((counterClock >> counterBits) < milliHz)
		{
			top = (uint32_t)(counterClock/milliHz) - 1;
			return i;
		}
	}
	top = (1ul << counterBits) - 1;
	return ARRAY_SIZE(PrescalerShifts) - 1;
}

// Return the frequency in Hz that a TC or TCC produces with this prescaler register value and TOP value
float Timers::GetFrequency(uint32_t prescaler, uint32_t top) noexcept
{
	return (float)(TcGclkFreq >> PrescalerShifts[prescaler])/((float)top + 1.0);
}

// End
