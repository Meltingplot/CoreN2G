/*
 * AnalogInput.cpp
 *
 *      Author: David
 *      License: GPL 3.0
 */

#include <AnalogOut.h>
#include <cmath>
#include <cstring>

#include <pmc/pmc.h>
#include <pio/pio.h>
#include <tc/tc.h>

// Initialise this module
extern void AnalogOut::Init() noexcept
{
	// Nothing to do yet
}

// Convert a float in 0..1 to unsigned integer in 0..N
static inline uint32_t ConvertRange(float f, uint32_t top) noexcept
pre(0.0 <= f; f <= 1.0)
post(_ecv_result <= top)
{
	return lrintf(f * (float)top);
}

#if SAME70
const unsigned int numPwmChannels = 8;
#elif SAM4E || SAM4S
const unsigned int numPwmChannels = 4;
#endif

// Work out the clock divider (as a power of 2) and the period that give the best resolution on a PWM channel (we have a customer needing 1 in 6000 @ about 10kHz)
static uint32_t GetPwmPeriod(uint32_t milliHz, uint32_t& clockShift) noexcept
pre(milliHz != 0)
{
	uint32_t clockFreq = SystemPeripheralClock();
	uint32_t period;
	clockShift = 0;
	while ((period = (uint32_t)(((uint64_t)clockFreq * 1000)/milliHz)) > 65535 && clockShift <= 12)
	{
		clockFreq >>= 1;
		++clockShift;
	}

	return min<uint32_t>(period, 65535);							// if the period was higher, the requested PWM frequency must have been less than SystemPeripheralClock/(2^26)
}

static bool PWMEnabled = false;
static uint32_t PWMChanFreq[numPwmChannels] = {0};				// in thousandths of 1Hz
static uint16_t PWMChanPeriod[numPwmChannels];

// AnalogWrite to a PWM pin
// Return true if successful, false if we need to fall back to digitalWrite
static bool AnalogWritePwm(Pin pin, const PinDescriptionBase *_ecv_from _ecv_null const pinDesc, float pwmValue, uint32_t milliHz) noexcept
pre(0.0 <= pwmValue; pwmValue <= 1.0)
pre(pinDesc->pwm != PwmOutput::none)
{
	const uint32_t chanIndex = GetChannelNumber(pinDesc->pwm);
	if (milliHz == 0)
	{
		PWMChanFreq[chanIndex] = milliHz;
		return false;
	}

	// Which PWM interface and channel within that interface do we need to work with?
#if SAME70
	Pwm * const PWMInterface = (chanIndex < 4) ? PWM0 : PWM1;
	const uint32_t chan = chanIndex & 3;							// SAME70 has two PWM controllers with 3 channels each
#else
	Pwm * const PWMInterface = PWM;
	const uint32_t chan = chanIndex;								// other supported processors have one PWM controller with 4 or 8 channels
#endif

	if (PWMChanFreq[chanIndex] != milliHz)
	{
		if (!PWMEnabled)
		{
			// PWM Startup code
#if SAME70
			pmc_enable_periph_clk(ID_PWM0);
			pmc_enable_periph_clk(ID_PWM1);
			// The SAME70 PWM channels let us divide the system clock by 1 to 1024 or use CLKA or CLKB. Set up CLKA to divide by 2048 and CLKB to divide by 4096.
			PWM0->PWM_CLK = PWM_CLK_PREA_CLK_DIV1024 | PWM_CLK_DIVA(2) | PWM_CLK_PREB_CLK_DIV1024 | PWM_CLK_DIVB(4);
			PWM0->PWM_SCM = 0;										// ensure no sync channels
			PWM1->PWM_CLK = PWM_CLK_PREA_CLK_DIV1024 | PWM_CLK_DIVA(2) | PWM_CLK_PREB_CLK_DIV1024 | PWM_CLK_DIVB(4);
			PWM1->PWM_SCM = 0;										// ensure no sync channels
#else
			pmc_enable_periph_clk(ID_PWM);
			PWM->PWM_CLK = PWM_CLK_PREA(10) | PWM_CLK_DIVA(2) | PWM_CLK_PREB(10) | PWM_CLK_DIVB(4);
			PWM->PWM_SCM = 0;										// ensure no sync channels
#endif
			PWMEnabled = true;
		}

		uint32_t clockShift;
		const uint32_t period = GetPwmPeriod(milliHz, clockShift);

		PWMChanFreq[chanIndex] = milliHz;
		PWMChanPeriod[chanIndex] = (uint16_t)period;
		const uint32_t duty = ConvertRange(pwmValue, period);

		// Set up the PWM channel
		// On the SAM3X, the update-period register doesn't appear to work; but we no longer support that processor.
		PWMInterface->PWM_DIS = (1ul << chan);						// disable channel
		PWMInterface->PWM_CH_NUM[chan].PWM_CPRDUPD = period;
		PWMInterface->PWM_CH_NUM[chan].PWM_CPRD = period;
		PWMInterface->PWM_CH_NUM[chan].PWM_CMR = clockShift | PWM_CMR_DTHI;
		PWMInterface->PWM_CH_NUM[chan].PWM_CDTYUPD = duty;
		PWMInterface->PWM_CH_NUM[chan].PWM_CDTY = duty;
		PWMInterface->PWM_ENA = (1ul << chan);						// enable channel

		// Now setup the PWM output pin for PWM this channel - do this after configuring the PWM to avoid glitches
		SetPinFunction(pin, GetPeriNumber(pinDesc->pwm));
	}
	else
	{
		PWMInterface->PWM_CH_NUM[chan].PWM_CDTYUPD = ConvertRange(pwmValue, PWMChanPeriod[chanIndex]);
	}
	return true;
}

#if SAM4S
const unsigned int NumTcChannels = 6;
#elif SAM4E
const unsigned int NumTcChannels = 9;
#elif SAME70
const unsigned int NumTcChannels = 12;
#endif

// Map from timer channel to TC channel number
static const uint8_t channelToChNo[NumTcChannels] =
{
	0, 1, 2,
	0, 1, 2,
#if SAM4E || SAME70
	0, 1, 2,
#endif
#if SAME70
	0, 1, 2
#endif
};

// Map from timer channel to TC number
static Tc * const channelToTC[NumTcChannels] =
{
	TC0, TC0, TC0,
	TC1, TC1, TC1,
#if SAM4E || SAME70
	TC2, TC2, TC2,
#endif
#if SAME70
	TC3, TC3, TC3
#endif
};

// Map from timer channel to TIO number
static const uint8_t channelToId[NumTcChannels] =
{
	ID_TC0, ID_TC1, ID_TC2,
	ID_TC3, ID_TC4, ID_TC5,
#if SAM4E || SAME70
	ID_TC6, ID_TC7, ID_TC8,
#endif
#if SAME70
	ID_TC9, ID_TC10, ID_TC11
#endif
};

// Current frequency of each TC channel in thousandths of 1Hz
static uint32_t TCChanFreq[NumTcChannels] = {0};

static inline void TC_SetCMR_ChannelA(Tc *tc, uint32_t chan, uint32_t v) noexcept
{
	tc->TC_CHANNEL[chan].TC_CMR = (tc->TC_CHANNEL[chan].TC_CMR & 0xFFF0FFFFu) | v;
}

static inline void TC_SetCMR_ChannelB(Tc *tc, uint32_t chan, uint32_t v) noexcept
{
	tc->TC_CHANNEL[chan].TC_CMR = (tc->TC_CHANNEL[chan].TC_CMR & 0xF0FFFFFFu) | v;
}

static inline void TC_WriteCCR(Tc *tc, uint32_t chan, uint32_t v) noexcept
{
	tc->TC_CHANNEL[chan].TC_CCR = v;
}

#if SAM4S || SAME70
constexpr uint32_t TcClockDivider = 128;
#else
constexpr uint32_t TcClockDivider = 8;
#endif

// Get the top count of a TC
static uint32_t GetTcTop(uint32_t milliHz) noexcept
pre(milliHz != 0)
{
	const uint32_t top = (uint32_t)(((uint64_t)(SystemPeripheralClock()/TcClockDivider) * 1000)/milliHz);
#if SAM4S || SAME70
	return min<uint32_t>(top, 65535);								// the timer/counters are only 16 bits wide
#else
	return top;														// with 120MHz clock this varies between 228 @ 65.535kHz and 15 million @ 1Hz
#endif
}

// AnalogWrite to a TC pin
// Return true if successful, false if we need to fall back to digitalWrite
// WARNING: this will screw up big time if you try to use both the A and B outputs of the same timer at different frequencies.
// The Duet boards use only A outputs, so this is OK.
static bool AnalogWriteTc(Pin pin, const PinDescriptionBase *_ecv_from _ecv_null const pinDesc, float ulValue, uint32_t milliHz) noexcept
pre(0.0 <= ulValue; ulValue <= 1.0)
pre(pinDesc->tc != TcOutput::none)
{
	const uint32_t chan = (uint32_t)GetDeviceNumber(pinDesc->tc);
	if (milliHz == 0)
	{
		TCChanFreq[chan] = milliHz;
		return false;
	}
	else
	{
		Tc* const chTC = channelToTC[chan];
		const uint32_t chNo = channelToChNo[chan];
		const bool doInit = (TCChanFreq[chan] != milliHz);

		if (doInit)
		{
			TCChanFreq[chan] = milliHz;

			// Enable the peripheral clock to this timer
			pmc_enable_periph_clk(channelToId[chan]);

			// Set up the timer mode and top count
#if SAM4S || SAME70
			// The timer/counters are only 16 bits wide on the SAM4S and SAME70 so we need to use a higher prescaler
			// On the SAM4S with 120MHz clock the top value varies between 15 @ 62.500kHz and 65535 @ 14.3Hz
			// On the SAME70 with 150MHz clock the top value varies between 18 @ 65.104kHz and 65535 @ 17.88Hz
			tc_init(chTC, chNo,
							TC_CMR_TCCLKS_TIMER_CLOCK4 |			// clock is MCLK/128 (SAM4S) or peripheral_clock/128 (SAME70)
							TC_CMR_WAVE |         					// Waveform mode
							TC_CMR_WAVSEL_UP_RC | 					// Counter running up and then down when equals to RC
							TC_CMR_EEVT_XC0 |     					// Set external events from XC0 (this allows TIOB to be an output)
							TC_CMR_ACPA_CLEAR | TC_CMR_ACPC_CLEAR |
							TC_CMR_BCPB_CLEAR | TC_CMR_BCPC_CLEAR |
							TC_CMR_ASWTRG_SET | TC_CMR_BSWTRG_SET);	// Software trigger will let us set the output high
#else
			tc_init(chTC, chNo,
							TC_CMR_TCCLKS_TIMER_CLOCK2 |			// clock is MCLK/8 to save a little power and avoid overflow later on
							TC_CMR_WAVE |         					// Waveform mode
							TC_CMR_WAVSEL_UP_RC | 					// Counter running up and reset when equals to RC
							TC_CMR_EEVT_XC0 |     					// Set external events from XC0 (this allows TIOB to be an output)
							TC_CMR_ACPA_CLEAR | TC_CMR_ACPC_CLEAR |
							TC_CMR_BCPB_CLEAR | TC_CMR_BCPC_CLEAR |
							TC_CMR_ASWTRG_SET | TC_CMR_BSWTRG_SET);	// Software trigger will let us set the output high
#endif
			// The datasheet doesn't say directly how the period relates to the RC value, but from measurement it seems that we do not need to subtract one from top
			tc_write_rc(chTC, chNo, GetTcTop(milliHz));

			// When using TC channels to do PWM control of heaters with active low outputs on the Duet WiFi, if we don't take precautions
			// then we get a glitch straight after initialising the channel, because the compare output starts in the low state.
			// To avoid that, set the output high here if a high PWM was requested.
			if (ulValue >= 0.5)
			{
				TC_WriteCCR(chTC, chNo, TC_CCR_SWTRG);
			}
		}

		const uint32_t threshold = ConvertRange(ulValue, tc_read_rc(chTC, chNo));
		if (threshold == 0)
		{
			if (((uint32_t)GetOutputNumber(pinDesc->tc) & 1) == 0)
			{
				tc_write_ra(chTC, chNo, 1);
				TC_SetCMR_ChannelA(chTC, chNo, TC_CMR_ACPA_CLEAR | TC_CMR_ACPC_CLEAR);
			}
			else
			{
				tc_write_rb(chTC, chNo, 1);
				TC_SetCMR_ChannelB(chTC, chNo, TC_CMR_BCPB_CLEAR | TC_CMR_BCPC_CLEAR);
			}
		}
		else
		{
			if (((uint32_t)GetOutputNumber(pinDesc->tc) & 1) == 0)
			{
				tc_write_ra(chTC, chNo, threshold);
				TC_SetCMR_ChannelA(chTC, chNo, TC_CMR_ACPA_CLEAR | TC_CMR_ACPC_SET);
			}
			else
			{
				tc_write_rb(chTC, chNo, threshold);
				TC_SetCMR_ChannelB(chTC, chNo, TC_CMR_BCPB_CLEAR | TC_CMR_BCPC_SET);
			}
		}

		if (doInit)
		{
			SetPinFunction(pin, GetPeriNumber(pinDesc->tc));
			tc_start(chTC, chNo);
		}
	}
	return true;
}

// Return the frequency in Hz that the specified pin really produces when WriteMilliHz is asked for 'milliHz', or zero if the pin doesn't support PWM
float AnalogOut::GetActualFrequencyMilliHz(Pin pin, uint32_t milliHz) noexcept
{
	const PinDescriptionBase *_ecv_from _ecv_null const pinDesc = AppGetPinDescription(pin);
	if (pinDesc != nullptr && milliHz != 0)
	{
		if (pinDesc->pwm != PwmOutput::none)
		{
			uint32_t clockShift;
			const uint32_t period = GetPwmPeriod(milliHz, clockShift);
			return (float)(SystemPeripheralClock() >> clockShift)/(float)period;
		}
		if (pinDesc->tc != TcOutput::none)
		{
			return (float)(SystemPeripheralClock()/TcClockDivider)/(float)GetTcTop(milliHz);
		}
	}
	return 0.0;
}

// Analog write to DAC, PWM, TC or plain output pin
// Setting the frequency of a TC or PWM pin to zero resets it so that the next call to AnalogOut with a non-zero frequency
// will re-initialise it. The pinMode function relies on this.
void AnalogOut::Write(Pin pin, float ulValue, PwmFrequency freq) noexcept
{
	WriteMilliHz(pin, ulValue, (uint32_t)freq * 1000);
}

void AnalogOut::WriteMilliHz(Pin pin, float ulValue, uint32_t milliHz) noexcept
{
	const PinDescriptionBase *_ecv_from _ecv_null const pinDesc = AppGetPinDescription(pin);
	if (pinDesc == nullptr || std::isnan(ulValue))
	{
		return;
	}

	ulValue = constrain<float>(ulValue, 0.0, 1.0);

	if (pinDesc->pwm != PwmOutput::none)
	{
		if (AnalogWritePwm(pin, pinDesc, ulValue, milliHz))
		{
			return;
		}
	}
	else if (pinDesc->tc != TcOutput::none)
	{
		if (AnalogWriteTc(pin, pinDesc, ulValue, milliHz))
		{
			return;
		}
	}

	// Fall back to digital write
	SetPinMode(pin, (ulValue < 0.5) ? OUTPUT_LOW : OUTPUT_HIGH);
}

// End
