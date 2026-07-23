/**
 * @file	io_pins.cpp
 * @brief	his file is about general input/output utility methods, not much EFI-specifics
 *
 *
 * @date Jan 24, 2013
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#include "pch.h"

#if EFI_PROD_CODE

#include "gpio/gpio_ext.h"

#include "status_loop.h"
#include "console_io.h"
#include "bmw_mfl.h"
#include "bmw_ibus.h"
#endif /* EFI_PROD_CODE */

void efiSetPadUnused(brain_pin_e brainPin) {
#if EFI_PROD_CODE
	/* input with pull up, is it safe? */
	iomode_t mode = PAL_STM32_MODE_INPUT | PAL_STM32_PUPDR_PULLUP;

	if (brain_pin_is_onchip(brainPin)) {
		ioportid_t port = getHwPort("unused", brainPin);
		ioportmask_t pin = getHwPin("unused", brainPin);

		/* input with pull up, is it safe?
		 * todo: shall we reuse 'default state' constants with board.h?
		 * */
		palSetPadMode(port, pin, mode);
		palWritePad(port, pin, 0);
	}
	#if (BOARD_EXT_GPIOCHIPS > 0)
		else {
			gpiochips_setPadMode(brainPin, mode);
		}
	#endif
#endif /* EFI_PROD_CODE */

	brain_pin_markUnused(brainPin);
}

/**
 * This method would set an error condition if pin is already used
 */
void efiSetPadMode(const char *msg, brain_pin_e brainPin, iomode_t mode)
{
	if (!isBrainPinValid(brainPin)) {
		// No pin configured, nothing to do here.
		return;
	}

	// Treat virtual inputs (CAN/MFL/iBus) as "not owning hardware":
	// - do NOT mark them used (no physical pad to reserve)
	// - still call the *_WithoutOwnership* helper (it no-ops for non-onchip pins)
	const bool isCanVirtual  = (brainPin >= Gpio::CAN_INPUT_0  && brainPin <= Gpio::CAN_INPUT_7);
	const bool isMflVirtual  = (brainPin >= Gpio::MFL_INPUT_0  && brainPin <= Gpio::MFL_INPUT_3);
	const bool isIbusVirtual = (brainPin >= Gpio::IBUS_INPUT_LEFT && brainPin <= Gpio::IBUS_INPUT_RT);

	const bool isVirtual = isCanVirtual || isMflVirtual || isIbusVirtual;

	bool wasUsed = isVirtual ? false : brain_pin_markUsed(brainPin, msg);

	if (!wasUsed) {
		efiSetPadModeWithoutOwnershipAcquisition(msg, brainPin, mode);
	}
}

void efiSetPadModeWithoutOwnershipAcquisition(const char *msg, brain_pin_e brainPin, iomode_t mode) {
#if EFI_PROD_CODE
	/*check if on-chip pin or external */
	if (brain_pin_is_onchip(brainPin)) {
		/* on-chip */
		ioportid_t port = getHwPort(msg, brainPin);
		ioportmask_t pin = getHwPin(msg, brainPin);
		/* paranoid */
		if (!port)
			return;

		palSetPadMode(port, pin, mode);
	}
	#if (BOARD_EXT_GPIOCHIPS > 0)
		else {
			gpiochips_setPadMode(brainPin, mode);
		}
	#endif

#endif /* EFI_PROD_CODE */
}

#if EFI_PROD_CODE

#if EFI_ENGINE_CONTROL
#include "main_trigger_callback.h"
#endif /* EFI_ENGINE_CONTROL */

class CanInputPin final {
public:
	bool get(float timeoutSec, bool defaultValue) const {
		if (m_timeout.hasElapsedSec(timeoutSec)) {
			return defaultValue;
		}

		return m_value;
	}

	void set(bool value) {
		m_value = value;
		m_timeout.reset();
	}

private:
	// state
	Timer m_timeout;
	bool m_value;
};

static CanInputPin canVirtualInputs[CAN_VIRTUAL_INPUT_PINS_COUNT];

void setCanVirtualInput(size_t idx, bool value) {
	if (idx >= CAN_VIRTUAL_INPUT_PINS_COUNT) {
		firmwareError(ObdCode::OBD_PCM_Processor_Fault, "invalid setCanVirtualInput index %u", idx);
		return;
	}

	canVirtualInputs[idx].set(value);
}

bool readCanVirtualInput(size_t idx) {
	if (idx >= CAN_VIRTUAL_INPUT_PINS_COUNT) {
		firmwareError(ObdCode::OBD_PCM_Processor_Fault, "invalid readCanVirtualInput index %u", idx);
		return false;
	}

	const auto& inputConf = engineConfiguration->canVirtualInputs[idx];

	return canVirtualInputs[idx].get(
		inputConf.timeout,
		inputConf.defaultValue != 0
	);
}

bool efiReadPin(brain_pin_e pin) {
	if (!isBrainPinValid(pin))
		return false;

	if (brain_pin_is_onchip(pin))
		return palReadPad(getHwPort("readPin", pin), getHwPin("readPin", pin));

	if (pin >= Gpio::CAN_INPUT_0 && pin <= Gpio::CAN_INPUT_7)
		return readCanVirtualInput(pin - Gpio::CAN_INPUT_0);

#if EFI_BMW_MFL
	switch (pin) {
		case Gpio::MFL_INPUT_0: return bmwMfl.isOnPressed();
		case Gpio::MFL_INPUT_1: return bmwMfl.isIoPressed();
		case Gpio::MFL_INPUT_2: return bmwMfl.isPlusPressed();
		case Gpio::MFL_INPUT_3: return bmwMfl.isMinusPressed();
		default:
			break;
	}
#endif

#if EFI_BMW_IBUS
	switch (pin) {
		case Gpio::IBUS_INPUT_LEFT:        return ibusLeftButton();
		case Gpio::IBUS_INPUT_LEFT_LONG:   return ibusLeftLongButton();
		case Gpio::IBUS_INPUT_RIGHT:       return ibusRightButton();
		case Gpio::IBUS_INPUT_RIGHT_LONG:  return ibusRightLongButton();
		case Gpio::IBUS_INPUT_TEL:         return ibusTelButton();
		case Gpio::IBUS_INPUT_TEL_LONG:    return ibusTelLongButton();
		case Gpio::IBUS_INPUT_VOL_PLUS:    return ibusVolPlusButton();
		case Gpio::IBUS_INPUT_VOL_MINUS:   return ibusVolMinusButton();
		case Gpio::IBUS_INPUT_RT:          return ibusRtButton();
		default:
			break;
	}
#endif

	#if (BOARD_EXT_GPIOCHIPS > 0)
	if (brain_pin_is_ext(pin))
		return (gpiochips_readPad(pin) > 0);
	#endif

	return false;
}

iomode_t getInputMode(pin_input_mode_e mode) {
	switch (mode) {
	case PI_PULLUP:
	case PI_INVERTED_PULLUP:
		return PAL_MODE_INPUT_PULLUP;
	case PI_PULLDOWN:
	case PI_INVERTED_PULLDOWN:
		return PAL_MODE_INPUT_PULLDOWN;
	case PI_DEFAULT:
	case PI_INVERTED_DEFAULT:
	default:
		return PAL_MODE_INPUT;
	}
}

void writePad(const char *msg, brain_pin_e pin, int bit) {
	palWritePad(getHwPort(msg, pin), getHwPin(msg, pin), bit);
}

#else /* EFI_PROD_CODE */

// This has been made global so we don't need to worry about efiReadPin having access the object
//  we store it in, every time we need to use efiReadPin.
bool mockPinStates[BRAIN_PIN_COUNT];

bool efiReadPin(brain_pin_e pin) {
	return mockPinStates[static_cast<int>(pin)];
}

void setMockState(brain_pin_e pin, bool state) {
	mockPinStates[static_cast<int>(pin)] = state;
}

#endif /* EFI_PROD_CODE */

bool efiIsInputPinInverted(pin_input_mode_e mode) {
	return ((mode == PI_INVERTED_DEFAULT) ||
			(mode == PI_INVERTED_PULLUP) ||
			(mode == PI_INVERTED_PULLDOWN));
}

bool efiReadPin(brain_pin_e pin, pin_input_mode_e mode) {
	return efiReadPin(pin) ^ efiIsInputPinInverted(mode);
}
