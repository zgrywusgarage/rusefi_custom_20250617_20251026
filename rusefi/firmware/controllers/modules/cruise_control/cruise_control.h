#pragma once

#include "pch.h"
#include "engine_module.h"
#include "cruise_control_state_generated.h"
#include <rusefi/timer.h>
#include "exp_average.h"

#define CC_STATE_OFF 0
#define CC_STATE_ARMED 1
#define CC_STATE_ENGAGED 2
#define CC_STATE_SUSPENDED 3

class CruiseControlModule : public EngineModule, public cruise_control_state_s {
public:
	void onSlowCallback();
	void updateFromPins();
	float getCruiseControlAdjustment();
	bool dfcoInhibit();
	bool isSafe(); // system okay to keep operating
	float getCruiseControlEtbTarget();
	void disengageExternal();

private:
	Timer cc_engage_timer;
	Timer cc_accdec_request_timer;
	Timer cc_smooth_etb_timer;
	ExpAverage cc_adjustment_average;

	// helpers
	bool isEtbAvailable() const;
	void applyThrottleFromError(float error);
	void cruiseControlOff();
	void cruiseControlOffWithoutDisarm();
	void cruiseControlEnable();
	void cruiseControlResume();
	void cruiseControlInc();
	void cruiseControlDec();
	void cruiseControlOnSetSpeed(bool is_resume);
	bool unsafeConditions(); // disengage immediately

private:
	static constexpr float CRUISE_SWITCH_COOLDOWN_SEC = 0.3f;

	struct CooldownSwitch {
		Timer timer;
		bool wasPressed = false;

		bool triggered(bool state) {
			if (state) {
				if (!wasPressed && timer.hasElapsedSec(CRUISE_SWITCH_COOLDOWN_SEC)) {
					timer.reset();
					wasPressed = true;
					return true;
				}
			} else {
				wasPressed = false;
			}
			return false;
		}
	};
};