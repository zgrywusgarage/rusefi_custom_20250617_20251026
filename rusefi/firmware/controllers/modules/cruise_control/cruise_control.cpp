#include "pch.h"
#include "cruise_control.h"
#include "electronic_throttle.h"
#include "cruise_control_state_generated.h"
#include "engine.h"
#include "limp_manager.h"
#include <algorithm>

// NOTE: requires two new class members in CruiseControlModule (see explanation below):
//   bool cc_nobrake = false;            // state bit for "no brake pin configured"
//   bool cc_brakePinErrorLatched = false; // prevents spamming criticalError()

bool CruiseControlModule::isSafe() {
	return !unsafeConditions();
}

bool CruiseControlModule::unsafeConditions() { // any of these match, shut system down
	bool dangerous = false;

	cc_overspeed = false;
	cc_underspeed = false;
	cc_overrpm = false;
	cc_underrpm = false;
	cc_overtps = false;
	cc_overspeedband = false;
	cc_underspeedband = false;
	cc_overrpmband = false;
	cc_underrpmband = false;
	cc_badtps = false;
	cc_badpedal = false;
	cc_overpedal = false;
	cc_maxpedal = false;
	cc_accdec_period = false;
	cc_disarm_pending = false;
	cc_pedal_release_pending = false;
	cc_warning = false;
	cc_close_to_limit = false;
	cc_recent_cut = false;
	cc_noetb = false;
	cc_brake = false;
	cc_clutch_down = false;
	cc_clutch_up = false;
	cc_nobrake = false;   // NEW

	// ETB must be available
	if (!isEtbAvailable()) {
		cc_noetb = true;
		dangerous = true; // FIX: must be unsafe if no ETB authority
	}

	// Hard safety: a brake switch pin must be configured
	if (!isBrainPinValid(engineConfiguration->brakePedalPin)) {
		cc_nobrake = true;
		dangerous = true;
	}

	if (engine->module<LimpManager>()->getTimeSinceAnyCut() < 2) {
		cc_recent_cut = true;
		dangerous = true;
	}

	if (cc_tpsSetpoint >= config->cc_max_soft_etb - (config->cc_max_soft_etb * 0.10f)) { // within 10% of limit
		cc_warning = true;
		cc_close_to_limit = true;
	}

	auto speed = Sensor::getOrZero(SensorType::VehicleSpeed);
	auto rpm = Sensor::getOrZero(SensorType::Rpm);
	auto pedal = Sensor::getOrZero(SensorType::AcceleratorPedal);
	auto tps = Sensor::getOrZero(SensorType::Tps1);

	// using vehicle speed
	if (engineConfiguration->cruiseControlUseVehicleSpeed) {
		// speed too fast global
		if (speed > config->cc_maxSpeed) { cc_overspeed = true; dangerous = true; }
		// speed too slow global
		if (speed < config->cc_minSpeed) { cc_underspeed = true; dangerous = true; }
		// speed too fast from setpoint
		if (speed > cc_setpoint_speed + config->cc_speedBandHigh) {
			if (cc_cruiseState == CC_STATE_ENGAGED) {
				cc_overspeedband = true;
				if (cc_accdec_request_timer.hasElapsedSec(config->cc_accdec_request_timeout)) {
					dangerous = true;
				} else {
					cc_accdec_period = true;
					cc_disarm_pending = true;
					cc_warning = true;
				}
			}
		}

		// speed too slow from setpoint
		if (speed < cc_setpoint_speed - config->cc_speedBandLow) {
			if (cc_cruiseState == CC_STATE_ENGAGED) {
				cc_underspeedband = true;
				if (cc_accdec_request_timer.hasElapsedSec(config->cc_accdec_request_timeout)) {
					dangerous = true;
				} else {
					cc_accdec_period = true;
					cc_disarm_pending = true;
					cc_warning = true;
				}
			}
		}
	}

	// rpm too fast from setpoint
	if (rpm > cc_setpoint_rpm + config->cc_rpmBandHigh) {
		if (cc_cruiseState == CC_STATE_ENGAGED) {
			cc_overrpmband = true;
			if (cc_accdec_request_timer.hasElapsedSec(config->cc_accdec_request_timeout)) {
				dangerous = true;
			} else {
				cc_accdec_period = true;
				cc_disarm_pending = true;
				cc_warning = true;
			}
		}
	}

	// rpm too slow from setpoint
	if (rpm < cc_setpoint_rpm - config->cc_rpmBandLow) {
		if (cc_cruiseState == CC_STATE_ENGAGED) {
			cc_underrpmband = true;
			if (cc_accdec_request_timer.hasElapsedSec(config->cc_accdec_request_timeout)) {
				dangerous = true;
			} else {
				cc_accdec_period = true;
				cc_disarm_pending = true;
				cc_warning = true;
			}
		}
	}

	// pedal latching for disengage detection
	if ((pedal > config->cc_maxThrottlePedalAllowedToStayEngaged && !engineConfiguration->cruiseControlAllowPedalUpToEngage)
	 || (pedal > std::min(cc_pedalAtEngagePct + 1.0f, 90.0f) && engineConfiguration->cruiseControlAllowPedalUpToEngage)) {
		if (cc_cruiseState == CC_STATE_ENGAGED) {
			cc_overpedal = true;
		}

		// if pedal is latched, disengage, regardless of timeout
		if (cc_pedal_latched && cc_cruiseState == CC_STATE_ENGAGED) {
			dangerous = true;
		}
		if (cc_cruiseState == CC_STATE_ENGAGED && config->cc_pedal_release_seconds > 0) {
			if (cc_engage_timer.hasElapsedSec(config->cc_pedal_release_seconds) && config->cc_pedal_release_seconds > 0) {
				dangerous = true;
			} else {
				cc_pedal_release_pending = true;
				if (config->cc_pedal_release_seconds > 0) {
					cc_disarm_pending = true;
					cc_warning = true;
				}
				cc_pedal_latched = false;
			}
		}
	}

	// pedal latching for disengage detection
	if (((pedal < config->cc_maxThrottlePedalAllowedToStayEngaged && !engineConfiguration->cruiseControlAllowPedalUpToEngage)
	  || (pedal < std::min(cc_pedalAtEngagePct + 1.0f, 90.0f) && engineConfiguration->cruiseControlAllowPedalUpToEngage))
		&& cc_cruiseState == CC_STATE_ENGAGED) {
		cc_pedal_latched = true;
	}

	// brake, clutch up/down cancel cruise
	// Brake is unconditional (hard requirement). If it's active, CC is unsafe.
	if (engine->brakePedalSwitchedState) {
		cc_brake = true;
		dangerous = true;
	}

	if (engine->engineState.clutchDownState && engineConfiguration->cruiseControlReadClutchPedal) {
		cc_clutch_down = true;
		dangerous = true;
	}

	if ((!engine->clutchUpSwitchedState && engineConfiguration->cruiseControlReadClutchUp)) {
		cc_clutch_up = true;
		dangerous = true;
	}

	// failsafes - pedal too high, disengage
	if (pedal > config->cc_maxThrottlePedalAllowedToEngage) { cc_maxpedal = true; dangerous = true; }
	// tps too high disengage
	if (tps > config->cc_unsafeTps) { cc_overtps = true; dangerous = true; }
	// too fast rpm disengage
	if (rpm > config->cc_maxRpm) { cc_overrpm = true; dangerous = true; }
	// too slow rpm disengage
	if (rpm < config->cc_minRpm) { cc_underrpm = true; dangerous = true; }
	// no pedal valid sensor, disengage
	if (!Sensor::get(SensorType::AcceleratorPedal).Valid) { cc_badpedal = true; dangerous = true; }
	// no tps valid sensor, disengage
	if (!Sensor::get(SensorType::Tps1).Valid) { cc_badtps = true; dangerous = true; }

	cc_unsafe = dangerous;
	return dangerous;
}

bool CruiseControlModule::isEtbAvailable() const {
    return getLimpManager()->allowElectronicThrottle();
}

void CruiseControlModule::applyThrottleFromError(float error) {
	if (cc_cruiseState != CC_STATE_ENGAGED) {
		return;
	}
	float cmd;

	if (engineConfiguration->cruiseControlUseVehicleSpeed) {
		cmd = config->cc_proportionalGainSPEED * error;
	} else {
		cmd = config->cc_proportionalGainRPM * error;
	}
	cmd = clampF(-config->cc_maxEtbAdjustmentClose, cmd, config->cc_maxEtbAdjustmentOpen);

	if (engineConfiguration->cruiseControlAverageAdjustment) {
		cc_adjustment_average.setSmoothingFactor(config->cc_smooth_exp_average);
		cmd = cc_adjustment_average.initOrAverage(cmd);
	}
	cc_adjustment = cmd;
	cc_etb_target = cmd + cc_tpsSetpoint; // this is the adjustment to the throttle position that we started with
	if (config->cc_setpoint_adjust_rate > 0) {
		cc_tpsSetpoint += config->cc_setpoint_adjust_rate * error;
	}
	cc_etb_target = clampF(0, cc_etb_target, config->cc_max_soft_etb);
}

float CruiseControlModule::getCruiseControlEtbTarget() {
	if (cc_cruiseState == CC_STATE_ENGAGED && isSafe()) {
		return clampF(0, cc_etb_target, config->cc_max_soft_etb);
	}
	return 0;
}

void CruiseControlModule::onSlowCallback() {
	// HARD CONFIG ERROR: CC enabled but no brake pin configured
	if (engineConfiguration->cruiseControlEnabled && !isBrainPinValid(engineConfiguration->brakePedalPin)) {
		if (!cc_brakePinErrorLatched) {
			criticalError("Cruise control enabled but no brakePedalPin configured. Set a valid brakePedalPin or disable cruiseControl.");
			cc_brakePinErrorLatched = true;
		}
		// reflect disabled state and shut down CC this cycle
		cc_disabled = true;
		cruiseControlOff();

		// update state bits for logging/indicators before returning
		cc_off     = true;
		cc_armed   = false;
		cc_engaged = false;
		cc_unsafe  = true;
		return;
	} else {
		// clear latch once condition no longer holds
		if (cc_brakePinErrorLatched &&
			(!engineConfiguration->cruiseControlEnabled || isBrainPinValid(engineConfiguration->brakePedalPin))) {
			cc_brakePinErrorLatched = false;
		}
	}

	// update state bits for logging and indicators
	cc_off = cc_cruiseState == CC_STATE_OFF;
	cc_armed = cc_cruiseState == CC_STATE_ARMED;
	cc_engaged = cc_cruiseState == CC_STATE_ENGAGED;
	cc_unsafe = unsafeConditions();

	// disabled if feature off OR missing mandatory brake pin
	cc_disabled = !engineConfiguration->cruiseControlEnabled
	           || !isBrainPinValid(engineConfiguration->brakePedalPin);

	if (cc_disabled) { // if cruise control is disabled, shut it down
		cruiseControlOff();
		// refresh exported bits after forced OFF
		cc_off     = true;
		cc_armed   = false;
		cc_engaged = false;
		return;
	}

	if (!isSafe()) { // if unsafe, disarm it, but don't turn off the system
		if (cc_cruiseState == CC_STATE_OFF) {
			cruiseControlOff();
		}

		if (cc_cruiseState == CC_STATE_ARMED || cc_cruiseState == CC_STATE_ENGAGED) {
			cruiseControlOffWithoutDisarm();
		}
		// recompute exported bits after state change
		cc_off     = cc_cruiseState == CC_STATE_OFF;
		cc_armed   = cc_cruiseState == CC_STATE_ARMED;
		cc_engaged = cc_cruiseState == CC_STATE_ENGAGED;
		return;
	}

	if (cc_cruiseState == CC_STATE_OFF) {  // if cruise is off, do nothing
		cruiseControlOff(); // make real sure it's off
		cc_off     = true;
		cc_armed   = false;
		cc_engaged = false;
		return;
	}

	auto rpm = Sensor::getOrZero(SensorType::Rpm);
	auto speed = Sensor::getOrZero(SensorType::VehicleSpeed);
	float error = 0;

	if (cc_cruiseState == CC_STATE_ENGAGED) {
		// if we're here, it's safe to keep cruise control engaged
		if (engineConfiguration->cruiseControlUseVehicleSpeed) {
			cc_error_speed = cc_setpoint_speed - speed;
			if (cc_error_speed > config->cc_speedDeadBandHigh || cc_error_speed < -config->cc_speedDeadBandLow) {
				error = cc_error_speed;
				cc_in_deadband = false;
			} else {
				cc_in_deadband = true;
			}
		} else {
			cc_error_rpm = cc_setpoint_rpm - rpm;
			if (cc_error_rpm > config->cc_rpmDeadBandHigh || cc_error_rpm < -config->cc_rpmDeadBandLow) {
				error = cc_error_rpm;
				cc_in_deadband = false;
			} else {
				cc_in_deadband = true;
			}
		}
		applyThrottleFromError(error);
	}
}

void CruiseControlModule::updateFromPins() {
	static CooldownSwitch enableSw, setSw, offSw, resumeSw, incSw, decSw;

	if (isBrainPinValid(engineConfiguration->cruiseControlEnablePin) &&
		enableSw.triggered(efiReadPin(engineConfiguration->cruiseControlEnablePin)))
		cruiseControlEnable();

	if (isBrainPinValid(engineConfiguration->cruiseControlOnSetSpeedPin) &&
		setSw.triggered(efiReadPin(engineConfiguration->cruiseControlOnSetSpeedPin)))
		cruiseControlOnSetSpeed(false);

	if (isBrainPinValid(engineConfiguration->cruiseControlOffPin) &&
		offSw.triggered(efiReadPin(engineConfiguration->cruiseControlOffPin)))
		cruiseControlOff();

	if (isBrainPinValid(engineConfiguration->cruiseControlResumePin) &&
		resumeSw.triggered(efiReadPin(engineConfiguration->cruiseControlResumePin)))
		cruiseControlResume();

	if (isBrainPinValid(engineConfiguration->cruiseControlIncPin) &&
		incSw.triggered(efiReadPin(engineConfiguration->cruiseControlIncPin)))
		cruiseControlInc();

	if (isBrainPinValid(engineConfiguration->cruiseControlDecPin) &&
		decSw.triggered(efiReadPin(engineConfiguration->cruiseControlDecPin)))
		cruiseControlDec();
}

void CruiseControlModule::cruiseControlOffWithoutDisarm() {
	cc_cruiseState = CC_STATE_ARMED; // put it in armed state so it doesn't immediately go to off when in cruise control
	cc_dfcoinhibit = false;
	cc_in_deadband = false;
}

void CruiseControlModule::cruiseControlOff() {
	cc_cruiseState = CC_STATE_OFF;
	cc_dfcoinhibit = false;
	cc_pedal_latched = false;
	cc_in_deadband = false;
	// keep prior values; state is disabled, and lua adjustments is 0
	// cc_adjustment = 0;
	// cc_tpsSetpoint = 0;
}

void CruiseControlModule::cruiseControlEnable() {
	// HARD REQUIREMENT: valid brake pin or throw a critical error once
	if (!isBrainPinValid(engineConfiguration->brakePedalPin)) {
		if (!cc_brakePinErrorLatched) {
			criticalError("Cruise control enabled but no brakePedalPin configured. Set a valid brakePedalPin or disable cruiseControl.");
			cc_brakePinErrorLatched = true;
		}
		return;
	}

	if (cc_cruiseState == CC_STATE_OFF) {
		cruiseControlOff();
		cc_cruiseState = CC_STATE_ARMED;
		cc_pedal_latched = false;
		cc_in_deadband = false;
		return;
	}

	if ((cc_cruiseState == CC_STATE_ENGAGED || cc_cruiseState == CC_STATE_SUSPENDED || cc_cruiseState == CC_STATE_ARMED)
		&& engineConfiguration->cruiseControlEnableTogglesState) {
		cruiseControlOff();
		cc_cruiseState = CC_STATE_OFF;
		cc_pedal_latched = false;
		cc_in_deadband = false;
		return;
	}
}

void CruiseControlModule::cruiseControlResume() {
	cruiseControlOnSetSpeed(true);
}

void CruiseControlModule::cruiseControlInc() {
	if (cc_cruiseState != CC_STATE_ENGAGED) {
		return;
	}
	if (engineConfiguration->cruiseControlUseVehicleSpeed) {
		cc_setpoint_speed += config->cc_kmhstep;
		if (cc_setpoint_speed > config->cc_maxSpeed) {
			cc_setpoint_speed = config->cc_maxSpeed;
		}
	} else {
		cc_setpoint_rpm += config->cc_rpmstep;
		if (cc_setpoint_rpm > config->cc_maxRpm) {
			cc_setpoint_rpm = config->cc_maxRpm;
		}
	}
	cc_accdec_request_timer.reset();
}

void CruiseControlModule::cruiseControlDec() {
	if (cc_cruiseState != CC_STATE_ENGAGED) {
		return;
	}
	if (engineConfiguration->cruiseControlUseVehicleSpeed) {
		cc_setpoint_speed -= config->cc_kmhstep;
		if (cc_setpoint_speed < config->cc_minSpeed) {
			cc_setpoint_speed = config->cc_minSpeed;
		}
	} else {
		cc_setpoint_rpm -= config->cc_rpmstep;
		if (cc_setpoint_rpm < config->cc_minRpm) {
			cc_setpoint_rpm = config->cc_minRpm;
		}
	}
	cc_accdec_request_timer.reset();
}

void CruiseControlModule::cruiseControlOnSetSpeed(bool is_resume) {
	// HARD REQUIREMENT: brake pin must be present to engage
	if (!isBrainPinValid(engineConfiguration->brakePedalPin)) {
		if (!cc_brakePinErrorLatched) {
			criticalError("Cruise control enabled but no brakePedalPin configured. Set a valid brakePedalPin or disable cruiseControl.");
			cc_brakePinErrorLatched = true;
		}
		return;
	}
	// Do not engage while brake is currently active (wiring fault or driver braking)
	if (engine->brakePedalSwitchedState) {
		cc_brake = true;
		return;
	}

	if (cc_cruiseState != CC_STATE_ARMED && cc_cruiseState != CC_STATE_ENGAGED) {
		return;
	}

	if (!is_resume && cc_cruiseState == CC_STATE_ARMED) { // entering cruise control
		if (engineConfiguration->cruiseControlUseVehicleSpeed) {
			cc_setpoint_speed = Sensor::getOrZero(SensorType::VehicleSpeed);
		}
		cc_setpoint_rpm = Sensor::getOrZero(SensorType::Rpm);
		// we grab the target, not the actual throttle position
		// TODO: we should grab the target from the correct throttle controller
		cc_tpsSetpoint = cc_etb_from_engine;
		cc_pedalAtEngagePct = Sensor::getOrZero(SensorType::AcceleratorPedal);
		cc_accdec_request_timer.reset();
	}

	cc_engage_timer.reset();
	cc_cruiseState = CC_STATE_ENGAGED;
	cc_adjustment = 0; // start with no adjustment and running TPS
	cc_dfcoinhibit = true;
	applyThrottleFromError(0);
}

float CruiseControlModule::getCruiseControlAdjustment() {
	if (cc_cruiseState != CC_STATE_ENGAGED) {
		return 0;
	}
	return cc_tpsSetpoint + cc_adjustment;
}

bool CruiseControlModule::dfcoInhibit() {
	if (cc_cruiseState != CC_STATE_ENGAGED) {
		return false;
	}
	return cc_dfcoinhibit && engineConfiguration->cruiseControlInhibitDFCO;
}

void CruiseControlModule::disengageExternal() {
	cruiseControlOffWithoutDisarm();
}