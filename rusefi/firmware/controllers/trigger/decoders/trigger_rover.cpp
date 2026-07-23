/*
 * @file trigger_rover.cpp
 *
 * @date Dec 27, 2015
 * @author PhilTheGeek
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#include "pch.h"

#include "trigger_rover.h"

/**
 * https://en.wikipedia.org/wiki/Rover_K-series_engine
 */
void initializeRoverK(TriggerWaveform *s) {
	s->initialize(FOUR_STROKE_CRANK_SENSOR, SyncEdge::RiseOnly);

	float tooth = 20;

	s->setTriggerSynchronizationGap(2.0);
	// wow that's odd
	s->setSecondTriggerSynchronizationGap2(0.0001, 100000);
	s->setThirdTriggerSynchronizationGap(2);

	float base = 0;

	for (int i = 0; i < 2; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}
	base += tooth;
	for (int i = 0; i < 2; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}
	base += tooth;
	for (int i = 0; i < 14; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}
	base += tooth;
	for (int i = 0; i < 3; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}
	base += tooth;
	for (int i = 0; i < 11; i++) {
		s->addEvent720(base + tooth / 2, TriggerValue::RISE);
		s->addEvent720(base + tooth, TriggerValue::FALL);
		base += tooth;
	}

}

void initializeRoverKOld(TriggerWaveform *s)
{
	s->initialize(FOUR_STROKE_SYMMETRICAL_CRANK_SENSOR, SyncEdge::RiseOnly);

	const int   slots = 18;                         // per 180°
	const int   miss  = 8;                          // missing slot index (NOT at the boundary)
	const float tooth = s->getCycleDuration() / slots;

	float a = 0.0f;
	for (int i = 0; i < slots; i++)
	{
		if (i == miss) {
			a += tooth;                              // skip one slot -> single missing tooth
			continue;
		}

		s->addEventAngle(a + tooth * 0.5f, TriggerValue::RISE);
		s->addEventAngle(a + tooth,        TriggerValue::FALL);
		a += tooth;
	}
}