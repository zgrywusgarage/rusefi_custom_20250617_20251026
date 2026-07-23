#pragma once

#include "pch.h"

#if EFI_BMW_IBUS

// UART selection unchanged
#define IBUS_SERIAL_DEVICE SD2

// Lifecycle
void initIbus();
void startIbus();
void stopIbus();

/* Optional raw send:
 * msg layout: [SRC][LEN][DST][DATA..][CHK auto-added]
 * Pass pointer to SRC. LEN counts DST..CHK (standard IBUS).
 * This function computes CHK and transmits immediately.
 */
void ibusWrite(const uint8_t* msg);

// ===== Decoded IBUS MFL buttons =====
// Destination-agnostic (accept 0x48 and 0x68). Source must be 0x50.

// 9 exposed logical buttons:
//
// - Left, Right, Tel  -> momentary OR latching (config bits)
// - LeftLong, RightLong, TelLong -> latching-only
// - VolPlus, VolMinus -> latching-only with cooldown
// - Rt                -> latching-only (single-frame IBUS nature)

bool ibusLeftButton();
bool ibusLeftLongButton();

bool ibusRightButton();
bool ibusRightLongButton();

bool ibusTelButton();
bool ibusTelLongButton();

bool ibusVolPlusButton();
bool ibusVolMinusButton();

bool ibusRtButton();

#endif