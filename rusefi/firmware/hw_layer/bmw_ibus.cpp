#include "pch.h"
#include "bmw_ibus.h"

#if EFI_BMW_IBUS

static constexpr uint32_t IBUS_INTERBYTE_TIMEOUT_US = 8000;
static constexpr size_t   IBUS_MAX = 0xFF;

// Cooldown for Vol+/Vol− latching toggles.
// Frames repeat quickly; this prevents rapid flip-flop.
// Adjust if you want different feel.
static constexpr uint32_t IBUS_VOL_COOLDOWN_MS = 250;

static SerialDriver* const ibDriver = &IBUS_SERIAL_DEVICE;

static THD_WORKING_AREA(ibusThreadStack, UTILITY_THREAD_STACK_SIZE);

// RX buffer
static uint8_t rxBuf[IBUS_MAX];
static size_t  rxStart = 0;
static size_t  rxCount = 0;

// TX echo suppression
static volatile uint8_t txEchoRemain = 0;

// -------- Decoded logical button states (9) --------
// Left/Right/Tel: momentary-or-latching (config)
// *Long:          latching-only
// Vol+/Vol−:     latching-only (with cooldown)
// Rt:            latching-only
static volatile bool s_leftState      = false;
static volatile bool s_leftLongState  = false;

static volatile bool s_rightState     = false;
static volatile bool s_rightLongState = false;

static volatile bool s_telState       = false;
static volatile bool s_telLongState   = false;

static volatile bool s_volPlusState   = false;
static volatile bool s_volMinusState  = false;

static volatile bool s_rtState        = false;

// Hold tracking for short/long disambiguation
static volatile bool s_leftHeld       = false;
static volatile bool s_leftSawLong    = false;

static volatile bool s_rightHeld      = false;
static volatile bool s_rightSawLong   = false;

static volatile bool s_telHeld        = false;
static volatile bool s_telSawLong     = false;

// Cooldown clocks for volume
static systime_t s_lastVolPlusToggle  = 0;
static systime_t s_lastVolMinusToggle = 0;

// ---------- Utilities ----------
static inline uint8_t ibusCalcChk(const uint8_t* b) {
    uint8_t chk = b[0] ^ b[1];
    for (size_t i = 2; i < (size_t)b[1] + 1; i++) {
        chk ^= b[i];
    }
    return chk;
}

static inline bool ibusHasWholeFrame() {
    if (rxCount < 3) return false;
    const uint8_t len = rxBuf[rxStart + 1];
    const size_t want = (size_t)len + 2;
    return rxCount >= want;
}

static void ibusPrintFrame(const uint8_t* b) {
    const uint8_t src = b[0];
    const uint8_t len = b[1];
    const uint8_t dst = b[2];
    const size_t dataLen = (len >= 2) ? (size_t)len - 2 : 0;

    char dataBuf[128];
    size_t pos = 0;
    for (size_t i = 0; i < dataLen && (pos + 4) < sizeof(dataBuf); i++) {
        pos += chsnprintf(&dataBuf[pos], sizeof(dataBuf) - pos, " %02X", b[3 + i]);
    }
    dataBuf[pos] = '\0';

    efiPrintf("IBUS %02X>%02X len=%u data:%s", src, dst, (unsigned)len, dataBuf);
}

static void compactIfNeeded() {
    if (rxStart == 0) return;
    if (rxCount == 0) { rxStart = 0; return; }
    if (rxStart > (IBUS_MAX / 2)) {
        memmove(&rxBuf[0], &rxBuf[rxStart], rxCount);
        rxStart = 0;
    }
}

static void dropAll() {
    rxStart = 0;
    rxCount = 0;
}

// ---------- Decoding ----------
//
// Source must be 0x50 (MFL).
// Destination can be 0x48 or 0x68 (we don’t filter on dst).
//
// Mappings (your logs):
// Left:  3B 08 (press), 3B 18 (long), 3B 28 (release)
// Right: 3B 01 (press), 3B 11 (long), 3B 21 (release)
// Tel:   3B 00 (press), 3B 10 (long), 3B 20 (release)
// Vol+:  32 11 (repeats while held)
// Vol−:  32 10 (repeats while held)
// R/T:   len=3, data=01 (to 0x48)
//
// Left/Right/Tel short button semantics:
//   - momentary mode (config=false): true from press→release
//   - latching  mode (config=true):  **toggle on RELEASE iff no LONG occurred during this hold**
//
// *Long buttons: toggle on first LONG within a hold (duplicates ignored until release)
//
// Vol+/Vol−: toggle with cooldown (simple rate-limit)
//
// R/T: toggle on each event (single-frame by design)

static void ibusDecodeMfl(const uint8_t* f) {
    const uint8_t src = f[0];
    const uint8_t len = f[1];
    // const uint8_t dst = f[2]; // destination-agnostic

    if (src != 0x50) {
        return;
    }

    const size_t dataLen = (len >= 2) ? (size_t)len - 2 : 0;
    if (dataLen == 0) {
        return;
    }

    const uint8_t* data = &f[3];

    // 0x3B-prefixed multi-state buttons
    if (data[0] == 0x3B && dataLen >= 2) {
        const uint8_t code = data[1];

        switch (code) {
            // ----- Left -----
            case 0x08: // press
                if (!engineConfiguration->bmwIbusLeftLatch) {
                    s_leftState = true;          // momentary: assert on press
                }
                s_leftHeld = true;
                s_leftSawLong = false;
                break;

            case 0x18: // long
                if (s_leftHeld && !s_leftSawLong) {
                    s_leftLongState = !s_leftLongState; // toggle once per hold
                    s_leftSawLong = true;
                }
                break;

            case 0x28: // release
                if (engineConfiguration->bmwIbusLeftLatch) {
                    if (!s_leftSawLong) {
                        s_leftState = !s_leftState;      // latching: toggle on release iff no long
                    }
                } else {
                    s_leftState = false;                 // momentary: drop on release
                }
                s_leftHeld = false;
                s_leftSawLong = false;
                break;

            // ----- Right -----
            case 0x01: // press
                if (!engineConfiguration->bmwIbusRightLatch) {
                    s_rightState = true;
                }
                s_rightHeld = true;
                s_rightSawLong = false;
                break;

            case 0x11: // long
                if (s_rightHeld && !s_rightSawLong) {
                    s_rightLongState = !s_rightLongState;
                    s_rightSawLong = true;
                }
                break;

            case 0x21: // release
                if (engineConfiguration->bmwIbusRightLatch) {
                    if (!s_rightSawLong) {
                        s_rightState = !s_rightState;
                    }
                } else {
                    s_rightState = false;
                }
                s_rightHeld = false;
                s_rightSawLong = false;
                break;

            // ----- Telephone -----
            case 0x00: // press
                if (!engineConfiguration->bmwIbusTelLatch) {
                    s_telState = true;
                }
                s_telHeld = true;
                s_telSawLong = false;
                break;

            case 0x10: // long
                if (s_telHeld && !s_telSawLong) {
                    s_telLongState = !s_telLongState;
                    s_telSawLong = true;
                }
                break;

            case 0x20: // release
                if (engineConfiguration->bmwIbusTelLatch) {
                    if (!s_telSawLong) {
                        s_telState = !s_telState;
                    }
                } else {
                    s_telState = false;
                }
                s_telHeld = false;
                s_telSawLong = false;
                break;

            default:
                // ignore unknown 3B codes
                break;
        }

        return;
    }

    // Volume (0x32 prefix)
    if (data[0] == 0x32 && dataLen >= 2) {
        const uint8_t v = data[1];
        const systime_t now = chVTGetSystemTimeX();

        if (v == 0x11) { // Vol+
            if ((systime_t)(now - s_lastVolPlusToggle) >= TIME_MS2I(IBUS_VOL_COOLDOWN_MS)) {
                s_volPlusState = !s_volPlusState;
                s_lastVolPlusToggle = now;
            }
        } else if (v == 0x10) { // Vol−
            if ((systime_t)(now - s_lastVolMinusToggle) >= TIME_MS2I(IBUS_VOL_COOLDOWN_MS)) {
                s_volMinusState = !s_volMinusState;
                s_lastVolMinusToggle = now;
            }
        }

        return;
    }

    // R/T: single-byte data=0x01, len==3 (commonly to 0x48)
    if (dataLen == 1 && data[0] == 0x01 && len == 3) {
        s_rtState = !s_rtState;
        return;
    }
}

// ---------- RX processing ----------
static void processRxBytes() {
    while (ibusHasWholeFrame()) {
        const uint8_t* f = &rxBuf[rxStart];
        const uint8_t len = f[1];
        const size_t want = (size_t)len + 2;

        if (len < 2 || want > IBUS_MAX) { dropAll(); break; }

        const uint8_t chk = ibusCalcChk(f);
        const uint8_t got = f[len + 1];

        if (chk == got) {
            if (engineConfiguration->bmwIbusVerbose) ibusPrintFrame(f);
            ibusDecodeMfl(f);

            rxStart += want;
            rxCount -= want;
            if (rxCount == 0) rxStart = 0;
            compactIfNeeded();
        } else {
            dropAll();
            break;
        }
    }
}

static THD_FUNCTION(ibusThread, arg) {
    (void)arg;
    chRegSetThreadName("ibus");

    while (true) {
        uint8_t burst[64];
        const size_t got =
            chnReadTimeout(ibDriver, burst, sizeof(burst), TIME_US2I(IBUS_INTERBYTE_TIMEOUT_US));

        if (got == 0) {
            if (rxCount > 0 && !ibusHasWholeFrame()) { dropAll(); }
            continue;
        }

        size_t offset = 0;
        if (txEchoRemain > 0) {
            const size_t skip = (got >= txEchoRemain) ? txEchoRemain : got;
            offset = skip;
            txEchoRemain = (uint8_t)(txEchoRemain - skip);
            if (offset == got) continue;
        }

        compactIfNeeded();

        const size_t append = got - offset;
        if (rxStart + rxCount + append > IBUS_MAX) {
            dropAll();
            continue;
        }

        memcpy(&rxBuf[rxStart + rxCount], &burst[offset], append);
        rxCount += append;

        processRxBytes();
    }
}

// ---------- Public API ----------
void startIbus() {
    if (!engineConfiguration->bmwIbusEnabled) return;

#if EFI_PROD_CODE
    efiSetPadMode("IBUS UART RX", Gpio::D6, PAL_MODE_ALTERNATE(TS_SERIAL_AF));
    efiSetPadMode("IBUS UART TX", Gpio::D5, PAL_MODE_ALTERNATE(TS_SERIAL_AF));
#endif

    static SerialConfig cfg = {
#if EFI_PROD_CODE
        .speed = 0,
        .cr1 = USART_CR1_PCE,
        .cr2 = USART_CR2_STOP1_BITS,
        .cr3 = 0
#endif
    };

    cfg.speed = 9600;
    sdStart(ibDriver, &cfg);
}

void stopIbus() {
#if EFI_PROD_CODE
    if (activeConfiguration.bmwIbusEnabled) {
        efiSetPadUnused(Gpio::D6);
        efiSetPadUnused(Gpio::D5);
        sdStop(ibDriver);
    }
#endif
}

void initIbus() {
    if (!engineConfiguration->bmwIbusEnabled) return;

    startIbus();

    rxStart = 0;
    rxCount = 0;
    txEchoRemain = 0;

    // Reset decoded states and timers
    s_leftState = false;     s_leftLongState = false;
    s_rightState = false;    s_rightLongState = false;
    s_telState = false;      s_telLongState = false;
    s_volPlusState = false;  s_volMinusState = false;
    s_rtState = false;

    s_leftHeld = false;  s_leftSawLong = false;
    s_rightHeld = false; s_rightSawLong = false;
    s_telHeld = false;   s_telSawLong = false;

    s_lastVolPlusToggle  = chVTGetSystemTimeX();
    s_lastVolMinusToggle = chVTGetSystemTimeX();

    chThdCreateStatic(ibusThreadStack, sizeof(ibusThreadStack), NORMALPRIO, ibusThread, nullptr);
}

void ibusWrite(const uint8_t* msg) {
    if (!engineConfiguration->bmwIbusEnabled) return;

    const uint8_t len  = msg[1];
    const size_t  want = (size_t)len + 2;
    if (want < 3 || want >= IBUS_MAX) return;

    uint8_t out[IBUS_MAX];
    memcpy(out, msg, want);
    out[len + 1] = ibusCalcChk(out);

    txEchoRemain = (uint8_t)(len + 2);

    chnWrite(ibDriver, out, len + 2);
}

// ---------- Getters ----------
bool ibusLeftButton()      { return s_leftState; }
bool ibusLeftLongButton()  { return s_leftLongState; }

bool ibusRightButton()     { return s_rightState; }
bool ibusRightLongButton() { return s_rightLongState; }

bool ibusTelButton()       { return s_telState; }
bool ibusTelLongButton()   { return s_telLongState; }

bool ibusVolPlusButton()   { return s_volPlusState; }
bool ibusVolMinusButton()  { return s_volMinusState; }

bool ibusRtButton()        { return s_rtState; }

#endif