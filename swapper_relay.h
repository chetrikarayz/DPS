#pragma once

#include <Arduino.h>
#include "firmware.h"
#include "watchdog.h"

// ============================================================
// SWAPPER RELAY + FEEDBACK CONTROL
// All pins/timing come from firmware.h.
//
// Switching (switchToPhase) is break-before-make: all relays off, wait the
// switch delay, confirm every contactor released, close the new one and
// confirm its feedback. It never closes a contactor while another still
// reads closed.
//
// Between swaps, monitorFeedback() compares the feedback inputs with the
// commanded phase. A mismatch that lasts FEEDBACK_MISMATCH_DEBOUNCE_MS
// latches a fault (reported in telemetry as fault / fault_reason):
//   - a contactor that should be OPEN reads CLOSED  -> all relays OFF
//     (two phases may be connected through the load)
//   - the commanded contactor dropped out            -> reported only
// A latched fault stays until feedback matches again and it is cleared
// (clear_fault command or CLEAR on the serial console), or until a later
// switch completes with verified feedback.
// ============================================================

extern unsigned long switchDelayMs;
extern char activePhase;

inline uint8_t relayOnLevel()  { return RELAY_ACTIVE_LOW ? LOW : HIGH; }
inline uint8_t relayOffLevel() { return RELAY_ACTIVE_LOW ? HIGH : LOW; }

// ------------------------------------------------------------
// Fault state
// ------------------------------------------------------------

enum class RelayFault
{
    None,
    ReleaseFailed,   // during a swap, a contactor stayed closed after release
    CloseFailed,     // during a swap, the new contactor's feedback never appeared
    DroppedOut,      // between swaps, the commanded contactor's feedback went off
    UnexpectedOn,    // between swaps, a contactor that should be open reads closed
    OutputConflict   // more than one relay output was on
};

struct RelayFaultState
{
    RelayFault kind = RelayFault::None;
    char phase = 'N';
};

inline RelayFaultState &relayFault()
{
    static RelayFaultState f;
    return f;
}

inline bool faultActive() { return relayFault().kind != RelayFault::None; }

inline void latchFault(RelayFault kind, char phase)
{
    RelayFaultState &f = relayFault();
    if (f.kind == kind && f.phase == phase) return;
    f.kind = kind;
    f.phase = phase;
}

inline String faultReason()
{
    const RelayFaultState &f = relayFault();
    String p = String(f.phase);
    switch (f.kind)
    {
        case RelayFault::None:           return "";
        case RelayFault::ReleaseFailed:  return p + " contactor did not release";
        case RelayFault::CloseFailed:    return p + " contactor did not close";
        case RelayFault::DroppedOut:     return p + " contactor dropped out";
        case RelayFault::UnexpectedOn:   return p + " contactor closed but not commanded";
        case RelayFault::OutputConflict: return "more than one relay output on";
    }
    return "unknown fault";
}

// True while switchToPhase() runs; the background monitor stays quiet then,
// because contactors are legitimately moving.
inline bool &relaySwitching()
{
    static bool s = false;
    return s;
}

// ------------------------------------------------------------
// Outputs
// ------------------------------------------------------------

inline void initRelays()
{
    // Latch the OFF level into the output register BEFORE switching the pin
    // to OUTPUT, so the relay inputs never see an undefined level.
    digitalWrite(RELAY_R_PIN, relayOffLevel());
    digitalWrite(RELAY_Y_PIN, relayOffLevel());
    digitalWrite(RELAY_B_PIN, relayOffLevel());

    pinMode(RELAY_R_PIN, OUTPUT);
    pinMode(RELAY_Y_PIN, OUTPUT);
    pinMode(RELAY_B_PIN, OUTPUT);

    pinMode(FB_R, INPUT);
    pinMode(FB_Y, INPUT);
    pinMode(FB_B, INPUT);

    // Re-assert, since pinMode() on some cores can reset output state.
    digitalWrite(RELAY_R_PIN, relayOffLevel());
    digitalWrite(RELAY_Y_PIN, relayOffLevel());
    digitalWrite(RELAY_B_PIN, relayOffLevel());

    activePhase = 'N';
}

inline void allRelaysOff()
{
    digitalWrite(RELAY_R_PIN, relayOffLevel());
    digitalWrite(RELAY_Y_PIN, relayOffLevel());
    digitalWrite(RELAY_B_PIN, relayOffLevel());
    activePhase = 'N';
}

// ------------------------------------------------------------
// Feedback (ACTIVE LOW)
// ------------------------------------------------------------

inline bool feedbackR_ON() { return digitalRead(FB_R) == FEEDBACK_ON; }
inline bool feedbackY_ON() { return digitalRead(FB_Y) == FEEDBACK_ON; }
inline bool feedbackB_ON() { return digitalRead(FB_B) == FEEDBACK_ON; }

inline bool rawPhaseFeedback(char phase)
{
    bool r = feedbackR_ON();
    bool y = feedbackY_ON();
    bool b = feedbackB_ON();

    if (phase == 'R') return r && !y && !b;
    if (phase == 'Y') return !r && y && !b;
    if (phase == 'B') return !r && !y && b;
    if (phase == 'N') return !r && !y && !b;
    return false;
}

// Feedback must agree on FEEDBACK_SAMPLES reads a few ms apart, so one
// bounce or noise spike cannot pass (or fail) a check on its own.
inline bool verifyPhaseFeedback(char phase)
{
    for (int i = 0; i < FEEDBACK_SAMPLES; i++)
    {
        if (!rawPhaseFeedback(phase)) return false;
        if (i + 1 < FEEDBACK_SAMPLES) delay(FEEDBACK_SAMPLE_GAP_MS);
    }
    return true;
}

inline bool verifyAllFeedbackOff() { return verifyPhaseFeedback('N'); }

// First contactor that reads closed other than `except`, or 'N'.
inline char firstClosedExcept(char except)
{
    if (except != 'R' && feedbackR_ON()) return 'R';
    if (except != 'Y' && feedbackY_ON()) return 'Y';
    if (except != 'B' && feedbackB_ON()) return 'B';
    return 'N';
}

inline int countRelaysOn()
{
    int count = 0;
    if (digitalRead(RELAY_R_PIN) == relayOnLevel()) count++;
    if (digitalRead(RELAY_Y_PIN) == relayOnLevel()) count++;
    if (digitalRead(RELAY_B_PIN) == relayOnLevel()) count++;
    return count;
}

// Output interlock: never more than one relay output on.
inline bool safetyCheck()
{
    if (countRelaysOn() > 1)
    {
        Serial.println("[FAULT] Multiple relay outputs ON -- all relays OFF");
        allRelaysOff();
        latchFault(RelayFault::OutputConflict, 'N');
        return false;
    }
    return true;
}

// ------------------------------------------------------------
// Switching
// ------------------------------------------------------------

inline bool switchToPhase(char phase)
{
    phase = toupper(phase);

    if (phase != 'R' && phase != 'Y' && phase != 'B' && phase != 'N')
    {
        Serial.println("[FAULT] Invalid phase");
        return false;
    }

    if (phase == activePhase && verifyPhaseFeedback(phase))
        return true;

    Serial.print("[SWAPPER] Switching to ");
    Serial.println(phase);

    relaySwitching() = true;

    // Break-before-make.
    allRelaysOff();
    idleDelay(switchDelayMs);

    if (!verifyAllFeedbackOff())
    {
        char stuck = firstClosedExcept('N');
        Serial.printf("[FAULT] %c contactor did not release -- not closing another phase\n", stuck);
        allRelaysOff();
        latchFault(RelayFault::ReleaseFailed, stuck);
        relaySwitching() = false;
        return false;
    }

    if (phase == 'N')
    {
        Serial.println("[SWAPPER] All phases OFF");
        relayFault() = RelayFaultState();   // verified all open: state is consistent
        relaySwitching() = false;
        return true;
    }

    if (phase == 'R') digitalWrite(RELAY_R_PIN, relayOnLevel());
    if (phase == 'Y') digitalWrite(RELAY_Y_PIN, relayOnLevel());
    if (phase == 'B') digitalWrite(RELAY_B_PIN, relayOnLevel());

    delay(FEEDBACK_SETTLE_MS);

    if (countRelaysOn() != 1)
    {
        Serial.println("[FAULT] Relay interlock violation -- all relays OFF");
        allRelaysOff();
        latchFault(RelayFault::OutputConflict, 'N');
        relaySwitching() = false;
        return false;
    }

    unsigned long start = millis();
    while (millis() - start < FEEDBACK_TIMEOUT_MS)
    {
        if (verifyPhaseFeedback(phase))
        {
            activePhase = phase;
            relayFault() = RelayFaultState();   // verified: state is consistent
            relaySwitching() = false;
            Serial.print("[SWAPPER] Phase verified: ");
            Serial.println(activePhase);
            return true;
        }
        delay(20);
        watchdogFeed();
    }

    Serial.printf("[FAULT] %c contactor feedback not confirmed -- all relays OFF\n", phase);
    allRelaysOff();
    latchFault(RelayFault::CloseFailed, phase);
    relaySwitching() = false;
    return false;
}

// ------------------------------------------------------------
// Background feedback monitor (call often: loop() and the idle hook)
// ------------------------------------------------------------

inline void monitorFeedback()
{
    static unsigned long mismatchSince = 0;
    static bool mismatching = false;

    if (relaySwitching()) { mismatching = false; return; }

    if (rawPhaseFeedback(activePhase))
    {
        mismatching = false;
        return;
    }

    unsigned long now = millis();
    if (!mismatching)
    {
        mismatching = true;
        mismatchSince = now;
        return;
    }
    if (now - mismatchSince < FEEDBACK_MISMATCH_DEBOUNCE_MS) return;

    char unexpected = firstClosedExcept(activePhase);

    if (unexpected != 'N')
    {
        // Possible phase-to-phase path through the load: open everything.
        if (activePhase != 'N' || countRelaysOn() > 0)
        {
            Serial.printf("[FAULT] %c reads closed while %c is commanded -- all relays OFF\n",
                          unexpected, activePhase);
            allRelaysOff();
        }
        if (relayFault().kind != RelayFault::UnexpectedOn || relayFault().phase != unexpected)
            Serial.printf("[FAULT] %c contactor closed but not commanded\n", unexpected);
        latchFault(RelayFault::UnexpectedOn, unexpected);
    }
    else if (activePhase != 'N' && !faultActive())
    {
        Serial.printf("[FAULT] %c contactor dropped out\n", activePhase);
        latchFault(RelayFault::DroppedOut, activePhase);
    }
}

// Clears a latched fault if feedback now matches the commanded phase.
// Does not switch any relay.
inline bool clearFault()
{
    if (!verifyPhaseFeedback(activePhase))
        return false;
    relayFault() = RelayFaultState();
    return true;
}

inline void printRelayStatus()
{
    Serial.println();
    Serial.println("========== SWAPPER STATUS ==========");

    Serial.print("Active Phase: ");
    Serial.println(activePhase);

    Serial.print("R Relay: ");
    Serial.println(digitalRead(RELAY_R_PIN) == relayOnLevel() ? "ON" : "OFF");
    Serial.print("Y Relay: ");
    Serial.println(digitalRead(RELAY_Y_PIN) == relayOnLevel() ? "ON" : "OFF");
    Serial.print("B Relay: ");
    Serial.println(digitalRead(RELAY_B_PIN) == relayOnLevel() ? "ON" : "OFF");

    Serial.print("R Feedback: ");
    Serial.println(feedbackR_ON() ? "ON" : "OFF");
    Serial.print("Y Feedback: ");
    Serial.println(feedbackY_ON() ? "ON" : "OFF");
    Serial.print("B Feedback: ");
    Serial.println(feedbackB_ON() ? "ON" : "OFF");

    Serial.print("Fault: ");
    Serial.println(faultActive() ? faultReason() : String("none"));

    Serial.println("====================================");
}
