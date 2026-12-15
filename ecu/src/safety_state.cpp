#include "sup/safety_state.hpp"

namespace sup {

const char* toString(SafetyState s) {
    switch (s) {
        case SafetyState::Init: return "INIT";
        case SafetyState::Normal: return "NORMAL";
        case SafetyState::Degraded: return "DEGRADED";
        case SafetyState::SafeStop: return "SAFE_STOP";
    }
    return "?";
}

void SafetyStateMachine::onRequest(E2EStatus status, double brakeRequestPct, double nowS) {
    // ======================= YOUR TASK (task B) =======================
    // Decide which statuses you trust, and what each bad status does to your state.
    // Placeholder: trusts everything (UNSAFE baseline).
    (void)status;
    (void)nowS;
    lastRequestPct_ = brakeRequestPct;
    // ==================================================================
}

ActuationOutput SafetyStateMachine::cycle(double nowS) {
    // ======================= YOUR TASK (task B) =======================
    // Questions to answer in code AND in docs/design-decisions.md:
    //  - Timeout: how long without a valid frame before you stop trusting the AEB? Why that value?
    //  - Debounce: does one bad frame change the state, or N in a row? Why N?
    //  - DEGRADED: what do you brake with? Hold the last valid request? A minimum brake level?
    //  - SAFE_STOP: which deceleration? Can you ever leave SAFE_STOP, or only after a reset?
    //  - Set faultFlags so the logs show WHY you changed state.
    //
    // Placeholder: always NORMAL, forwards the last request (UNSAFE baseline).
    (void)nowS;
    return ActuationOutput{SafetyState::Normal, lastRequestPct_, 0};
    // ==================================================================
}

}  // namespace sup
