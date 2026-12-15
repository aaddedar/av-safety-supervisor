#include "sup/safety_state.hpp"

#include <algorithm>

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

SafetyStateMachine::SafetyStateMachine(const SafetyConfig& cfg) : cfg_(cfg) {}

bool SafetyStateMachine::isTrusted(E2EStatus s) {
    // Initial and OkSomeLost carry fresh, uncorrupted data: usable.
    // CrcError: data corrupted. Repeated: sender frozen, data stale. WrongSequence: data too old.
    return s == E2EStatus::Ok || s == E2EStatus::OkSomeLost || s == E2EStatus::Initial;
}

void SafetyStateMachine::enter(SafetyState s) {
    if (state_ == s) return;
    if (s == SafetyState::Degraded) {
        // Start holding from the last trusted request: never release a brake that was applied.
        heldRequestPct_ = lastValidRequestPct_;
    }
    state_ = s;
}

void SafetyStateMachine::onRequest(E2EStatus status, double brakeRequestPct, double nowS) {
    if (!started_) {
        started_ = true;
        startTimeS_ = nowS;
    }

    if (!isTrusted(status)) {
        // The frame's data is NOT used, so a corrupted frame can never cause phantom braking.
        ++consecutiveBad_;
        consecutiveGood_ = 0;
        if (status == E2EStatus::CrcError) faultFlags_ |= fault::kCrc;
        if (status == E2EStatus::Repeated) faultFlags_ |= fault::kRepeated;
        if (status == E2EStatus::WrongSequence) faultFlags_ |= fault::kSequence;
        return;
    }

    consecutiveBad_ = 0;
    ++consecutiveGood_;
    hasValid_ = true;
    lastValidTimeS_ = nowS;
    lastValidRequestPct_ = std::clamp(brakeRequestPct, 0.0, 100.0);
    heldRequestPct_ = std::max(heldRequestPct_, lastValidRequestPct_);
}

void SafetyStateMachine::forceSafeStop() { enter(SafetyState::SafeStop); }

ActuationOutput SafetyStateMachine::cycle(double nowS) {
    if (!started_) {
        started_ = true;
        startTimeS_ = nowS;
    }

    // ---- 1. Transitions ----
    if (state_ != SafetyState::SafeStop) {  // SAFE_STOP is latched: only a restart leaves it
        const double sinceValid = hasValid_ ? nowS - lastValidTimeS_ : nowS - startTimeS_;

        if (state_ == SafetyState::Init) {
            if (hasValid_) {
                enter(SafetyState::Normal);
            } else if (sinceValid > cfg_.startupTimeoutS) {
                faultFlags_ |= fault::kTimeout;
                enter(SafetyState::SafeStop);
            }
        }

        if (state_ == SafetyState::Normal || state_ == SafetyState::Degraded) {
            const bool longGap = sinceValid > cfg_.safeStopTimeoutS;
            const bool manyBad = consecutiveBad_ >= cfg_.safeStopAfterBad;
            const bool shortGap = sinceValid > cfg_.degradedTimeoutS;
            const bool someBad = consecutiveBad_ >= cfg_.degradedAfterBad;

            if (longGap) faultFlags_ |= fault::kTimeout;
            if (longGap || manyBad) {
                enter(SafetyState::SafeStop);
            } else if (shortGap || someBad) {
                enter(SafetyState::Degraded);
            } else if (state_ == SafetyState::Degraded && consecutiveGood_ >= cfg_.recoverAfterGood) {
                enter(SafetyState::Normal);
            }
        }
    }

    // ---- 2. Output ----
    double brake = 0.0;
    switch (state_) {
        case SafetyState::Init:
            brake = 0.0;  // no trusted request yet; the startup timeout guards this state
            break;
        case SafetyState::Normal:
            brake = lastValidRequestPct_;
            break;
        case SafetyState::Degraded:
            // Never release: keep the highest trusted request seen since entering DEGRADED.
            brake = std::max(heldRequestPct_, lastValidRequestPct_);
            break;
        case SafetyState::SafeStop:
            // Minimal risk maneuver: controlled stop, but never weaker than what AEB last asked for.
            brake = std::max({cfg_.safeStopBrakePct, lastValidRequestPct_, heldRequestPct_});
            break;
    }
    return ActuationOutput{state_, brake, faultFlags_};
}

}  // namespace sup
