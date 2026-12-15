// SafetyStateMachine: AEB communication monitoring and safe states.
// The expected values follow docs/design-decisions.md.
#include <gtest/gtest.h>

#include "sup/safety_state.hpp"

using namespace sup;

namespace {
// Feeds valid frames every 10 ms from t0 to t1 (exclusive) and runs cycles. Returns the last output.
ActuationOutput runValid(SafetyStateMachine& sm, double t0, double t1, double brake) {
    ActuationOutput out;
    for (double t = t0; t < t1 - 1e-9; t += 0.01) {
        sm.onRequest(t == t0 ? E2EStatus::Initial : E2EStatus::Ok, brake, t);
        out = sm.cycle(t + 0.005);
    }
    return out;
}
ActuationOutput runBad(SafetyStateMachine& sm, double t0, int frames, E2EStatus st, double brake = 0.0) {
    ActuationOutput out;
    for (int i = 0; i < frames; ++i) {
        const double t = t0 + 0.01 * i;
        sm.onRequest(st, brake, t);
        out = sm.cycle(t + 0.005);
    }
    return out;
}
}  // namespace

TEST(SafetyState, StartsInInitWithoutBraking) {
    SafetyStateMachine sm;
    const auto out = sm.cycle(0.0);
    EXPECT_EQ(out.state, SafetyState::Init);
    EXPECT_DOUBLE_EQ(out.brakeCmdPct, 0.0);
}

TEST(SafetyState, ValidRequestIsForwarded) {
    SafetyStateMachine sm;
    const auto out = runValid(sm, 0.0, 0.1, 60.0);
    EXPECT_EQ(out.state, SafetyState::Normal);
    EXPECT_DOUBLE_EQ(out.brakeCmdPct, 60.0);
}

TEST(SafetyState, NoFrameAtStartupLeadsToSafeStop) {
    SafetyStateMachine sm;
    ActuationOutput out;
    for (double t = 0.0; t < 0.3; t += 0.01) out = sm.cycle(t);
    EXPECT_EQ(out.state, SafetyState::SafeStop);
    EXPECT_TRUE(out.faultFlags & fault::kTimeout);
}

TEST(SafetyState, TimeoutLeadsToDegradedThenSafeStop) {
    SafetyStateMachine sm;
    runValid(sm, 0.0, 1.0, 0.0);  // last valid frame at 0.99
    EXPECT_EQ(sm.cycle(1.015).state, SafetyState::Normal);    // 25 ms: still fine
    EXPECT_EQ(sm.cycle(1.025).state, SafetyState::Degraded);  // 35 ms > 30 ms
    const auto out = sm.cycle(1.045);                         // 55 ms > 50 ms
    EXPECT_EQ(out.state, SafetyState::SafeStop);
    EXPECT_TRUE(out.faultFlags & fault::kTimeout);
    EXPECT_GE(out.brakeCmdPct, 50.0);
}

TEST(SafetyState, SingleCrcErrorIsDebounced) {
    SafetyStateMachine sm;
    runValid(sm, 0.0, 0.5, 0.0);
    const auto out = runBad(sm, 0.5, 1, E2EStatus::CrcError);
    EXPECT_EQ(out.state, SafetyState::Normal);
    EXPECT_TRUE(out.faultFlags & fault::kCrc);  // logged, but no reaction yet
}

TEST(SafetyState, CorruptedFramesNeverCausePhantomBraking) {
    SafetyStateMachine sm;
    runValid(sm, 0.0, 0.5, 0.0);
    // Corrupted frames claim 80 % brake: must be ignored.
    const auto out = runBad(sm, 0.5, 3, E2EStatus::CrcError, 80.0);
    EXPECT_EQ(out.state, SafetyState::Degraded);
    EXPECT_DOUBLE_EQ(out.brakeCmdPct, 0.0);
}

TEST(SafetyState, RepeatedFramesLeadToSafeStop) {
    SafetyStateMachine sm;
    runValid(sm, 0.0, 0.5, 0.0);
    const auto out = runBad(sm, 0.5, 5, E2EStatus::Repeated);
    EXPECT_EQ(out.state, SafetyState::SafeStop);
    EXPECT_TRUE(out.faultFlags & fault::kRepeated);
}

TEST(SafetyState, DegradedHoldsTheHighestBrakeRequest) {
    SafetyStateMachine sm;
    runValid(sm, 0.0, 0.5, 60.0);
    const auto out = runBad(sm, 0.5, 2, E2EStatus::CrcError);
    EXPECT_EQ(out.state, SafetyState::Degraded);
    EXPECT_DOUBLE_EQ(out.brakeCmdPct, 60.0);  // never releases an applied brake
}

TEST(SafetyState, DegradedRecoversAfterTenGoodFrames) {
    SafetyStateMachine sm;
    runValid(sm, 0.0, 0.5, 0.0);
    runBad(sm, 0.5, 2, E2EStatus::CrcError);
    ActuationOutput out;
    for (int i = 0; i < 9; ++i) {
        sm.onRequest(E2EStatus::Ok, 0.0, 0.52 + 0.01 * i);
        out = sm.cycle(0.525 + 0.01 * i);
    }
    EXPECT_EQ(out.state, SafetyState::Degraded);
    sm.onRequest(E2EStatus::Ok, 0.0, 0.61);
    EXPECT_EQ(sm.cycle(0.615).state, SafetyState::Normal);
}

TEST(SafetyState, SafeStopIsLatched) {
    SafetyStateMachine sm;
    runValid(sm, 0.0, 0.5, 0.0);
    sm.cycle(0.6);  // 110 ms gap -> SAFE_STOP
    const auto out = runValid(sm, 0.6, 1.0, 0.0);
    EXPECT_EQ(out.state, SafetyState::SafeStop);  // valid frames do not bring it back
}

TEST(SafetyState, ForcedSafeStop) {
    SafetyStateMachine sm;
    runValid(sm, 0.0, 0.2, 0.0);
    sm.forceSafeStop();
    EXPECT_EQ(sm.cycle(0.2).state, SafetyState::SafeStop);
}
