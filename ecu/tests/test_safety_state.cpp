// Tests for task B (SafetyStateMachine).
// Deliberately NOT written for you: the expected values ARE your design decisions.
// Write one test per decision in docs/design-decisions.md, then implement until it passes.
#include <gtest/gtest.h>

#include "sup/safety_state.hpp"

using namespace sup;

// Works with the placeholder too: valid requests are passed through.
TEST(SafetyState, ValidRequestIsForwarded) {
    SafetyStateMachine sm;
    sm.onRequest(E2EStatus::Ok, 60.0, 0.00);
    const auto out = sm.cycle(0.01);
    EXPECT_DOUBLE_EQ(out.brakeCmdPct, 60.0);
}

TEST(SafetyState, DISABLED_TimeoutLeadsToSafeStop) {
    // TODO(you): after your timeout with no valid frame, expect SafeStop, kTimeout flag,
    // and the brake level you chose for SAFE_STOP.
    GTEST_SKIP() << "Write this test from your design decision";
}

TEST(SafetyState, DISABLED_SingleCrcErrorIsDebounced) {
    // TODO(you): one CrcError should (or should not?) change the state. Your call.
    GTEST_SKIP() << "Write this test from your design decision";
}

TEST(SafetyState, DISABLED_RepeatedFramesAreNotTrusted) {
    // TODO(you): a frozen counter means the sender is stuck. What do you do, and after how many?
    GTEST_SKIP() << "Write this test from your design decision";
}

TEST(SafetyState, DISABLED_SafeStopIsLatched) {
    // TODO(you): once in SafeStop, does a valid frame bring you back to Normal? Why / why not?
    GTEST_SKIP() << "Write this test from your design decision";
}
