#pragma once
#include <cstdint>

#include "sup/e2e.hpp"

namespace sup {

/// Values match the SafetyState signal in can/aeb.dbc.
enum class SafetyState : std::uint8_t { Init = 0, Normal = 1, Degraded = 2, SafeStop = 3 };

/// Bits of the FaultFlags signal in can/aeb.dbc.
namespace fault {
constexpr std::uint8_t kCrc = 1U << 0U;
constexpr std::uint8_t kRepeated = 1U << 1U;
constexpr std::uint8_t kSequence = 1U << 2U;
constexpr std::uint8_t kTimeout = 1U << 3U;
}  // namespace fault

const char* toString(SafetyState s);

struct ActuationOutput {
    SafetyState state = SafetyState::Init;
    double brakeCmdPct = 0.0;   ///< what the plant will actually brake with
    std::uint8_t faultFlags = 0;
};

/// Decides what brake command is safe to send, given what arrives (or doesn't) from the AEB.
///
/// >>> YOUR TASK (see docs/tasks.md, task B) <<<
/// This is the core of the project: interviewers will ask about every decision in here.
class SafetyStateMachine {
public:
    /// Called for every received AEB_BrakeRequest, after the E2E check.
    void onRequest(E2EStatus status, double brakeRequestPct, double nowS);

    /// Called every 10 ms cycle, whether or not a frame arrived. Returns what to send.
    ActuationOutput cycle(double nowS);

private:
    // Placeholder state: just remembers the last request.
    double lastRequestPct_ = 0.0;
    // TODO(you): add what you need: time of last valid frame, error counters, current state, ...
};

}  // namespace sup
