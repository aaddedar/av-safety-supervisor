#pragma once
#include <cstdint>

#include "sup/e2e.hpp"

namespace sup {

/// Values match the SafetyState signal in can/aeb.dbc.
enum class SafetyState : std::uint8_t { Init = 0, Normal = 1, Degraded = 2, SafeStop = 3 };

/// Bits of the FaultFlags signal in can/aeb.dbc. Sticky: once set, they stay set until reset.
namespace fault {
constexpr std::uint8_t kCrc = 1U << 0U;       ///< AEB channel
constexpr std::uint8_t kRepeated = 1U << 1U;  ///< AEB channel
constexpr std::uint8_t kSequence = 1U << 2U;  ///< AEB channel
constexpr std::uint8_t kTimeout = 1U << 3U;   ///< AEB channel
constexpr std::uint8_t kPercCrc = 1U << 4U;       ///< perception channel
constexpr std::uint8_t kPercSequence = 1U << 5U;  ///< perception channel (repeated or jump)
constexpr std::uint8_t kPercTimeout = 1U << 6U;   ///< perception channel
}  // namespace fault

const char* toString(SafetyState s);

struct ActuationOutput {
    SafetyState state = SafetyState::Init;
    double brakeCmdPct = 0.0;  ///< what the vehicle will actually brake with
    std::uint8_t faultFlags = 0;
};

/// Tuning parameters. Every value is justified in docs/design-decisions.md.
struct SafetyConfig {
    double degradedTimeoutS = 0.030;  ///< no valid frame for 3 cycles  -> DEGRADED
    double safeStopTimeoutS = 0.050;  ///< no valid frame for 5 cycles  -> SAFE_STOP
    double startupTimeoutS = 0.200;   ///< no valid frame at all after start -> SAFE_STOP
    int degradedAfterBad = 2;         ///< consecutive bad frames -> DEGRADED
    int safeStopAfterBad = 5;         ///< consecutive bad frames -> SAFE_STOP
    int recoverAfterGood = 10;        ///< consecutive good frames: DEGRADED -> NORMAL
    double safeStopBrakePct = 50.0;   ///< minimum brake in SAFE_STOP (about 4.5 m/s^2)
};

/// Decides which brake command is safe to send, given what arrives (or doesn't) from the AEB.
///
///   INIT     --first valid frame-------------> NORMAL
///   NORMAL   --2 bad frames or 30 ms gap------> DEGRADED --10 good frames--> NORMAL
///   any      --5 bad frames or 50 ms gap------> SAFE_STOP (latched until ECU reset)
///   INIT     --no valid frame within 200 ms---> SAFE_STOP
class SafetyStateMachine {
public:
    explicit SafetyStateMachine(const SafetyConfig& cfg = {});

    /// Called for every received AEB_BrakeRequest, after the E2E check.
    void onRequest(E2EStatus status, double brakeRequestPct, double nowS);

    /// Called every 10 ms cycle, whether or not a frame arrived. Returns what to send.
    ActuationOutput cycle(double nowS);

    /// Forces the latched SAFE_STOP, e.g. when the supervisor requests a minimal risk maneuver.
    void forceSafeStop();

    SafetyState state() const { return state_; }

private:
    static bool isTrusted(E2EStatus s);
    void enter(SafetyState s);

    SafetyConfig cfg_;
    SafetyState state_ = SafetyState::Init;
    std::uint8_t faultFlags_ = 0;

    bool started_ = false;
    double startTimeS_ = 0.0;
    bool hasValid_ = false;
    double lastValidTimeS_ = 0.0;
    double lastValidRequestPct_ = 0.0;
    double heldRequestPct_ = 0.0;  ///< highest request seen since entering DEGRADED

    int consecutiveBad_ = 0;
    int consecutiveGood_ = 0;
};

}  // namespace sup
