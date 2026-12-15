#pragma once
#include <cstdint>

#include "sup/e2e.hpp"
#include "sup/messages.hpp"

namespace sup {

/// Tuning parameters. Every value is justified in docs/design-decisions.md.
struct SupervisorConfig {
    double maxDecelMps2 = 9.0;          ///< deceleration at 100 % brake (vehicle model)
    double overrideTtcS = 3.0;          ///< only intervene when TTC is below this
    double standstillMarginM = 2.0;     ///< distance to keep to the lead vehicle when stopped
    double overrideMarginPct = 10.0;    ///< extra brake on top of the required minimum
    double overrideToleranceMps2 = 2.5; ///< only override if the AEB is short by more than this
    double minVisibilityM = 60.0;       ///< ODD: below this, the stack is outside its design domain
    double oddDebounceS = 0.10;         ///< ODD / sensor condition must persist this long
    double perceptionTimeoutS = 0.10;   ///< no trusted perception frame -> blind -> MRM
    double startupTimeoutS = 0.20;      ///< no perception frame at all after start -> MRM
    int perceptionBadToMrm = 5;         ///< consecutive bad perception frames -> MRM
    double leadDecelFilter = 0.2;       ///< low-pass factor for the lead deceleration estimate
};

/// Reasons, as a bit field (also readable over UDS, DID 0x0103).
namespace reason {
constexpr std::uint8_t kOverride = 1U << 0U;
constexpr std::uint8_t kOddVisibility = 1U << 1U;
constexpr std::uint8_t kCamera = 1U << 2U;
constexpr std::uint8_t kLidar = 1U << 3U;
constexpr std::uint8_t kPerceptionLost = 1U << 4U;
}  // namespace reason

struct SupervisorOutput {
    bool mrmRequest = false;        ///< request a minimal risk maneuver (latched SAFE_STOP)
    bool overrideActive = false;    ///< independent collision check is braking harder than the AEB
    double minBrakePct = 0.0;       ///< brake level the supervisor demands (0 if not overriding)
    bool oddExit = false;
    bool sensorFault = false;
    std::uint8_t reasons = 0;       ///< reason:: bits, sticky
    std::uint8_t perceptionFlags = 0;  ///< fault::kPerc* bits, sticky
    double ttcS = 999.0;            ///< supervisor's own TTC estimate
};

/// The "checker" in a Doer/Checker architecture. It does not trust the AEB function (the "doer"):
///   1. Independent collision check: computes its own required deceleration from perception data
///      and overrides the AEB if the AEB brakes too little.
///   2. ODD monitor: low visibility -> outside the operational design domain -> MRM.
///   3. Sensor health: camera / LiDAR failure -> MRM.
///   4. Perception channel health: E2E errors or timeout -> the checker is blind -> MRM.
class Supervisor {
public:
    explicit Supervisor(const SupervisorConfig& cfg = {});

    void onPerception(E2EStatus status, const Perception& p, double nowS);
    void onVehicleState(const VehicleState& v, double nowS);

    /// commandedBrakePct: what the safety state machine is about to send.
    SupervisorOutput cycle(double nowS, double commandedBrakePct);

private:
    static bool isTrusted(E2EStatus s);

    SupervisorConfig cfg_;
    bool started_ = false;
    double startTimeS_ = 0.0;

    bool hasPerception_ = false;
    double lastPerceptionTimeS_ = 0.0;
    Perception last_{};
    int consecutiveBad_ = 0;

    double egoSpeedMps_ = 0.0;
    bool hasLeadSpeed_ = false;
    double lastLeadSpeedMps_ = 0.0;
    double lastLeadTimeS_ = 0.0;
    double leadDecelMps2_ = 0.0;  ///< filtered, positive = lead is braking

    double lowVisibilitySinceS_ = -1.0;
    double cameraBadSinceS_ = -1.0;
    double lidarBadSinceS_ = -1.0;

    bool overrideLatched_ = false;
    bool mrm_ = false;
    std::uint8_t reasons_ = 0;
    std::uint8_t percFlags_ = 0;
};

}  // namespace sup
