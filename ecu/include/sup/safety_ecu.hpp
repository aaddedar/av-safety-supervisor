#pragma once
#include <cstddef>
#include <cstdint>

#include "sup/dem.hpp"
#include "sup/e2e.hpp"
#include "sup/messages.hpp"
#include "sup/safety_state.hpp"
#include "sup/supervisor.hpp"
#include "sup/uds.hpp"

namespace sup {

struct EcuConfig {
    SafetyConfig safety{};
    SupervisorConfig supervisor{};
    std::uint8_t maxDeltaCounter = 3;  ///< E2E: accepted counter jump (2 lost frames at 10 ms)
};

/// The whole safety ECU, independent of any operating system or bus driver.
/// main.cpp (Linux, SocketCAN) and c_api.cpp (simulation) are thin wrappers around this class,
/// so the same logic can later be moved to a microcontroller.
///
///   AEB_BrakeRequest ─► E2E ─► SafetyStateMachine ─┐
///   PerceptionStatus ─► E2E ─► Supervisor ─────────┼─► max(brake) ─► Brake_Actuation
///   VehicleState ─────────────────────────────────┘
///   all monitors ─► DEM (fault memory) ◄─► UDS server
class SafetyEcu {
public:
    explicit SafetyEcu(const EcuConfig& cfg = {});
    SafetyEcu(const SafetyEcu&) = delete;  // UDS hooks capture `this`
    SafetyEcu& operator=(const SafetyEcu&) = delete;

    /// Feed one received CAN frame.
    void onFrame(std::uint32_t id, const std::uint8_t* data, std::size_t len, double nowS);

    /// Run one 10 ms cycle. Returns the protected Brake_Actuation payload to send.
    Payload cycle(double nowS);

    /// Handle one UDS request (already reassembled by the transport layer).
    Bytes handleUds(const Bytes& request) { return uds_.handle(request); }

    const ActuationFrame& lastOutput() const { return lastOut_; }
    const Dem& dem() const { return dem_; }
    SafetyState state() const { return sm_.state(); }

private:
    void resetRuntime();
    bool readDid(std::uint16_t did, Bytes& out) const;
    void reportDiagnostics(double nowS, const SupervisorOutput& sup);

    EcuConfig cfg_;
    E2EChecker aebCheck_;
    E2EChecker percCheck_;
    SafetyStateMachine sm_;
    Supervisor supervisor_;
    Dem dem_;
    UdsServer uds_;

    VehicleState vehicle_{};
    Perception perception_{};
    bool aebSeen_ = false, percSeen_ = false;
    double lastAebValidS_ = 0.0, lastPercValidS_ = 0.0;
    double startS_ = -1.0;
    double supervisorTtcS_ = 999.0;
    std::uint8_t supervisorReasons_ = 0;
    std::uint8_t txCounter_ = 0;
    ActuationFrame lastOut_{};
};

}  // namespace sup
