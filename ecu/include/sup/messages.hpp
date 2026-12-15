#pragma once
#include <array>
#include <cstdint>

namespace sup {

// CAN IDs and E2E Data IDs, must match can/aeb.dbc and sim/e2e.py.
constexpr std::uint32_t kAebRequestId = 0x100;
constexpr std::uint32_t kVehicleStateId = 0x200;
constexpr std::uint32_t kPerceptionId = 0x210;
constexpr std::uint32_t kBrakeActuationId = 0x300;
constexpr std::uint32_t kUdsRequestId = 0x7E0;
constexpr std::uint32_t kUdsResponseId = 0x7E8;

constexpr std::uint16_t kAebRequestDataId = 0x0100;
constexpr std::uint16_t kVehicleStateDataId = 0x0200;
constexpr std::uint16_t kPerceptionDataId = 0x0210;
constexpr std::uint16_t kBrakeActuationDataId = 0x0300;
constexpr std::uint8_t kCounterMax = 14;

using Payload = std::array<std::uint8_t, 8>;

struct AebRequest {
    bool active = false;
    double brakePct = 0.0;
    double ttcS = 0.0;
    std::uint8_t counter = 0;
};

struct VehicleState {
    double speedMps = 0.0;
    double accelMps2 = 0.0;
};

struct Perception {
    bool leadValid = false;
    bool cameraOk = true;
    bool lidarOk = true;
    double leadDistanceM = 0.0;
    double relSpeedMps = 0.0;  ///< closing speed, positive = approaching
    double visibilityM = 0.0;
};

/// Everything the ECU sends in Brake_Actuation.
struct ActuationFrame {
    std::uint8_t state = 0;  ///< SafetyState value
    double brakeCmdPct = 0.0;
    std::uint8_t faultFlags = 0;
    bool supervisorOverride = false;
    bool oddExit = false;
    bool sensorFault = false;
};

AebRequest decodeAebRequest(const Payload& p);
VehicleState decodeVehicleState(const Payload& p);
Perception decodePerception(const Payload& p);

/// Builds a protected Brake_Actuation payload (writes counter and CRC).
Payload encodeBrakeActuation(const ActuationFrame& f, std::uint8_t counter);

}  // namespace sup
