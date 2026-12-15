#pragma once
#include <array>
#include <cstdint>

#include "sup/safety_state.hpp"

namespace sup {

// CAN IDs and E2E Data IDs, must match can/aeb.dbc and sim/e2e.py.
constexpr std::uint32_t kAebRequestId = 0x100;
constexpr std::uint32_t kVehicleStateId = 0x200;
constexpr std::uint32_t kBrakeActuationId = 0x300;
constexpr std::uint16_t kAebRequestDataId = 0x0100;
constexpr std::uint16_t kVehicleStateDataId = 0x0200;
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

AebRequest decodeAebRequest(const Payload& p);
VehicleState decodeVehicleState(const Payload& p);

/// Builds a protected Brake_Actuation payload (writes counter and CRC).
Payload encodeBrakeActuation(const ActuationOutput& out, std::uint8_t counter);

}  // namespace sup
