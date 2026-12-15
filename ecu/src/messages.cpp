#include "sup/messages.hpp"

#include <algorithm>
#include <cmath>

#include "sup/crc8.hpp"

namespace sup {

namespace {
std::uint16_t u16le(const Payload& p, std::size_t i) {
    return static_cast<std::uint16_t>(p[i] | (p[i + 1] << 8U));
}
}  // namespace

AebRequest decodeAebRequest(const Payload& p) {
    AebRequest r;
    r.counter = p[1] & 0x0FU;
    r.active = (p[1] & 0x10U) != 0;
    r.brakePct = p[2] * 0.5;
    r.ttcS = u16le(p, 3) * 0.01;
    return r;
}

VehicleState decodeVehicleState(const Payload& p) {
    VehicleState v;
    v.speedMps = u16le(p, 2) * 0.01;
    v.accelMps2 = static_cast<std::int16_t>(u16le(p, 4)) * 0.01;
    return v;
}

Perception decodePerception(const Payload& p) {
    Perception x;
    x.leadValid = (p[1] & 0x10U) != 0;
    x.cameraOk = (p[1] & 0x20U) != 0;
    x.lidarOk = (p[1] & 0x40U) != 0;
    x.leadDistanceM = u16le(p, 2) * 0.01;
    x.relSpeedMps = static_cast<std::int16_t>(u16le(p, 4)) * 0.01;
    x.visibilityM = p[6] * 2.0;
    return x;
}

Payload encodeBrakeActuation(const ActuationFrame& f, std::uint8_t counter) {
    Payload p{};
    p[1] = static_cast<std::uint8_t>((counter & 0x0FU) | ((f.state & 0x07U) << 4U));
    const double pct = std::clamp(f.brakeCmdPct, 0.0, 100.0);
    p[2] = static_cast<std::uint8_t>(std::lround(pct * 2.0));
    p[3] = f.faultFlags;
    p[4] = static_cast<std::uint8_t>((f.supervisorOverride ? 0x01U : 0U) | (f.oddExit ? 0x02U : 0U) |
                                     (f.sensorFault ? 0x04U : 0U));
    p[0] = computeE2eCrc(p.data(), kBrakeActuationDataId);
    return p;
}

}  // namespace sup
