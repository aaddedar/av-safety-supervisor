#include "sup/safety_ecu.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace sup {

namespace {
constexpr char kVin[] = "AVSUP000000000001";  // 17 characters
constexpr char kSwVersion[] = "1.0.0";

bool trusted(E2EStatus s) {
    return s == E2EStatus::Ok || s == E2EStatus::OkSomeLost || s == E2EStatus::Initial;
}
void putU16(Bytes& out, long v) {
    const auto u = static_cast<std::uint16_t>(std::clamp(v, 0L, 65535L));
    out.push_back(static_cast<std::uint8_t>(u >> 8U));
    out.push_back(static_cast<std::uint8_t>(u));
}
}  // namespace

SafetyEcu::SafetyEcu(const EcuConfig& cfg)
    : cfg_(cfg),
      aebCheck_(kAebRequestDataId, cfg.maxDeltaCounter),
      percCheck_(kPerceptionDataId, cfg.maxDeltaCounter),
      sm_(cfg.safety),
      supervisor_(cfg.supervisor),
      uds_(dem_, UdsHooks{
                     [this](std::uint16_t did, Bytes& out) { return readDid(did, out); },
                     [this]() { return vehicle_.speedMps < 0.1; },
                     [this]() { resetRuntime(); },
                 }) {}

void SafetyEcu::resetRuntime() {
    // Restart all runtime monitors (leaves SAFE_STOP). The fault memory survives the reset.
    aebCheck_ = E2EChecker(kAebRequestDataId, cfg_.maxDeltaCounter);
    percCheck_ = E2EChecker(kPerceptionDataId, cfg_.maxDeltaCounter);
    sm_ = SafetyStateMachine(cfg_.safety);
    supervisor_ = Supervisor(cfg_.supervisor);
    aebSeen_ = percSeen_ = false;
    startS_ = -1.0;
    supervisorReasons_ = 0;
    supervisorTtcS_ = 999.0;
    dem_.startOperationCycle();
}

void SafetyEcu::onFrame(std::uint32_t id, const std::uint8_t* data, std::size_t len, double nowS) {
    if (startS_ < 0.0) startS_ = nowS;
    Payload p{};
    std::memcpy(p.data(), data, std::min<std::size_t>(len, p.size()));

    if (id == kAebRequestId) {
        const E2EStatus st = aebCheck_.check(data, len);
        sm_.onRequest(st, decodeAebRequest(p).brakePct, nowS);
        if (trusted(st)) {
            aebSeen_ = true;
            lastAebValidS_ = nowS;
            dem_.reportPassed(DemEvent::AebCrc);
            dem_.reportPassed(DemEvent::AebSequence);
        } else if (st == E2EStatus::CrcError) {
            dem_.reportFailed(DemEvent::AebCrc, nowS, vehicle_.speedMps, static_cast<std::uint8_t>(sm_.state()));
        } else {
            dem_.reportFailed(DemEvent::AebSequence, nowS, vehicle_.speedMps,
                              static_cast<std::uint8_t>(sm_.state()));
        }
    } else if (id == kPerceptionId) {
        const E2EStatus st = percCheck_.check(data, len);
        const Perception per = decodePerception(p);
        supervisor_.onPerception(st, per, nowS);
        if (trusted(st)) {
            perception_ = per;
            percSeen_ = true;
            lastPercValidS_ = nowS;
            dem_.reportPassed(DemEvent::PerceptionCrc);
            dem_.reportPassed(DemEvent::PerceptionSequence);
        } else {
            dem_.reportFailed(st == E2EStatus::CrcError ? DemEvent::PerceptionCrc : DemEvent::PerceptionSequence,
                              nowS, vehicle_.speedMps, static_cast<std::uint8_t>(sm_.state()));
        }
    } else if (id == kVehicleStateId) {
        // VehicleState is protected by the sender, but only used for plausibility and snapshots here.
        vehicle_ = decodeVehicleState(p);
        supervisor_.onVehicleState(vehicle_, nowS);
    }
}

Payload SafetyEcu::cycle(double nowS) {
    if (startS_ < 0.0) startS_ = nowS;

    // 1. Doer path: what the AEB asked for, filtered by the communication state machine.
    ActuationOutput sm = sm_.cycle(nowS);

    // 2. Checker path: independent supervisor.
    const SupervisorOutput sup = supervisor_.cycle(nowS, sm.brakeCmdPct);
    if (sup.mrmRequest && sm.state != SafetyState::SafeStop) {
        sm_.forceSafeStop();
        sm = sm_.cycle(nowS);
    }
    supervisorReasons_ = sup.reasons;
    supervisorTtcS_ = sup.ttcS;

    // 3. Arbitration: the higher brake demand always wins (braking is the safe direction here).
    ActuationFrame out;
    out.state = static_cast<std::uint8_t>(sm.state);
    out.brakeCmdPct = std::max(sm.brakeCmdPct, sup.minBrakePct);
    out.faultFlags = static_cast<std::uint8_t>(sm.faultFlags | sup.perceptionFlags);
    out.supervisorOverride = sup.overrideActive;
    out.oddExit = sup.oddExit;
    out.sensorFault = sup.sensorFault;
    lastOut_ = out;

    reportDiagnostics(nowS, sup);

    const Payload frame = encodeBrakeActuation(out, txCounter_);
    txCounter_ = (txCounter_ >= kCounterMax) ? 0 : static_cast<std::uint8_t>(txCounter_ + 1);
    return frame;
}

void SafetyEcu::reportDiagnostics(double nowS, const SupervisorOutput& sup) {
    const auto st = static_cast<std::uint8_t>(sm_.state());
    const double speed = vehicle_.speedMps;
    auto report = [&](DemEvent e, bool failed) {
        if (failed) {
            dem_.reportFailed(e, nowS, speed, st);
        } else {
            dem_.reportPassed(e);
        }
    };
    const double aebAge = aebSeen_ ? nowS - lastAebValidS_ : nowS - startS_;
    const double percAge = percSeen_ ? nowS - lastPercValidS_ : nowS - startS_;
    // Same limits as the safety logic: the startup grace period applies until the first valid frame.
    const double aebLimit = aebSeen_ ? cfg_.safety.safeStopTimeoutS : cfg_.safety.startupTimeoutS;
    const double percLimit = percSeen_ ? cfg_.supervisor.perceptionTimeoutS : cfg_.supervisor.startupTimeoutS;
    report(DemEvent::AebTimeout, aebAge > aebLimit);
    report(DemEvent::PerceptionTimeout, percAge > percLimit);
    if (percSeen_) {
        report(DemEvent::OddVisibility, perception_.visibilityM < cfg_.supervisor.minVisibilityM);
        report(DemEvent::CameraFault, !perception_.cameraOk);
        report(DemEvent::LidarFault, !perception_.lidarOk);
    }
    report(DemEvent::SupervisorOverride, sup.overrideActive);
}

bool SafetyEcu::readDid(std::uint16_t did, Bytes& out) const {
    switch (did) {
        case 0xF190: out.insert(out.end(), kVin, kVin + std::strlen(kVin)); return true;
        case 0xF195: out.insert(out.end(), kSwVersion, kSwVersion + std::strlen(kSwVersion)); return true;
        case 0x0100: out.push_back(lastOut_.state); return true;
        case 0x0101: out.push_back(lastOut_.faultFlags); return true;
        case 0x0102: out.push_back(static_cast<std::uint8_t>(std::lround(lastOut_.brakeCmdPct * 2.0))); return true;
        case 0x0103: out.push_back(supervisorReasons_); return true;
        case 0x0104: putU16(out, std::lround(std::min(supervisorTtcS_, 655.0) * 100.0)); return true;
        case 0x0200: putU16(out, std::lround(vehicle_.speedMps * 100.0)); return true;
        default: return false;
    }
}

}  // namespace sup
