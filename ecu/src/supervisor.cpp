#include "sup/supervisor.hpp"

#include <algorithm>

#include "sup/safety_state.hpp"

namespace sup {

Supervisor::Supervisor(const SupervisorConfig& cfg) : cfg_(cfg) {}

bool Supervisor::isTrusted(E2EStatus s) {
    return s == E2EStatus::Ok || s == E2EStatus::OkSomeLost || s == E2EStatus::Initial;
}

void Supervisor::onVehicleState(const VehicleState& v, double /*nowS*/) { egoSpeedMps_ = v.speedMps; }

void Supervisor::onPerception(E2EStatus status, const Perception& p, double nowS) {
    if (!started_) {
        started_ = true;
        startTimeS_ = nowS;
    }
    if (!isTrusted(status)) {
        ++consecutiveBad_;
        percFlags_ |= (status == E2EStatus::CrcError) ? fault::kPercCrc : fault::kPercSequence;
        return;
    }
    consecutiveBad_ = 0;
    hasPerception_ = true;
    lastPerceptionTimeS_ = nowS;
    last_ = p;

    // Lead deceleration estimate: lead speed = ego speed - closing speed.
    if (p.leadValid) {
        const double leadSpeed = egoSpeedMps_ - p.relSpeedMps;
        const double dt = nowS - lastLeadTimeS_;
        if (hasLeadSpeed_ && dt > 1e-3) {
            const double decel = std::max(0.0, (lastLeadSpeedMps_ - leadSpeed) / dt);
            leadDecelMps2_ += cfg_.leadDecelFilter * (decel - leadDecelMps2_);
        }
        hasLeadSpeed_ = true;
        lastLeadSpeedMps_ = leadSpeed;
        lastLeadTimeS_ = nowS;
    } else {
        hasLeadSpeed_ = false;
        leadDecelMps2_ = 0.0;
    }
}

SupervisorOutput Supervisor::cycle(double nowS, double commandedBrakePct) {
    if (!started_) {
        started_ = true;
        startTimeS_ = nowS;
    }
    SupervisorOutput out;

    // ---- 1. Perception channel health: without trusted perception the checker is blind ----
    const double sinceValid = hasPerception_ ? nowS - lastPerceptionTimeS_ : nowS - startTimeS_;
    const double timeout = hasPerception_ ? cfg_.perceptionTimeoutS : cfg_.startupTimeoutS;
    if (sinceValid > timeout) percFlags_ |= fault::kPercTimeout;
    if (sinceValid > timeout || consecutiveBad_ >= cfg_.perceptionBadToMrm) {
        reasons_ |= reason::kPerceptionLost;
        mrm_ = true;
    }

    // ---- 2. ODD and sensor health (debounced) ----
    if (hasPerception_) {
        auto debounce = [&](bool bad, double& since) {
            if (!bad) {
                since = -1.0;
                return false;
            }
            if (since < 0.0) since = nowS;
            return nowS - since >= cfg_.oddDebounceS;
        };
        if (debounce(last_.visibilityM < cfg_.minVisibilityM, lowVisibilitySinceS_)) {
            reasons_ |= reason::kOddVisibility;
            mrm_ = true;
        }
        if (debounce(!last_.cameraOk, cameraBadSinceS_)) {
            reasons_ |= reason::kCamera;
            mrm_ = true;
        }
        if (debounce(!last_.lidarOk, lidarBadSinceS_)) {
            reasons_ |= reason::kLidar;
            mrm_ = true;
        }
    }

    // ---- 3. Independent collision check (only with fresh, trusted data) ----
    const bool fresh = hasPerception_ && sinceValid <= cfg_.perceptionTimeoutS;
    if (fresh && last_.leadValid && last_.relSpeedMps > 0.0) {
        const double closing = last_.relSpeedMps;
        const double usable = std::max(0.1, last_.leadDistanceM - cfg_.standstillMarginM);
        out.ttcS = last_.leadDistanceM / closing;
        // Ego must cancel the closing speed within the usable distance, while the lead keeps braking.
        const double requiredDecel = closing * closing / (2.0 * usable) + leadDecelMps2_;
        const double commandedDecel = commandedBrakePct / 100.0 * cfg_.maxDecelMps2;

        // Intervene only if the AEB is CLEARLY too weak: a staged AEB ramps up over time, and
        // overriding small differences would make the checker a second, competing controller.
        if (out.ttcS < cfg_.overrideTtcS && requiredDecel > commandedDecel + cfg_.overrideToleranceMps2) {
            overrideLatched_ = true;
        }
        if (overrideLatched_) {
            out.minBrakePct = std::min(100.0, requiredDecel / cfg_.maxDecelMps2 * 100.0 + cfg_.overrideMarginPct);
        }
    } else if (!last_.leadValid || last_.relSpeedMps <= 0.0 || egoSpeedMps_ <= 0.0) {
        overrideLatched_ = false;  // threat gone: closing speed zero, no lead, or ego stopped
    }
    if (overrideLatched_ && egoSpeedMps_ <= 0.0) overrideLatched_ = false;
    if (overrideLatched_) {
        out.overrideActive = out.minBrakePct > commandedBrakePct;
        if (out.overrideActive) reasons_ |= reason::kOverride;
    }

    out.mrmRequest = mrm_;
    out.oddExit = (reasons_ & reason::kOddVisibility) != 0;
    out.sensorFault = (reasons_ & (reason::kCamera | reason::kLidar | reason::kPerceptionLost)) != 0;
    out.reasons = reasons_;
    out.perceptionFlags = percFlags_;
    return out;
}

}  // namespace sup
