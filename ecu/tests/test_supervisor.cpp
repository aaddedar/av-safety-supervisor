// Supervisor: independent collision check, ODD monitor, sensor and perception-channel health.
#include <gtest/gtest.h>

#include "sup/supervisor.hpp"

using namespace sup;

namespace {
Perception clearRoad() {
    Perception p;
    p.leadValid = false;
    p.cameraOk = p.lidarOk = true;
    p.visibilityM = 200.0;
    return p;
}
Perception lead(double dist, double closing) {
    Perception p = clearRoad();
    p.leadValid = true;
    p.leadDistanceM = dist;
    p.relSpeedMps = closing;
    return p;
}
// Feeds the same perception every 10 ms and returns the last output.
SupervisorOutput feed(Supervisor& s, const Perception& p, double t0, double t1, double commanded = 0.0,
                      double egoSpeed = 20.0) {
    SupervisorOutput out;
    for (double t = t0; t < t1 - 1e-9; t += 0.01) {
        s.onVehicleState(VehicleState{egoSpeed, 0.0}, t);
        s.onPerception(t == t0 ? E2EStatus::Initial : E2EStatus::Ok, p, t);
        out = s.cycle(t + 0.005, commanded);
    }
    return out;
}
}  // namespace

TEST(Supervisor, QuietOnClearRoad) {
    Supervisor s;
    const auto out = feed(s, clearRoad(), 0.0, 1.0);
    EXPECT_FALSE(out.mrmRequest);
    EXPECT_FALSE(out.overrideActive);
    EXPECT_DOUBLE_EQ(out.minBrakePct, 0.0);
}

TEST(Supervisor, NoOverrideWhenThreatIsFarAway) {
    Supervisor s;
    const auto out = feed(s, lead(60.0, 5.0), 0.0, 0.5);  // TTC 12 s
    EXPECT_FALSE(out.overrideActive);
}

TEST(Supervisor, OverridesWhenAebBrakesTooLittle) {
    Supervisor s;
    // 10 m, closing 10 m/s -> TTC 1 s, needs about 6.25 m/s^2; AEB commands nothing.
    const auto out = feed(s, lead(10.0, 10.0), 0.0, 0.05, /*commanded=*/0.0);
    EXPECT_TRUE(out.overrideActive);
    EXPECT_GT(out.minBrakePct, 6.25 / 9.0 * 100.0);
    EXPECT_TRUE(out.reasons & reason::kOverride);
    EXPECT_FALSE(out.mrmRequest);  // override is not an MRM: the stack is still in its ODD
}

TEST(Supervisor, NoOverrideWhenAebAlreadyBrakesEnough) {
    Supervisor s;
    const auto out = feed(s, lead(10.0, 10.0), 0.0, 0.05, /*commanded=*/100.0);
    EXPECT_FALSE(out.overrideActive);
}

TEST(Supervisor, LowVisibilityIsAnOddExit) {
    Supervisor s;
    Perception fog = clearRoad();
    fog.visibilityM = 30.0;
    EXPECT_FALSE(feed(s, fog, 0.0, 0.05).mrmRequest);  // debounced
    const auto out = feed(s, fog, 0.05, 0.3);
    EXPECT_TRUE(out.mrmRequest);
    EXPECT_TRUE(out.oddExit);
}

TEST(Supervisor, CameraFailureRequestsMrm) {
    Supervisor s;
    Perception p = clearRoad();
    p.cameraOk = false;
    const auto out = feed(s, p, 0.0, 0.3);
    EXPECT_TRUE(out.mrmRequest);
    EXPECT_TRUE(out.sensorFault);
    EXPECT_TRUE(out.reasons & reason::kCamera);
}

TEST(Supervisor, PerceptionTimeoutRequestsMrm) {
    Supervisor s;
    feed(s, clearRoad(), 0.0, 0.5);
    const auto out = s.cycle(0.65, 0.0);  // last frame at 0.49 -> 160 ms ago
    EXPECT_TRUE(out.mrmRequest);
    EXPECT_TRUE(out.reasons & reason::kPerceptionLost);
}

TEST(Supervisor, FrozenPerceptionRequestsMrm) {
    Supervisor s;
    feed(s, clearRoad(), 0.0, 0.5);
    SupervisorOutput out;
    for (int i = 0; i < 5; ++i) {
        s.onPerception(E2EStatus::Repeated, clearRoad(), 0.5 + 0.01 * i);
        out = s.cycle(0.505 + 0.01 * i, 0.0);
    }
    EXPECT_TRUE(out.mrmRequest);
}
