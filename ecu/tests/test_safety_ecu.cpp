// SafetyEcu: the whole ECU, frames in -> actuation out, plus diagnostics over UDS.
#include <gtest/gtest.h>

#include <array>

#include "sup/crc8.hpp"
#include "sup/safety_ecu.hpp"

using namespace sup;

namespace {
Payload protect(Payload p, std::uint16_t dataId, std::uint8_t counter) {
    p[1] = static_cast<std::uint8_t>((p[1] & 0xF0U) | counter);
    p[0] = computeE2eCrc(p.data(), dataId);
    return p;
}
Payload aeb(double brakePct, std::uint8_t c) {
    Payload p{};
    p[2] = static_cast<std::uint8_t>(brakePct * 2);
    return protect(p, kAebRequestDataId, c);
}
Payload perception(std::uint8_t c, double visibility = 200.0, bool camera = true) {
    Payload p{};
    p[1] = static_cast<std::uint8_t>((camera ? 0x20 : 0x00) | 0x40);  // no lead, lidar ok
    p[6] = static_cast<std::uint8_t>(visibility / 2);
    return protect(p, kPerceptionDataId, c);
}
Payload vehicle(double speed, std::uint8_t c) {
    Payload p{};
    const auto raw = static_cast<std::uint16_t>(speed * 100);
    p[2] = static_cast<std::uint8_t>(raw & 0xFF);
    p[3] = static_cast<std::uint8_t>(raw >> 8);
    return protect(p, kVehicleStateDataId, c);
}

struct Sim {
    SafetyEcu ecu;
    std::uint8_t c = 0;
    double t = 0.0;
    double speed = 20.0;
    // One 10 ms cycle with all inputs healthy unless told otherwise.
    void step(bool sendAeb = true, double brake = 0.0, bool sendPerc = true, double vis = 200.0, bool cam = true) {
        if (sendAeb) ecu.onFrame(kAebRequestId, aeb(brake, c).data(), 8, t);
        if (sendPerc) ecu.onFrame(kPerceptionId, perception(c, vis, cam).data(), 8, t);
        ecu.onFrame(kVehicleStateId, vehicle(speed, c).data(), 8, t);
        ecu.cycle(t + 0.005);
        c = (c >= 14) ? 0 : static_cast<std::uint8_t>(c + 1);
        t += 0.01;
    }
};
}  // namespace

TEST(SafetyEcu, HealthyInputsGiveNormal) {
    Sim s;
    for (int i = 0; i < 50; ++i) s.step(true, 30.0);
    EXPECT_EQ(s.ecu.state(), SafetyState::Normal);
    EXPECT_DOUBLE_EQ(s.ecu.lastOutput().brakeCmdPct, 30.0);
}

TEST(SafetyEcu, AebSilenceGivesSafeStopAndDtc) {
    Sim s;
    for (int i = 0; i < 50; ++i) s.step();
    for (int i = 0; i < 20; ++i) s.step(/*sendAeb=*/false);
    EXPECT_EQ(s.ecu.state(), SafetyState::SafeStop);
    EXPECT_GE(s.ecu.lastOutput().brakeCmdPct, 50.0);
    EXPECT_TRUE(s.ecu.dem().entry(DemEvent::AebTimeout).status & dtcstatus::kConfirmed);
}

TEST(SafetyEcu, FogTriggersMrmWithOddFlag) {
    Sim s;
    for (int i = 0; i < 50; ++i) s.step();
    for (int i = 0; i < 20; ++i) s.step(true, 0.0, true, /*vis=*/30.0);
    EXPECT_EQ(s.ecu.state(), SafetyState::SafeStop);
    EXPECT_TRUE(s.ecu.lastOutput().oddExit);
    EXPECT_TRUE(s.ecu.dem().entry(DemEvent::OddVisibility).status & dtcstatus::kConfirmed);
}

TEST(SafetyEcu, UdsReadsStateAndDtcs) {
    Sim s;
    for (int i = 0; i < 50; ++i) s.step();
    for (int i = 0; i < 20; ++i) s.step(false);
    EXPECT_EQ(s.ecu.handleUds({0x22, 0x01, 0x00}), (Bytes{0x62, 0x01, 0x00, 0x03}));  // SAFE_STOP
    const Bytes vin = s.ecu.handleUds({0x22, 0xF1, 0x90});
    EXPECT_EQ(vin.size(), 3U + 17U);
    const Bytes dtcs = s.ecu.handleUds({0x19, 0x02, 0x08});
    EXPECT_GE(dtcs.size(), 7U);
}

TEST(SafetyEcu, ResetLeavesSafeStopOnlyAtStandstill) {
    Sim s;
    for (int i = 0; i < 50; ++i) s.step();
    for (int i = 0; i < 20; ++i) s.step(false);
    s.ecu.handleUds({0x10, 0x03});
    EXPECT_EQ(s.ecu.handleUds({0x11, 0x01}), (Bytes{0x7F, 0x11, 0x22}));  // still moving
    s.speed = 0.0;
    s.step(false);
    EXPECT_EQ(s.ecu.handleUds({0x11, 0x01}), (Bytes{0x51, 0x01}));
    for (int i = 0; i < 20; ++i) s.step();
    EXPECT_EQ(s.ecu.state(), SafetyState::Normal);
    // Fault memory survives the reset
    EXPECT_TRUE(s.ecu.dem().entry(DemEvent::AebTimeout).status & dtcstatus::kConfirmed);
}
