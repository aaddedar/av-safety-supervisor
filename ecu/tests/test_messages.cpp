#include <gtest/gtest.h>

#include "sup/crc8.hpp"
#include "sup/messages.hpp"

using namespace sup;

TEST(Messages, DecodeAebRequestFromPython) {
    const Payload p = {0xAC, 0x13, 0x64, 0x96, 0x00, 0x00, 0x00, 0x00};
    const AebRequest r = decodeAebRequest(p);
    EXPECT_EQ(r.counter, 3);
    EXPECT_TRUE(r.active);
    EXPECT_DOUBLE_EQ(r.brakePct, 50.0);
    EXPECT_NEAR(r.ttcS, 1.5, 1e-9);
}

TEST(Messages, BrakeActuationLayoutAndCrc) {
    ActuationFrame out;
    out.state = 2;  // DEGRADED
    out.brakeCmdPct = 37.5;
    out.faultFlags = 0x08;
    out.supervisorOverride = true;
    out.sensorFault = true;
    const Payload p = encodeBrakeActuation(out, 9);
    EXPECT_EQ(p[1] & 0x0F, 9);                 // counter
    EXPECT_EQ((p[1] >> 4) & 0x07, 2);          // DEGRADED
    EXPECT_EQ(p[2], 75);                       // 37.5 % / 0.5
    EXPECT_EQ(p[3], 0x08);
    EXPECT_EQ(p[4], 0x05);                     // override + sensor fault
    EXPECT_EQ(p[0], computeE2eCrc(p.data(), kBrakeActuationDataId));
}

TEST(Messages, BrakeCommandIsClamped) {
    ActuationFrame f;
    f.brakeCmdPct = 150.0;
    EXPECT_EQ(encodeBrakeActuation(f, 0)[2], 200);
    f.brakeCmdPct = -5.0;
    EXPECT_EQ(encodeBrakeActuation(f, 0)[2], 0);
}

TEST(Messages, DecodePerception) {
    // lead valid, camera ok, lidar ok; 25.00 m; closing 5.00 m/s; visibility 100 m
    const Payload p = {0x00, 0x70, 0xC4, 0x09, 0xF4, 0x01, 50, 0x00};
    const Perception x = decodePerception(p);
    EXPECT_TRUE(x.leadValid && x.cameraOk && x.lidarOk);
    EXPECT_NEAR(x.leadDistanceM, 25.0, 1e-9);
    EXPECT_NEAR(x.relSpeedMps, 5.0, 1e-9);
    EXPECT_NEAR(x.visibilityM, 100.0, 1e-9);
}
