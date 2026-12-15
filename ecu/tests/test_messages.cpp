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
    const ActuationOutput out{SafetyState::Degraded, 37.5, fault::kTimeout};
    const Payload p = encodeBrakeActuation(out, 9);
    EXPECT_EQ(p[1] & 0x0F, 9);                 // counter
    EXPECT_EQ((p[1] >> 4) & 0x07, 2);          // DEGRADED
    EXPECT_EQ(p[2], 75);                       // 37.5 % / 0.5
    EXPECT_EQ(p[3], fault::kTimeout);
    EXPECT_EQ(p[0], computeE2eCrc(p.data(), kBrakeActuationDataId));
}

TEST(Messages, BrakeCommandIsClamped) {
    EXPECT_EQ(encodeBrakeActuation({SafetyState::Normal, 150.0, 0}, 0)[2], 200);
    EXPECT_EQ(encodeBrakeActuation({SafetyState::Normal, -5.0, 0}, 0)[2], 0);
}
