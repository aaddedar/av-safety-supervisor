#include <gtest/gtest.h>

#include <cstring>

#include "sup/crc8.hpp"

using namespace sup;

TEST(Crc8, StandardCheckValue) {
    const char* s = "123456789";
    EXPECT_EQ(crc8SaeJ1850(reinterpret_cast<const std::uint8_t*>(s), std::strlen(s)), 0x4B);
}

// Same frame as produced by sim/e2e.py: AEB request, brake 50 %, active, TTC 1.5 s, counter 3.
// If this fails, Python and C++ disagree about the E2E CRC.
TEST(Crc8, MatchesPythonSender) {
    const std::uint8_t frame[8] = {0xAC, 0x13, 0x64, 0x96, 0x00, 0x00, 0x00, 0x00};
    EXPECT_EQ(computeE2eCrc(frame, 0x0100), 0xAC);
}

TEST(Crc8, DataIdChangesCrc) {
    const std::uint8_t frame[8] = {0x00, 0x13, 0x64, 0x96, 0x00, 0x00, 0x00, 0x00};
    EXPECT_NE(computeE2eCrc(frame, 0x0100), computeE2eCrc(frame, 0x0200));
}
