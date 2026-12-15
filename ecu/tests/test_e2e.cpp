// E2EChecker: receiver-side E2E check (CRC, alive counter, wrap-around, loss detection).
#include <gtest/gtest.h>

#include <array>

#include "sup/crc8.hpp"
#include "sup/e2e.hpp"

using namespace sup;

namespace {
constexpr std::uint16_t kId = 0x0100;

std::array<std::uint8_t, 8> frame(std::uint8_t counter, std::uint8_t brakeRaw = 0x64) {
    std::array<std::uint8_t, 8> p{0, static_cast<std::uint8_t>(0x10 | counter), brakeRaw, 0x96, 0, 0, 0, 0};
    p[0] = computeE2eCrc(p.data(), kId);
    return p;
}
}  // namespace

TEST(E2E, FirstFrameIsInitial) {
    E2EChecker c(kId, 3);
    EXPECT_EQ(c.check(frame(0).data(), 8), E2EStatus::Initial);
}

TEST(E2E, ConsecutiveCountersAreOk) {
    E2EChecker c(kId, 3);
    c.check(frame(0).data(), 8);
    EXPECT_EQ(c.check(frame(1).data(), 8), E2EStatus::Ok);
    EXPECT_EQ(c.check(frame(2).data(), 8), E2EStatus::Ok);
}

TEST(E2E, CounterWrapsFrom14To0) {
    E2EChecker c(kId, 3);
    c.check(frame(14).data(), 8);
    EXPECT_EQ(c.check(frame(0).data(), 8), E2EStatus::Ok);
}

TEST(E2E, CorruptedByteIsCrcError) {
    E2EChecker c(kId, 3);
    c.check(frame(0).data(), 8);
    auto f = frame(1);
    f[2] ^= 0x40;  // same corruption as the fault injector
    EXPECT_EQ(c.check(f.data(), 8), E2EStatus::CrcError);
}

TEST(E2E, WrongDataIdIsCrcError) {
    E2EChecker c(0x0200, 3);  // expects a different message
    EXPECT_EQ(c.check(frame(0).data(), 8), E2EStatus::CrcError);
}

TEST(E2E, SameCounterIsRepeated) {
    E2EChecker c(kId, 3);
    c.check(frame(5).data(), 8);
    EXPECT_EQ(c.check(frame(5).data(), 8), E2EStatus::Repeated);
}

TEST(E2E, SmallGapIsOkSomeLost) {
    E2EChecker c(kId, 3);
    c.check(frame(0).data(), 8);
    EXPECT_EQ(c.check(frame(3).data(), 8), E2EStatus::OkSomeLost);
}

TEST(E2E, LargeGapIsWrongSequence) {
    E2EChecker c(kId, 3);
    c.check(frame(0).data(), 8);
    EXPECT_EQ(c.check(frame(7).data(), 8), E2EStatus::WrongSequence);
}

TEST(E2E, CrcErrorDoesNotMoveCounterReference) {
    E2EChecker c(kId, 3);
    c.check(frame(4).data(), 8);
    auto bad = frame(5);
    bad[2] ^= 0x01;
    EXPECT_EQ(c.check(bad.data(), 8), E2EStatus::CrcError);
    EXPECT_EQ(c.check(frame(5).data(), 8), E2EStatus::Ok);  // reference is still 4
}

TEST(E2E, ShortPayloadIsRejected) {
    E2EChecker c(kId, 3);
    EXPECT_EQ(c.check(frame(0).data(), 4), E2EStatus::CrcError);
}
