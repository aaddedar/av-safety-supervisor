// UdsServer: services, negative responses, session handling.
#include <gtest/gtest.h>

#include "sup/uds.hpp"

using namespace sup;

namespace {
struct Fixture {
    Dem dem;
    bool standstill = true;
    int resets = 0;
    UdsServer uds{dem, UdsHooks{
                           [](std::uint16_t did, Bytes& out) {
                               if (did != 0x0100) return false;
                               out.push_back(0x03);
                               return true;
                           },
                           [this] { return standstill; },
                           [this] { ++resets; },
                       }};
};
}  // namespace

TEST(Uds, UnknownServiceIsRejected) {
    Fixture f;
    EXPECT_EQ(f.uds.handle({0x31, 0x01}), (Bytes{0x7F, 0x31, 0x11}));
}

TEST(Uds, SessionControl) {
    Fixture f;
    EXPECT_EQ(f.uds.handle({0x10, 0x03}), (Bytes{0x50, 0x03, 0x00, 0x32, 0x01, 0xF4}));
    EXPECT_EQ(f.uds.session(), 0x03);
    EXPECT_EQ(f.uds.handle({0x10, 0x02}), (Bytes{0x7F, 0x10, 0x12}));
    EXPECT_EQ(f.uds.handle({0x10}), (Bytes{0x7F, 0x10, 0x13}));
}

TEST(Uds, TesterPresentAndSuppressBit) {
    Fixture f;
    EXPECT_EQ(f.uds.handle({0x3E, 0x00}), (Bytes{0x7E, 0x00}));
    EXPECT_TRUE(f.uds.handle({0x3E, 0x80}).empty());
}

TEST(Uds, ReadDid) {
    Fixture f;
    EXPECT_EQ(f.uds.handle({0x22, 0x01, 0x00}), (Bytes{0x62, 0x01, 0x00, 0x03}));
    EXPECT_EQ(f.uds.handle({0x22, 0x12, 0x34}), (Bytes{0x7F, 0x22, 0x31}));
    EXPECT_EQ(f.uds.handle({0x22, 0x01}), (Bytes{0x7F, 0x22, 0x13}));
}

TEST(Uds, ReadDtcByStatusMask) {
    Fixture f;
    for (int i = 0; i < 3; ++i) f.dem.reportFailed(DemEvent::AebTimeout, 1.0, 20.0, 3);
    const Bytes r = f.uds.handle({0x19, 0x02, 0x08});  // confirmed DTCs
    ASSERT_EQ(r.size(), 3U + 4U);
    EXPECT_EQ(r[0], 0x59);
    EXPECT_EQ(r[2], dtcstatus::kAvailabilityMask);
    EXPECT_EQ((Bytes{r[3], r[4], r[5]}), (Bytes{0xD1, 0x01, 0x02}));
    EXPECT_TRUE(r[6] & dtcstatus::kConfirmed);
}

TEST(Uds, CountDtcByStatusMask) {
    Fixture f;
    for (int i = 0; i < 3; ++i) f.dem.reportFailed(DemEvent::AebCrc, 1.0, 20.0, 1);
    EXPECT_EQ(f.uds.handle({0x19, 0x01, 0x08}), (Bytes{0x59, 0x01, 0x7F, 0x01, 0x00, 0x01}));
}

TEST(Uds, SnapshotRecord) {
    Fixture f;
    for (int i = 0; i < 3; ++i) f.dem.reportFailed(DemEvent::AebTimeout, 2.5, 18.0, 3);
    const Bytes r = f.uds.handle({0x19, 0x04, 0xD1, 0x01, 0x02, 0x01});
    ASSERT_GE(r.size(), 8U);
    EXPECT_EQ(r[6], 0x01);  // record number
    EXPECT_EQ(r[7], 0x03);  // 3 DIDs
    EXPECT_EQ((Bytes{r[8], r[9], r[10], r[11]}), (Bytes{0x02, 0x00, 0x07, 0x08}));  // 18.00 m/s = 1800
    EXPECT_EQ(f.uds.handle({0x19, 0x04, 0x12, 0x34, 0x56, 0x01}), (Bytes{0x7F, 0x19, 0x31}));
}

TEST(Uds, ClearDtc) {
    Fixture f;
    for (int i = 0; i < 3; ++i) f.dem.reportFailed(DemEvent::AebCrc, 1.0, 20.0, 1);
    EXPECT_EQ(f.uds.handle({0x14, 0xFF, 0xFF, 0xFF}), (Bytes{0x54}));
    EXPECT_FALSE(f.dem.entry(DemEvent::AebCrc).status & dtcstatus::kConfirmed);
    EXPECT_EQ(f.uds.handle({0x14, 0x00, 0x00, 0x01}), (Bytes{0x7F, 0x14, 0x31}));
}

TEST(Uds, ResetNeedsExtendedSessionAndStandstill) {
    Fixture f;
    EXPECT_EQ(f.uds.handle({0x11, 0x01}), (Bytes{0x7F, 0x11, 0x7F}));  // default session
    f.uds.handle({0x10, 0x03});
    f.standstill = false;
    EXPECT_EQ(f.uds.handle({0x11, 0x01}), (Bytes{0x7F, 0x11, 0x22}));  // vehicle moving
    f.standstill = true;
    EXPECT_EQ(f.uds.handle({0x11, 0x01}), (Bytes{0x51, 0x01}));
    EXPECT_EQ(f.resets, 1);
    EXPECT_EQ(f.uds.session(), 0x01);
}
