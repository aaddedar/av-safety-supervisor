// Dem: debouncing, ISO 14229 status bits, occurrence counter, snapshot.
#include <gtest/gtest.h>

#include "sup/dem.hpp"

using namespace sup;
namespace ds = sup::dtcstatus;

TEST(Dem, InitialStatusIsNotCompleted) {
    Dem d;
    EXPECT_EQ(d.entry(DemEvent::AebTimeout).status, ds::kTestNotCompletedSinceClear | ds::kTestNotCompletedThisOpCycle);
}

TEST(Dem, FailureIsDebounced) {
    Dem d;
    d.reportFailed(DemEvent::AebCrc, 1.0, 20.0, 1);
    d.reportFailed(DemEvent::AebCrc, 1.01, 20.0, 1);
    EXPECT_FALSE(d.entry(DemEvent::AebCrc).status & ds::kTestFailed);
    d.reportFailed(DemEvent::AebCrc, 1.02, 20.0, 2);
    const auto& e = d.entry(DemEvent::AebCrc);
    EXPECT_TRUE(e.status & ds::kTestFailed);
    EXPECT_TRUE(e.status & ds::kConfirmed);
    EXPECT_TRUE(e.status & ds::kPending);
    EXPECT_FALSE(e.status & ds::kTestNotCompletedSinceClear);
    EXPECT_EQ(e.occurrences, 1);
}

TEST(Dem, SnapshotIsTakenAtFirstQualifiedFailure) {
    Dem d;
    for (int i = 0; i < 3; ++i) d.reportFailed(DemEvent::AebTimeout, 2.5, 18.0, 3);
    for (int i = 0; i < 3; ++i) d.reportFailed(DemEvent::AebTimeout, 9.0, 0.0, 3);
    const auto& s = d.entry(DemEvent::AebTimeout).snapshot;
    EXPECT_TRUE(s.valid);
    EXPECT_DOUBLE_EQ(s.vehicleSpeedMps, 18.0);
    EXPECT_DOUBLE_EQ(s.timeS, 2.5);
}

TEST(Dem, PassClearsTestFailedButKeepsHistory) {
    Dem d;
    for (int i = 0; i < 3; ++i) d.reportFailed(DemEvent::CameraFault, 1.0, 10.0, 1);
    for (int i = 0; i < 3; ++i) d.reportPassed(DemEvent::CameraFault);
    const auto& e = d.entry(DemEvent::CameraFault);
    EXPECT_FALSE(e.status & ds::kTestFailed);
    EXPECT_TRUE(e.status & ds::kConfirmed);
    EXPECT_TRUE(e.status & ds::kTestFailedSinceClear);
}

TEST(Dem, OccurrenceCountsEachNewFailure) {
    Dem d;
    for (int round = 0; round < 2; ++round) {
        for (int i = 0; i < 3; ++i) d.reportFailed(DemEvent::LidarFault, 1.0, 10.0, 1);
        for (int i = 0; i < 3; ++i) d.reportPassed(DemEvent::LidarFault);
    }
    EXPECT_EQ(d.entry(DemEvent::LidarFault).occurrences, 2);
}

TEST(Dem, ClearResetsEverything) {
    Dem d;
    for (int i = 0; i < 3; ++i) d.reportFailed(DemEvent::AebCrc, 1.0, 10.0, 1);
    d.clearAll();
    const auto& e = d.entry(DemEvent::AebCrc);
    EXPECT_EQ(e.status, ds::kTestNotCompletedSinceClear | ds::kTestNotCompletedThisOpCycle);
    EXPECT_EQ(e.occurrences, 0);
    EXPECT_FALSE(e.snapshot.valid);
    EXPECT_EQ(e.dtc, 0xD10100U);
}

TEST(Dem, NewOperationCycleClearsPendingIfNotFailedAgain) {
    Dem d;
    for (int i = 0; i < 3; ++i) d.reportFailed(DemEvent::AebCrc, 1.0, 10.0, 1);
    d.startOperationCycle();  // failed in the previous cycle: pending stays
    EXPECT_TRUE(d.entry(DemEvent::AebCrc).status & ds::kPending);
    d.startOperationCycle();  // no failure in that cycle: pending cleared, confirmed stays
    EXPECT_FALSE(d.entry(DemEvent::AebCrc).status & ds::kPending);
    EXPECT_TRUE(d.entry(DemEvent::AebCrc).status & ds::kConfirmed);
}
