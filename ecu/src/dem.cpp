#include "sup/dem.hpp"

#include <algorithm>

namespace sup {

namespace {
// Project-specific DTC numbers (3 bytes). Not real OEM codes.
constexpr std::array<std::uint32_t, kDemEventCount> kDtcNumbers = {
    0xD10100,  // AebCrc
    0xD10101,  // AebSequence
    0xD10102,  // AebTimeout
    0xD10200,  // PerceptionCrc
    0xD10201,  // PerceptionSequence
    0xD10202,  // PerceptionTimeout
    0xD20100,  // OddVisibility
    0xD20200,  // CameraFault
    0xD20201,  // LidarFault
    0xD30100,  // SupervisorOverride
};
constexpr std::uint8_t kInitialStatus =
    dtcstatus::kTestNotCompletedSinceClear | dtcstatus::kTestNotCompletedThisOpCycle;
}  // namespace

Dem::Dem() { clearAll(); }

void Dem::clearAll() {
    for (std::size_t i = 0; i < kDemEventCount; ++i) {
        entries_[i] = DemEntry{};
        entries_[i].dtc = kDtcNumbers[i];
        entries_[i].status = kInitialStatus;
    }
}

void Dem::startOperationCycle() {
    for (auto& e : entries_) {
        // Pending is cleared if the test did not fail in the previous cycle (ISO 14229-1 D.2).
        if ((e.status & dtcstatus::kTestFailedThisOpCycle) == 0) e.status &= ~dtcstatus::kPending;
        e.status &= static_cast<std::uint8_t>(~dtcstatus::kTestFailedThisOpCycle);
        e.status |= dtcstatus::kTestNotCompletedThisOpCycle;
    }
}

void Dem::reportFailed(DemEvent ev, double nowS, double speedMps, std::uint8_t safetyState) {
    DemEntry& e = entries_[static_cast<std::size_t>(ev)];
    e.debounce = std::min(kFailThreshold, std::max(0, e.debounce) + 1);
    if (e.debounce < kFailThreshold) return;

    // Qualified FAILED.
    if ((e.status & dtcstatus::kTestFailed) == 0) {
        e.occurrences = static_cast<std::uint8_t>(std::min(255, e.occurrences + 1));
    }
    if (!e.snapshot.valid) {
        e.snapshot = DemSnapshot{true, speedMps, nowS, safetyState};
    }
    // Simplification: confirmation threshold = 1 qualified failure (documented).
    e.status |= dtcstatus::kTestFailed | dtcstatus::kTestFailedThisOpCycle | dtcstatus::kPending |
                dtcstatus::kConfirmed | dtcstatus::kTestFailedSinceClear;
    e.status &= static_cast<std::uint8_t>(
        ~(dtcstatus::kTestNotCompletedSinceClear | dtcstatus::kTestNotCompletedThisOpCycle));
}

void Dem::reportPassed(DemEvent ev) {
    DemEntry& e = entries_[static_cast<std::size_t>(ev)];
    e.debounce = std::max(kPassThreshold, std::min(0, e.debounce) - 1);
    if (e.debounce > kPassThreshold) return;

    // Qualified PASSED: the fault is gone, but confirmed / pending stay (history).
    e.status &= static_cast<std::uint8_t>(~dtcstatus::kTestFailed);
    e.status &= static_cast<std::uint8_t>(
        ~(dtcstatus::kTestNotCompletedSinceClear | dtcstatus::kTestNotCompletedThisOpCycle));
}

}  // namespace sup
