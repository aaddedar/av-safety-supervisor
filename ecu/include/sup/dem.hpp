#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

namespace sup {

/// Diagnostic events monitored by the ECU. Order = index into the DEM table.
enum class DemEvent : std::uint8_t {
    AebCrc,
    AebSequence,
    AebTimeout,
    PerceptionCrc,
    PerceptionSequence,
    PerceptionTimeout,
    OddVisibility,
    CameraFault,
    LidarFault,
    SupervisorOverride,
    Count
};
constexpr std::size_t kDemEventCount = static_cast<std::size_t>(DemEvent::Count);

/// ISO 14229-1 DTC status bits (subset that this DEM maintains).
namespace dtcstatus {
constexpr std::uint8_t kTestFailed = 0x01;
constexpr std::uint8_t kTestFailedThisOpCycle = 0x02;
constexpr std::uint8_t kPending = 0x04;
constexpr std::uint8_t kConfirmed = 0x08;
constexpr std::uint8_t kTestNotCompletedSinceClear = 0x10;
constexpr std::uint8_t kTestFailedSinceClear = 0x20;
constexpr std::uint8_t kTestNotCompletedThisOpCycle = 0x40;
constexpr std::uint8_t kAvailabilityMask = 0x7F;  ///< bits 0..6 supported, warning indicator not
}  // namespace dtcstatus

/// Freeze frame captured when an event fails for the first time since the last clear.
struct DemSnapshot {
    bool valid = false;
    double vehicleSpeedMps = 0.0;
    double timeS = 0.0;
    std::uint8_t safetyState = 0;
};

struct DemEntry {
    std::uint32_t dtc = 0;  ///< 3-byte DTC number (project-specific, not OEM codes)
    std::uint8_t status = dtcstatus::kTestNotCompletedSinceClear | dtcstatus::kTestNotCompletedThisOpCycle;
    int debounce = 0;
    std::uint8_t occurrences = 0;
    DemSnapshot snapshot{};
};

/// Simplified AUTOSAR-DEM-style fault memory: counter-based debouncing, ISO 14229 status byte,
/// occurrence counter and one freeze frame per DTC. RAM only (no NvM).
class Dem {
public:
    Dem();

    /// Report a test result. Debounced: FAILED/PASSED is only qualified after the threshold.
    void reportFailed(DemEvent e, double nowS, double speedMps, std::uint8_t safetyState);
    void reportPassed(DemEvent e);

    void clearAll();
    void startOperationCycle();

    const DemEntry& entry(DemEvent e) const { return entries_[static_cast<std::size_t>(e)]; }
    const std::array<DemEntry, kDemEventCount>& entries() const { return entries_; }

    /// Debounce thresholds (counter-based): +1 per failed report, -1 per passed report.
    static constexpr int kFailThreshold = 3;
    static constexpr int kPassThreshold = -3;

private:
    std::array<DemEntry, kDemEventCount> entries_{};
};

}  // namespace sup
