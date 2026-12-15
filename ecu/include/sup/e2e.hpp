#pragma once
#include <cstddef>
#include <cstdint>

namespace sup {

/// Result of checking one received frame. Names follow the AUTOSAR E2E idea, simplified.
enum class E2EStatus : std::uint8_t {
    Ok,             ///< CRC correct, counter advanced by 1
    OkSomeLost,     ///< CRC correct, counter advanced by 2..maxDeltaCounter (a few frames lost)
    CrcError,       ///< CRC does not match: data corrupted or wrong sender
    Repeated,       ///< CRC correct but same counter as last frame: frozen sender or duplicate
    WrongSequence,  ///< CRC correct but counter jumped more than maxDeltaCounter
    Initial,        ///< first valid frame after start, nothing to compare the counter with yet
};

const char* toString(E2EStatus s);

/// Receiver-side check for ONE protected message (one DataID).
///
/// >>> YOUR TASK (see docs/tasks.md, task A) <<<
/// Implement check() in src/e2e.cpp. The tests in tests/test_e2e.cpp describe the behaviour;
/// enable them one by one (remove the DISABLED_ prefix) as you implement.
class E2EChecker {
public:
    E2EChecker(std::uint16_t dataId, std::uint8_t maxDeltaCounter);

    /// Check one 8-byte payload. Counter is in byte 1, bits 0..3, range 0..14 (wraps 14 -> 0).
    E2EStatus check(const std::uint8_t* payload, std::size_t len);

private:
    std::uint16_t dataId_;
    std::uint8_t maxDelta_;
    // TODO(you): add the state you need, e.g. last counter and whether you have seen a frame yet.
};

}  // namespace sup
