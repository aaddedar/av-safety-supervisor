#include "sup/e2e.hpp"

#include "sup/crc8.hpp"

namespace sup {

namespace {
constexpr std::uint8_t kCounterMaxValue = 14;  // counter runs 0..14 (15 is never sent)
constexpr int kCounterRange = 15;              // number of distinct counter values
}  // namespace

const char* toString(E2EStatus s) {
    switch (s) {
        case E2EStatus::Ok: return "Ok";
        case E2EStatus::OkSomeLost: return "OkSomeLost";
        case E2EStatus::CrcError: return "CrcError";
        case E2EStatus::Repeated: return "Repeated";
        case E2EStatus::WrongSequence: return "WrongSequence";
        case E2EStatus::Initial: return "Initial";
    }
    return "?";
}

E2EChecker::E2EChecker(std::uint16_t dataId, std::uint8_t maxDeltaCounter)
    : dataId_(dataId), maxDelta_(maxDeltaCounter) {}

E2EStatus E2EChecker::check(const std::uint8_t* payload, std::size_t len) {
    // 1. Length: CRC and counter need all 8 bytes. A short frame can't be trusted.
    if (payload == nullptr || len < 8) {
        return E2EStatus::CrcError;
    }

    // 2. CRC covers DataID + bytes 1..7. It catches corrupted data AND frames meant for
    //    another message (different DataID -> different CRC), although the DataID is never sent.
    if (payload[0] != computeE2eCrc(payload, dataId_)) {
        // Decision: a corrupted frame does NOT update lastCounter_. Its counter bits may be
        // corrupted too, so it must not become the reference for the next frame.
        return E2EStatus::CrcError;
    }

    // 3. Counter: low 4 bits of byte 1.
    const auto counter = static_cast<std::uint8_t>(payload[1] & 0x0FU);
    if (counter > kCounterMaxValue) {
        return E2EStatus::WrongSequence;  // 15 is never sent: invalid even with a correct CRC
    }

    // 4. First valid frame: nothing to compare against yet.
    if (!seenValidFrame_) {
        seenValidFrame_ = true;
        lastCounter_ = counter;
        return E2EStatus::Initial;
    }

    // 5. Forward distance from the last counter, with wrap-around 14 -> 0.
    //    + kCounterRange keeps the result positive: 3->4 = 1, 14->0 = 1, 13->1 = 3, 5->5 = 0.
    const int delta = (counter - lastCounter_ + kCounterRange) % kCounterRange;
    lastCounter_ = counter;

    if (delta == 0) return E2EStatus::Repeated;            // sender stuck or frame duplicated
    if (delta == 1) return E2EStatus::Ok;                  // normal case
    if (delta <= maxDelta_) return E2EStatus::OkSomeLost;  // a few frames lost, data still fresh
    return E2EStatus::WrongSequence;                       // too many lost: data too old to trust
}

}  // namespace sup
