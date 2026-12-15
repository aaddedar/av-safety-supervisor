#include "sup/e2e.hpp"

#include "sup/crc8.hpp"

namespace sup {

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
    // ======================= YOUR TASK (task A) =======================
    // 1. Reject payloads that are too short.
    // 2. Compare payload[0] with computeE2eCrc(payload, dataId_)  -> CrcError if different.
    // 3. Read the counter (payload[1] & 0x0F). Remember 0..14 wraps 14 -> 0.
    // 4. First valid frame -> Initial. Same counter -> Repeated.
    //    Delta 1 -> Ok, 2..maxDelta_ -> OkSomeLost, larger -> WrongSequence.
    // 5. Decide: should a CrcError frame update the stored counter? Write your answer
    //    and the reason in docs/design-decisions.md.
    //
    // Placeholder: accepts everything. This is the UNSAFE baseline you will measure against.
    (void)payload;
    (void)len;
    (void)dataId_;
    (void)maxDelta_;
    return E2EStatus::Ok;
    // ==================================================================
}

}  // namespace sup
