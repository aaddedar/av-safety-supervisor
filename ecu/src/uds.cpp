#include "sup/uds.hpp"

#include <cmath>

namespace sup {

namespace {
constexpr std::uint8_t kSuppressBit = 0x80;
constexpr std::uint8_t kPositiveOffset = 0x40;

void putDtc(Bytes& out, std::uint32_t dtc) {
    out.push_back(static_cast<std::uint8_t>(dtc >> 16U));
    out.push_back(static_cast<std::uint8_t>(dtc >> 8U));
    out.push_back(static_cast<std::uint8_t>(dtc));
}
void putU16(Bytes& out, std::uint32_t v) {
    out.push_back(static_cast<std::uint8_t>(v >> 8U));
    out.push_back(static_cast<std::uint8_t>(v));
}
void putU32(Bytes& out, std::uint32_t v) {
    putU16(out, v >> 16U);
    putU16(out, v & 0xFFFFU);
}
}  // namespace

UdsServer::UdsServer(Dem& dem, UdsHooks hooks) : dem_(dem), hooks_(std::move(hooks)) {}

Bytes UdsServer::negative(std::uint8_t sid, std::uint8_t code) { return {0x7F, sid, code}; }

Bytes UdsServer::handle(const Bytes& req) {
    if (req.empty()) return {};
    switch (req[0]) {
        case 0x10: return sessionControl(req);
        case 0x11: return ecuReset(req);
        case 0x14: return clearDtc(req);
        case 0x19: return readDtcInfo(req);
        case 0x22: return readDid(req);
        case 0x3E: return testerPresent(req);
        default: return negative(req[0], nrc::kServiceNotSupported);
    }
}

Bytes UdsServer::sessionControl(const Bytes& req) {
    if (req.size() != 2) return negative(0x10, nrc::kIncorrectLength);
    const std::uint8_t sub = req[1] & 0x7FU;
    if (sub != 0x01 && sub != 0x03) return negative(0x10, nrc::kSubFunctionNotSupported);
    session_ = sub;
    if (req[1] & kSuppressBit) return {};
    // P2 = 50 ms, P2* = 5000 ms (in 10 ms units)
    return {0x50, sub, 0x00, 0x32, 0x01, 0xF4};
}

Bytes UdsServer::ecuReset(const Bytes& req) {
    if (req.size() != 2) return negative(0x11, nrc::kIncorrectLength);
    const std::uint8_t sub = req[1] & 0x7FU;
    if (sub != 0x01) return negative(0x11, nrc::kSubFunctionNotSupported);
    if (session_ != 0x03) return negative(0x11, nrc::kServiceNotSupportedInSession);
    // Safety: leaving the latched SAFE_STOP via reset is only allowed at standstill.
    if (hooks_.resetAllowed && !hooks_.resetAllowed()) return negative(0x11, nrc::kConditionsNotCorrect);
    if (hooks_.doReset) hooks_.doReset();
    session_ = 0x01;  // a reset returns to the default session
    if (req[1] & kSuppressBit) return {};
    return {0x51, sub};
}

Bytes UdsServer::clearDtc(const Bytes& req) {
    if (req.size() != 4) return negative(0x14, nrc::kIncorrectLength);
    if (req[1] != 0xFF || req[2] != 0xFF || req[3] != 0xFF) return negative(0x14, nrc::kRequestOutOfRange);
    dem_.clearAll();
    return {0x54};
}

Bytes UdsServer::readDtcInfo(const Bytes& req) {
    if (req.size() < 2) return negative(0x19, nrc::kIncorrectLength);
    const std::uint8_t sub = req[1];

    if (sub == 0x01 || sub == 0x02) {  // count / list by status mask
        if (req.size() != 3) return negative(0x19, nrc::kIncorrectLength);
        const std::uint8_t mask = req[2] & dtcstatus::kAvailabilityMask;
        Bytes out{0x59, sub, dtcstatus::kAvailabilityMask};
        std::uint16_t count = 0;
        Bytes records;
        for (const auto& e : dem_.entries()) {
            if ((e.status & mask) == 0) continue;
            ++count;
            putDtc(records, e.dtc);
            records.push_back(e.status);
        }
        if (sub == 0x01) {
            out.push_back(0x01);  // DTCFormatIdentifier: ISO 14229-1
            putU16(out, count);
        } else {
            out.insert(out.end(), records.begin(), records.end());
        }
        return out;
    }

    if (sub == 0x04) {  // snapshot record by DTC number
        if (req.size() != 6) return negative(0x19, nrc::kIncorrectLength);
        const std::uint32_t dtc = (static_cast<std::uint32_t>(req[2]) << 16U) |
                                  (static_cast<std::uint32_t>(req[3]) << 8U) | req[4];
        const std::uint8_t record = req[5];
        for (const auto& e : dem_.entries()) {
            if (e.dtc != dtc) continue;
            if (record != 0x01 && record != 0xFF) return negative(0x19, nrc::kRequestOutOfRange);
            Bytes out{0x59, 0x04};
            putDtc(out, e.dtc);
            out.push_back(e.status);
            if (e.snapshot.valid) {
                out.push_back(0x01);  // record number
                out.push_back(0x03);  // number of DIDs in the record
                putU16(out, 0x0200);  // vehicle speed, 0.01 m/s
                putU16(out, static_cast<std::uint32_t>(std::lround(e.snapshot.vehicleSpeedMps * 100.0)));
                putU16(out, 0x0201);  // time since start, ms
                putU32(out, static_cast<std::uint32_t>(std::lround(e.snapshot.timeS * 1000.0)));
                putU16(out, 0x0100);  // safety state
                out.push_back(e.snapshot.safetyState);
            }
            return out;
        }
        return negative(0x19, nrc::kRequestOutOfRange);
    }

    return negative(0x19, nrc::kSubFunctionNotSupported);
}

Bytes UdsServer::readDid(const Bytes& req) {
    if (req.size() < 3 || (req.size() - 1) % 2 != 0) return negative(0x22, nrc::kIncorrectLength);
    Bytes out{0x62};
    for (std::size_t i = 1; i + 1 < req.size(); i += 2) {
        const auto did = static_cast<std::uint16_t>((req[i] << 8U) | req[i + 1]);
        Bytes value;
        if (!hooks_.readDid || !hooks_.readDid(did, value)) return negative(0x22, nrc::kRequestOutOfRange);
        putU16(out, did);
        out.insert(out.end(), value.begin(), value.end());
    }
    return out;
}

Bytes UdsServer::testerPresent(const Bytes& req) {
    if (req.size() != 2) return negative(0x3E, nrc::kIncorrectLength);
    if ((req[1] & 0x7FU) != 0x00) return negative(0x3E, nrc::kSubFunctionNotSupported);
    if (req[1] & kSuppressBit) return {};
    return {static_cast<std::uint8_t>(0x3E + kPositiveOffset), 0x00};
}

}  // namespace sup
