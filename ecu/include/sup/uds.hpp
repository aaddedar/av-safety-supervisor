#pragma once
#include <cstdint>
#include <functional>
#include <vector>

#include "sup/dem.hpp"

namespace sup {

using Bytes = std::vector<std::uint8_t>;

namespace nrc {
constexpr std::uint8_t kServiceNotSupported = 0x11;
constexpr std::uint8_t kSubFunctionNotSupported = 0x12;
constexpr std::uint8_t kIncorrectLength = 0x13;
constexpr std::uint8_t kConditionsNotCorrect = 0x22;
constexpr std::uint8_t kRequestOutOfRange = 0x31;
constexpr std::uint8_t kServiceNotSupportedInSession = 0x7F;
}  // namespace nrc

/// Hooks the UDS server uses to reach the rest of the ECU.
struct UdsHooks {
    /// Append the value of a DID to `out`. Return false if the DID is unknown.
    std::function<bool(std::uint16_t did, Bytes& out)> readDid;
    /// May the ECU reset now? (e.g. only at standstill)
    std::function<bool()> resetAllowed;
    /// Perform the reset (called after the positive response is built).
    std::function<void()> doReset;
};

/// Minimal UDS (ISO 14229-1) server. Transport-independent: bytes in, bytes out.
///
/// Supported:
///   0x10 DiagnosticSessionControl  01 default, 03 extended
///   0x11 ECUReset                   01 hardReset (extended session, vehicle at standstill)
///   0x14 ClearDiagnosticInformation FFFFFF (all groups)
///   0x19 ReadDTCInformation         01 count by mask, 02 by mask, 04 snapshot record by DTC
///   0x22 ReadDataByIdentifier       one or more DIDs
///   0x3E TesterPresent              00 (suppress-positive-response bit supported)
class UdsServer {
public:
    UdsServer(Dem& dem, UdsHooks hooks);

    /// Returns the response. An empty response means "no response" (suppressed).
    Bytes handle(const Bytes& request);

    std::uint8_t session() const { return session_; }

private:
    Bytes sessionControl(const Bytes& req);
    Bytes ecuReset(const Bytes& req);
    Bytes clearDtc(const Bytes& req);
    Bytes readDtcInfo(const Bytes& req);
    Bytes readDid(const Bytes& req);
    Bytes testerPresent(const Bytes& req);

    static Bytes negative(std::uint8_t sid, std::uint8_t code);

    Dem& dem_;
    UdsHooks hooks_;
    std::uint8_t session_ = 0x01;
};

}  // namespace sup
