#pragma once
#include <cstddef>
#include <cstdint>

namespace sup {

/// CRC-8/SAE-J1850: poly 0x1D, init 0xFF, final XOR 0xFF.
/// Check value: crc8SaeJ1850("123456789") == 0x4B.
std::uint8_t crc8SaeJ1850(const std::uint8_t* data, std::size_t len, std::uint8_t start = 0xFF);

/// E2E CRC as used in can/aeb.dbc: over DataID (low, high) then bytes 1..7 of the payload.
std::uint8_t computeE2eCrc(const std::uint8_t* payload8, std::uint16_t dataId);

}  // namespace sup
