#include "sup/crc8.hpp"

namespace sup {

std::uint8_t crc8SaeJ1850(const std::uint8_t* data, std::size_t len, std::uint8_t start) {
    std::uint8_t crc = start;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80U) ? static_cast<std::uint8_t>((crc << 1U) ^ 0x1DU)
                                : static_cast<std::uint8_t>(crc << 1U);
        }
    }
    return static_cast<std::uint8_t>(crc ^ 0xFFU);
}

std::uint8_t computeE2eCrc(const std::uint8_t* payload8, std::uint16_t dataId) {
    std::uint8_t buf[9];
    buf[0] = static_cast<std::uint8_t>(dataId & 0xFFU);
    buf[1] = static_cast<std::uint8_t>(dataId >> 8U);
    for (int i = 1; i < 8; ++i) {
        buf[i + 1] = payload8[i];
    }
    return crc8SaeJ1850(buf, sizeof(buf));
}

}  // namespace sup
