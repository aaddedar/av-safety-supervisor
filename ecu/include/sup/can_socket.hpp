#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "sup/messages.hpp"

namespace sup {

struct CanFrame {
    std::uint32_t id = 0;
    Payload data{};
    std::uint8_t len = 0;
};

/// Minimal Linux SocketCAN (raw, classic CAN) wrapper. Linux only.
class CanSocket {
public:
    CanSocket(const std::string& ifname, const std::vector<std::uint32_t>& acceptIds);
    ~CanSocket();
    CanSocket(const CanSocket&) = delete;
    CanSocket& operator=(const CanSocket&) = delete;

    /// Waits up to timeoutMs for one frame. Returns nullopt on timeout.
    std::optional<CanFrame> receive(int timeoutMs);
    void send(std::uint32_t id, const Payload& data);

private:
    int fd_ = -1;
};

}  // namespace sup
