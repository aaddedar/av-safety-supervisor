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

    /// Reads one frame if available (call after poll() says the fd is readable).
    std::optional<CanFrame> read();
    void send(std::uint32_t id, const Payload& data);
    int fd() const { return fd_; }

private:
    int fd_ = -1;
};

/// Linux kernel ISO-TP (ISO 15765-2) socket: the kernel does segmentation and flow control.
/// Needs the can-isotp module (in mainline Linux since 5.10): `sudo modprobe can-isotp`.
class IsoTpSocket {
public:
    IsoTpSocket(const std::string& ifname, std::uint32_t rxId, std::uint32_t txId);
    ~IsoTpSocket();
    IsoTpSocket(const IsoTpSocket&) = delete;
    IsoTpSocket& operator=(const IsoTpSocket&) = delete;

    std::vector<std::uint8_t> read();
    void send(const std::vector<std::uint8_t>& data);
    int fd() const { return fd_; }

private:
    int fd_ = -1;
};

}  // namespace sup
