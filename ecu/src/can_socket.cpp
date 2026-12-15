#include "sup/can_socket.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace sup {

namespace {
[[noreturn]] void fail(const std::string& what) {
    throw std::runtime_error(what + ": " + std::strerror(errno));
}
}  // namespace

CanSocket::CanSocket(const std::string& ifname, const std::vector<std::uint32_t>& acceptIds) {
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) fail("socket");

    ifreq ifr{};
    std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) fail("ioctl SIOCGIFINDEX (" + ifname + ")");

    if (!acceptIds.empty()) {
        std::vector<can_filter> filters;
        for (auto id : acceptIds) filters.push_back({id, CAN_SFF_MASK});
        if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
                         static_cast<socklen_t>(filters.size() * sizeof(can_filter))) < 0) {
            fail("setsockopt CAN_RAW_FILTER");
        }
    }
    // Don't receive our own transmitted frames.
    int recvOwn = 0;
    ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &recvOwn, sizeof(recvOwn));

    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) fail("bind");
}

CanSocket::~CanSocket() {
    if (fd_ >= 0) ::close(fd_);
}

std::optional<CanFrame> CanSocket::receive(int timeoutMs) {
    pollfd pfd{fd_, POLLIN, 0};
    const int rc = ::poll(&pfd, 1, timeoutMs);
    if (rc < 0) {
        if (errno == EINTR) return std::nullopt;
        fail("poll");
    }
    if (rc == 0) return std::nullopt;

    can_frame raw{};
    if (::read(fd_, &raw, sizeof(raw)) != static_cast<ssize_t>(sizeof(raw))) fail("read");
    CanFrame f;
    f.id = raw.can_id & CAN_SFF_MASK;
    f.len = raw.can_dlc;
    std::memcpy(f.data.data(), raw.data, sizeof(raw.data));
    return f;
}

void CanSocket::send(std::uint32_t id, const Payload& data) {
    can_frame raw{};
    raw.can_id = id;
    raw.can_dlc = 8;
    std::memcpy(raw.data, data.data(), 8);
    if (::write(fd_, &raw, sizeof(raw)) != static_cast<ssize_t>(sizeof(raw))) fail("write");
}

}  // namespace sup
