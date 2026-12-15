#include "sup/can_socket.hpp"

#include <linux/can.h>
#include <linux/can/isotp.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace sup {

namespace {
[[noreturn]] void fail(const std::string& what) { throw std::runtime_error(what + ": " + std::strerror(errno)); }

int interfaceIndex(int fd, const std::string& ifname) {
    ifreq ifr{};
    std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) fail("ioctl SIOCGIFINDEX (" + ifname + ")");
    return ifr.ifr_ifindex;
}
}  // namespace

// ---------------- raw CAN ----------------

CanSocket::CanSocket(const std::string& ifname, const std::vector<std::uint32_t>& acceptIds) {
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) fail("socket CAN_RAW");

    if (!acceptIds.empty()) {
        std::vector<can_filter> filters;
        filters.reserve(acceptIds.size());
        for (auto id : acceptIds) filters.push_back({id, CAN_SFF_MASK});
        if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
                         static_cast<socklen_t>(filters.size() * sizeof(can_filter))) < 0) {
            fail("setsockopt CAN_RAW_FILTER");
        }
    }
    int recvOwn = 0;
    ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &recvOwn, sizeof(recvOwn));

    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = interfaceIndex(fd_, ifname);
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) fail("bind CAN_RAW");
}

CanSocket::~CanSocket() {
    if (fd_ >= 0) ::close(fd_);
}

std::optional<CanFrame> CanSocket::read() {
    can_frame raw{};
    const ssize_t n = ::read(fd_, &raw, sizeof(raw));
    if (n < 0) {
        if (errno == EAGAIN || errno == EINTR) return std::nullopt;
        fail("read CAN_RAW");
    }
    if (n != static_cast<ssize_t>(sizeof(raw))) return std::nullopt;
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
    if (::write(fd_, &raw, sizeof(raw)) != static_cast<ssize_t>(sizeof(raw))) fail("write CAN_RAW");
}

// ---------------- ISO-TP ----------------

IsoTpSocket::IsoTpSocket(const std::string& ifname, std::uint32_t rxId, std::uint32_t txId) {
    fd_ = ::socket(PF_CAN, SOCK_DGRAM, CAN_ISOTP);
    if (fd_ < 0) fail("socket CAN_ISOTP (is the can-isotp module loaded?)");

    can_isotp_options opts{};
    opts.flags = CAN_ISOTP_TX_PADDING;
    opts.txpad_content = 0xCC;
    ::setsockopt(fd_, SOL_CAN_ISOTP, CAN_ISOTP_OPTS, &opts, sizeof(opts));

    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = interfaceIndex(fd_, ifname);
    addr.can_addr.tp.rx_id = rxId;
    addr.can_addr.tp.tx_id = txId;
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) fail("bind CAN_ISOTP");
}

IsoTpSocket::~IsoTpSocket() {
    if (fd_ >= 0) ::close(fd_);
}

std::vector<std::uint8_t> IsoTpSocket::read() {
    std::vector<std::uint8_t> buf(4095);
    const ssize_t n = ::read(fd_, buf.data(), buf.size());
    if (n <= 0) return {};
    buf.resize(static_cast<std::size_t>(n));
    return buf;
}

void IsoTpSocket::send(const std::vector<std::uint8_t>& data) {
    if (data.empty()) return;
    if (::write(fd_, data.data(), data.size()) < 0) fail("write CAN_ISOTP");
}

}  // namespace sup
