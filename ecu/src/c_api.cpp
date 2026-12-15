// C interface to SafetyEcu, used by the Python software-in-the-loop runner (sim/sil.py) via ctypes.
// Runs the exact same C++ logic as the CAN ECU, but deterministically and without a CAN bus.
#include <algorithm>
#include <cstring>

#include "sup/safety_ecu.hpp"

extern "C" {

void* sup_create() { return new sup::SafetyEcu(); }

void sup_destroy(void* ecu) { delete static_cast<sup::SafetyEcu*>(ecu); }

void sup_on_frame(void* ecu, std::uint32_t id, const std::uint8_t* data, std::size_t len, double now_s) {
    static_cast<sup::SafetyEcu*>(ecu)->onFrame(id, data, len, now_s);
}

/// Runs one cycle and writes the 8-byte Brake_Actuation payload to out8.
void sup_cycle(void* ecu, double now_s, std::uint8_t* out8) {
    const sup::Payload p = static_cast<sup::SafetyEcu*>(ecu)->cycle(now_s);
    std::memcpy(out8, p.data(), p.size());
}

/// Handles one UDS request. Returns the response length (0 = no response), truncated to cap.
std::size_t sup_uds(void* ecu, const std::uint8_t* req, std::size_t len, std::uint8_t* resp, std::size_t cap) {
    const sup::Bytes r = static_cast<sup::SafetyEcu*>(ecu)->handleUds(sup::Bytes(req, req + len));
    const std::size_t n = std::min(cap, r.size());
    std::memcpy(resp, r.data(), n);
    return n;
}

}  // extern "C"
