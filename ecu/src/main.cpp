// Safety ECU process (Linux, SocketCAN).
//   - receives AEB_BrakeRequest, VehicleState, PerceptionStatus on raw CAN
//   - answers UDS requests over ISO-TP (0x7E0 -> 0x7E8)
//   - sends Brake_Actuation every 10 ms
//
// Usage: safety_ecu [ifname]   (default vcan1)

#include <poll.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>

#include "sup/can_socket.hpp"
#include "sup/safety_ecu.hpp"

namespace {
volatile std::sig_atomic_t gStop = 0;
void onSignal(int) { gStop = 1; }
}  // namespace

int main(int argc, char** argv) {
    using namespace sup;
    using clock = std::chrono::steady_clock;
    const std::string ifname = argc > 1 ? argv[1] : "vcan1";
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    try {
        CanSocket bus(ifname, {kAebRequestId, kVehicleStateId, kPerceptionId});
        std::unique_ptr<IsoTpSocket> diag;
        try {
            diag = std::make_unique<IsoTpSocket>(ifname, kUdsRequestId, kUdsResponseId);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[ecu] UDS disabled: %s\n", e.what());
        }

        SafetyEcu ecu;
        const auto t0 = clock::now();
        auto now = [&] { return std::chrono::duration<double>(clock::now() - t0).count(); };
        const auto period = std::chrono::milliseconds(10);
        auto nextCycle = t0 + period;
        std::uint8_t lastState = 0xFF;
        std::printf("[ecu] running on %s%s\n", ifname.c_str(), diag ? " (UDS on 0x7E0/0x7E8)" : "");
        std::fflush(stdout);

        while (!gStop) {
            // Wait for frames until the next 10 ms cycle is due.
            for (;;) {
                const auto t = clock::now();
                if (t >= nextCycle) break;
                const auto waitMs = std::chrono::duration_cast<std::chrono::milliseconds>(nextCycle - t).count();
                pollfd fds[2] = {{bus.fd(), POLLIN, 0}, {diag ? diag->fd() : -1, POLLIN, 0}};
                const int rc = ::poll(fds, diag ? 2 : 1, static_cast<int>(waitMs));
                if (rc <= 0) continue;
                if (fds[0].revents & POLLIN) {
                    if (auto f = bus.read()) ecu.onFrame(f->id, f->data.data(), f->len, now());
                }
                if (diag && (fds[1].revents & POLLIN)) {
                    const Bytes resp = ecu.handleUds(diag->read());
                    diag->send(resp);  // empty response = suppressed, nothing sent
                }
            }

            bus.send(kBrakeActuationId, ecu.cycle(now()));

            const ActuationFrame& out = ecu.lastOutput();
            if (out.state != lastState) {
                std::printf("[ecu] t=%.3f state %s (flags 0x%02X, override %d, odd %d, sensor %d)\n", now(),
                            toString(static_cast<SafetyState>(out.state)), out.faultFlags,
                            out.supervisorOverride, out.oddExit, out.sensorFault);
                std::fflush(stdout);
                lastState = out.state;
            }
            nextCycle += period;
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[ecu] error: %s\n", e.what());
        return 1;
    }
    return 0;
}
