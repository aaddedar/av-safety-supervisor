// Safety ECU: receives AEB_BrakeRequest, checks it, decides a safe brake command,
// and sends Brake_Actuation every 10 ms.
//
// Usage: safety_ecu [ifname]   (default vcan1)

#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <string>

#include "sup/can_socket.hpp"
#include "sup/e2e.hpp"
#include "sup/messages.hpp"
#include "sup/safety_state.hpp"

namespace {
volatile std::sig_atomic_t gStop = 0;
void onSignal(int) { gStop = 1; }

double secondsSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

int main(int argc, char** argv) {
    using namespace sup;
    using clock = std::chrono::steady_clock;
    const std::string ifname = argc > 1 ? argv[1] : "vcan1";
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    try {
        CanSocket bus(ifname, {kAebRequestId, kVehicleStateId});
        E2EChecker aebCheck(kAebRequestDataId, /*maxDeltaCounter=*/3);  // TODO(you): justify 3
        SafetyStateMachine sm;

        const auto t0 = clock::now();
        const auto period = std::chrono::milliseconds(10);
        auto nextCycle = t0 + period;
        std::uint8_t txCounter = 0;
        SafetyState lastState = SafetyState::Init;
        std::printf("[ecu] running on %s\n", ifname.c_str());

        while (!gStop) {
            // Receive until the next 10 ms cycle is due.
            for (;;) {
                const auto now = clock::now();
                if (now >= nextCycle) break;
                const int waitMs = static_cast<int>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(nextCycle - now).count());
                auto frame = bus.receive(waitMs > 0 ? waitMs : 0);
                if (!frame) continue;
                if (frame->id == kAebRequestId) {
                    const E2EStatus st = aebCheck.check(frame->data.data(), frame->len);
                    const AebRequest req = decodeAebRequest(frame->data);
                    sm.onRequest(st, req.brakePct, secondsSince(t0));
                }
                // VehicleState (0x200) is received but not used yet: needed later for the supervisor.
            }

            const ActuationOutput out = sm.cycle(secondsSince(t0));
            bus.send(kBrakeActuationId, encodeBrakeActuation(out, txCounter));
            txCounter = (txCounter >= kCounterMax) ? 0 : static_cast<std::uint8_t>(txCounter + 1);

            if (out.state != lastState) {
                std::printf("[ecu] t=%.3f state %s -> %s (flags 0x%02X)\n", secondsSince(t0),
                            toString(lastState), toString(out.state), out.faultFlags);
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
