# AV Safety Supervisor

An independent safety layer for automated driving: an emergency-braking function talks to a
**C++ safety ECU** over an **E2E-protected CAN bus**. Faults are injected on purpose to measure
whether the vehicle still ends up in a safe state.

> Status: **Phase 1 in progress.** The loop runs end to end; the safety logic in the ECU is
> still a pass-through placeholder (the unsafe baseline). See [docs/tasks.md](docs/tasks.md).

## Why
Real vehicles separate the function that *drives* from the function that *checks*.
If a sensor freezes, a message is corrupted or a controller goes silent, the checker must
detect it and bring the car to a safe state. Most open-source driving projects focus on
perception and planning. This one focuses on what happens when things fail.

## Architecture (Phase 1)

```
 Plant / CARLA ──► AEB function (Python, the "doer")
                        │ AEB_BrakeRequest 0x100  (CRC-8 + alive counter)
                        ▼
                     vcan0 ──► Fault injector ──► vcan1
                                (drop, freeze,      │
                                 corrupt, delay,    ▼
                                 silence)     Safety ECU (C++)
                                                │ E2E check → safety state machine
                                                │ Brake_Actuation 0x300 (CRC + counter + state + flags)
                                                ▼
                                           vcan1 ──► Plant / CARLA
```

| Part | Path | Language |
|---|---|---|
| CAN database | `can/aeb.dbc` | DBC |
| Safety ECU | `ecu/` | C++17, SocketCAN, GoogleTest |
| Plant model (no CARLA) | `sim/plant.py` | Python |
| CARLA bridge | `sim/carla_bridge.py` | Python |
| AEB function | `sim/aeb.py` | Python |
| Fault injector | `sim/fault_injector.py` | Python |
| Closed loop + logging | `sim/run_loop.py` | Python |

## Quick start (Ubuntu 22.04/24.04)

```bash
sudo apt install -y build-essential cmake can-utils libgtest-dev python3-venv
python3 -m venv .venv && source .venv/bin/activate && pip install -r requirements.txt

scripts/setup_vcan.sh                                   # creates vcan0 + vcan1
cmake -S ecu -B ecu/build && cmake --build ecu/build    # builds ECU + tests
(cd ecu/build && ctest --output-on-failure)
pytest sim/tests

python3 -m sim.run_loop --direct                        # AEB alone, no CAN
scripts/run_demo.sh none                                # full loop, no fault
scripts/run_demo.sh silence --start 3.0                 # full loop, AEB goes silent at t=3 s
```

Logs are written to `logs/run_<fault>.csv`.

## Results

Baseline (pass-through ECU, no protection), lead car brakes at 6 m/s² from 72 km/h, 40 m gap.
*Offline estimate, to be re-measured on the real loop:*

| Fault from t=3 s | Baseline | With safety ECU |
|---|---|---|
| none | no collision (min gap 2.2 m) | _todo_ |
| drop 50 % | no collision | _todo_ |
| freeze | **collision** | _todo_ |
| corrupt (bit flip) | **phantom braking** | _todo_ |
| delay 200 ms | **collision** | _todo_ |
| silence | **collision** | _todo_ |

## Design decisions
Every safety-relevant choice (timeouts, debounce counts, safe-state braking) is written down
with its reasoning in [docs/design-decisions.md](docs/design-decisions.md).

## Notes
- The E2E scheme is simplified and *inspired by* AUTOSAR E2E Profile 11. It is not a certified implementation.
- Scaffolding, CAN plumbing and reviews were done with AI assistance. The E2E checker and the
  safety state machine are my own work.

## Roadmap
1. **Phase 1:** E2E + fault injection + safe stop, measured (current)
2. **Phase 2:** independent supervisor: ODD checks (fog, night, sensor health), time-to-collision check, minimal-risk maneuver
3. **Phase 3:** DEM-style fault memory, readable over UDS
4. **Phase 4:** real hardware (STM32 + CAN-FD) or the RoboRacer 1/10 car

## License
MIT
