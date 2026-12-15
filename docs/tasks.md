# Phase 1 tasks

Rule: if you can't explain a file line by line in an interview, you didn't build it.

## Done (scaffolding)
- [x] CAN database with E2E fields (`can/aeb.dbc`)
- [x] vcan setup and demo scripts
- [x] SocketCAN wrapper, CRC-8, message encode/decode in C++
- [x] Plant model, AEB function, fault injector, closed loop with CSV logging
- [x] CARLA bridge (**untested**, written without a CARLA server)
- [x] Unit tests (GoogleTest + pytest) and CI

## Week 1: get it running
- [ ] Run everything in the README quick start. Fix whatever breaks on your machine.
- [ ] `candump vcan0` and `candump vcan1` while the demo runs. Decode a few frames by hand with the DBC.
- [ ] Run the baseline for all 6 faults. Fill the "Baseline" column with **your** measured numbers.
- [ ] Push to GitHub. First LinkedIn post: the problem + baseline table ("this is what an unprotected link does").

## Week 2: task A, E2E checker (`ecu/src/e2e.cpp`)
- [ ] Implement `E2EChecker::check()`.
- [ ] Enable the tests in `ecu/tests/test_e2e.cpp` one by one.
- [ ] Decide: does a CRC error update the stored counter? Write it down.
- [ ] Decide: why `maxDeltaCounter = 3`? Relate it to the 10 ms cycle.

## Week 3: task B, safety state machine (`ecu/src/safety_state.cpp`)
- [ ] Fill in `docs/design-decisions.md` **before** coding.
- [ ] Write the tests in `ecu/tests/test_safety_state.cpp` from your decisions.
- [ ] Implement until they pass.
- [ ] Use `VehicleState` (0x200) if your safe stop needs the speed.

## Week 4: measure and publish
- [ ] Re-run all 6 faults. Fill the "With safety ECU" column.
- [ ] Plot speed / gap / brake / state over time for 2 faults (e.g. silence, freeze).
- [ ] Measure detection time: fault start → state change, in ms.
- [ ] Short demo video + LinkedIn post with the before/after table.

## Later
- [ ] CARLA: test `sim/carla_bridge.py` on your machine (`python3 -m sim.run_loop --carla`)
- [ ] Switch to CAN-FD frames
- [ ] Phase 2: supervisor with ODD checks
