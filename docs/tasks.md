# Interview preparation checklist

The code is complete. Before you show it to anyone, make sure you can answer these without
looking. Each question points to the file that answers it.

## E2E (`ecu/src/e2e.cpp`)
- [ ] Why does a CRC error not update the stored counter?
- [ ] Why `+ 15` before `% 15` in the counter delta?
- [ ] How is a wrong DataID detected although it is never sent?
- [ ] What does `maxDeltaCounter = 3` mean in milliseconds?

## State machine (`ecu/src/safety_state.cpp`)
- [ ] Why are corrupted frames never used, not even "probably correct" ones?
- [ ] Why 50 ms to SAFE_STOP? How far does the car travel in that time?
- [ ] Why is SAFE_STOP latched? Why is reset only allowed at standstill?
- [ ] What does DEGRADED do with the brake, and why not release it?

## Supervisor (`ecu/src/supervisor.cpp`)
- [ ] Why can't E2E catch the `doer_stuck` bug?
- [ ] Derive the required-deceleration formula on paper.
- [ ] Why was the override tolerance (2.5 m/s²) needed? (Hint: nominal scenario.)
- [ ] Why is an override not an MRM, but fog is?

## DEM / UDS (`ecu/src/dem.cpp`, `ecu/src/uds.cpp`)
- [ ] Explain each ISO 14229 status bit the DEM sets.
- [ ] Decode by hand: `59 02 7F D1 01 02 2F`
- [ ] Why does the fault memory survive the ECU reset?

## Testing
- [ ] Explain the difference between the SIL runner and the live CAN loop. Why have both?
- [ ] What would make the safety-requirement tests pass although the system is unsafe? (Hint: the baseline tests.)

## Next practical steps
- [ ] Run everything on your Ubuntu machine, including `uds_tester` against the live ECU.
- [ ] Get CARLA working with `python3 -m sim.run_loop --carla --scenario fog`.
- [ ] Record a 60 s demo video: `aeb_silence` live + `uds_tester dtc`.
- [ ] LinkedIn post: problem → baseline crash → result table → one plot.
