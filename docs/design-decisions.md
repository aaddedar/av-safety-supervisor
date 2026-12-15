# Design decisions

Every threshold in the safety ECU, with the reason and the alternative that was rejected.
Values live in `SafetyConfig`, `SupervisorConfig` and `EcuConfig` (C++ headers).

## System context
- Cycle time: 10 ms for AEB request, perception and actuation. At 20 m/s the car moves 0.2 m per cycle.
- Two hazards pull in opposite directions:
  1. **Missed braking**: an old or wrong request is used, the car does not brake → rear-end collision.
  2. **Phantom braking**: the car brakes without reason → risk from following traffic, loss of trust.
- Safe state: a **controlled stop** (minimal risk maneuver). For a driver-assist AEB the safe state would
  instead be "AEB off + warn the driver"; this project assumes an automated vehicle with no driver fallback.

## Architecture
| Decision | Reason | Rejected |
|---|---|---|
| Doer / checker split | A bug in the AEB (valid messages, wrong content) cannot be detected by E2E. Only an independent check of the *situation* can catch it. | Only E2E: catches transport faults, not logic faults. |
| Arbitration = max(brake) | Braking harder is the safe direction for a longitudinal function. | Supervisor replaces AEB output: would also remove correct AEB braking. |
| Platform-independent core (`SafetyEcu`) | Same code in unit tests, SIL and the CAN process; portable to a microcontroller. | Logic inside `main.cpp`: untestable without a bus. |

## E2E checker
| Question | Decision | Reason |
|---|---|---|
| Counter range | 0..14, 15 never sent | Follows the Profile 11 idea; a received 15 is invalid even with a correct CRC. |
| `maxDeltaCounter` | 3 | Accepts up to 2 lost frames (20 ms old data) as still fresh. Larger jumps mean the data may be stale. |
| CRC error updates the stored counter? | **No** | The counter bits of a corrupted frame may be corrupted too. Using them as reference would turn the next good frame into a false sequence error. |
| Short frame | CrcError | Without all 8 bytes neither CRC nor counter can be checked. |
| DataID in CRC, not on the bus | Yes | A frame meant for another message fails the CRC check, without costing bandwidth. |

## Communication state machine (AEB channel)
| Question | Decision | Reason |
|---|---|---|
| Trusted statuses | Ok, OkSomeLost, Initial | Fresh, uncorrupted data. |
| Data of untrusted frames | **Never used** | This is what prevents phantom braking from corrupted frames. |
| Timeout → DEGRADED | 30 ms (3 cycles) | One lost frame is normal; three in a row is not. |
| Timeout → SAFE_STOP | 50 ms (5 cycles) | 1 m of travel at 20 m/s without a valid command is the limit chosen here. |
| Bad frames → DEGRADED / SAFE_STOP | 2 / 5 in a row | Same time budget as the timeouts, for frames that arrive but are invalid. |
| Brake in DEGRADED | Hold the highest trusted request | Never release a brake that was applied; don't invent new braking either. |
| Brake in SAFE_STOP | max(50 %, last trusted request) | 50 % ≈ 4.5 m/s²: firm but controlled stop. Never weaker than what the AEB last asked for. |
| Leave SAFE_STOP | Only by ECU reset (UDS 0x11), only at standstill | A system that oscillates between NORMAL and SAFE_STOP is worse than one that stays stopped. |
| DEGRADED → NORMAL | 10 good frames (100 ms) in a row | Hysteresis against flickering. |
| Startup | INIT, no braking; SAFE_STOP if no valid frame within 200 ms | The ECU must not stay silently in INIT if the AEB never starts. |

## Supervisor (checker)
| Question | Decision | Reason |
|---|---|---|
| Required deceleration | closing² / (2 · (gap − 2 m)) + estimated lead deceleration | Cancels the closing speed before the 2 m standstill gap, while the lead keeps braking. |
| Lead deceleration | From the lead speed (ego speed − closing speed), low-pass α = 0.2 | Without it the check underestimates the danger when the lead brakes. Filter trades lag for noise. |
| Override condition | TTC < 3 s **and** required > commanded + 2.5 m/s² | Tuned in SIL: without the tolerance the checker overrode a *healthy* AEB in the nominal case (it ramps up over time). With it: no false override, bug still caught with 7.7 m to spare. |
| Override level | required / max · 100 % + 10 % | Margin for model error. |
| ODD: visibility | < 60 m for 100 ms → MRM | At 20 m/s a 60 m view gives 3 s of preview. Debounce against single noisy values. |
| Camera or LiDAR failure | → MRM after 100 ms | Simplification: one failed sensor already ends automated driving. (Future: degraded mode with reduced speed.) |
| Perception channel lost | timeout 100 ms or 5 bad frames → MRM | Without trusted perception the checker is blind and cannot guarantee anything. |
| Override is not an MRM | Yes | The system is still in its ODD; the checker corrects one decision and keeps the vehicle available. |

## DEM / UDS
| Question | Decision | Reason |
|---|---|---|
| Debouncing | Counter-based, ±1, thresholds ±3 | Simple, deterministic, standard AUTOSAR approach. |
| Confirmation | After 1 qualified failure | Simplification; real systems often need several operation cycles. |
| Snapshot | At the first qualified failure since clear | The first occurrence tells most about the cause. |
| DTC numbers | Project-specific `0xD1xxxx` (comm), `0xD2xxxx` (ODD/sensors), `0xD3xxxx` (supervisor) | Not real OEM codes. |
| ECU reset | Extended session + standstill | Releasing SAFE_STOP while moving would be unsafe. |
| Fault memory on reset | Kept | Diagnostics must survive the reset that clears the fault reaction. |

## Known weaknesses
- The lead-deceleration estimate is noisy (visible as brake ripple in `doer_stuck`). A Kalman filter would be the next step.
- `aeb_drop` at 50 % loss leads to SAFE_STOP. Conservative; a real system might tolerate this with a longer timeout.
- `aeb_delay`: the baseline survives a 200 ms delay in this scene, but the ECU still stops. Defensible (stale commands are a hazard in tighter scenes), but it costs availability.
