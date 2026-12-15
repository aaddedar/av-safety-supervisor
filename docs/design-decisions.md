# Design decisions

Fill each section **before** you implement it. Format: decision, reason, what you rejected and why.
Interviewers will ask exactly these questions.

## System context
- Cycle time: 10 ms (AEB request, actuation).
- Hazards to avoid:
  1. **Missed braking**: ECU uses an old or wrong request and doesn't brake → rear-end collision.
  2. **Phantom braking**: ECU brakes without a reason → risk from following traffic.
- Which hazard is worse here, and how does that change your design? _your answer_

## E2E checker (task A)
| Question | Decision | Reason |
|---|---|---|
| Max allowed counter jump (`maxDeltaCounter`) | 3 | _why? relate to 10 ms cycle_ |
| Does a CRC error update the stored counter? | | |
| Short / wrong-length frame | CrcError | _agree?_ |

## Safety state machine (task B)
| Question | Decision | Reason |
|---|---|---|
| Timeout without a valid frame | _e.g. 50 ms?_ | _how far does the car travel in that time at 20 m/s?_ |
| Bad frames in a row before DEGRADED | | |
| Bad frames in a row before SAFE_STOP | | |
| Brake command in DEGRADED | | _hold last valid? minimum level?_ |
| Brake command / deceleration in SAFE_STOP | | _comfort vs. safety_ |
| Can SAFE_STOP be left? When? | | |
| Startup: what is sent in INIT? | | |

## Rejected alternatives
- _e.g. "Considered braking 100 % on every CRC error: rejected because one corrupted frame would cause phantom braking."_

## Known limitations
- Simplified E2E, not AUTOSAR-certified.
- Plant model is 1-D, no tyre or road friction model.
- _add yours_
