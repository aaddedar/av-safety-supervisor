from sim import e2e, messages
from sim.aeb import AEB, TTC_NONE, time_to_collision
from sim.scenarios import FAULT_START, SCENARIOS
from sim.fault_injector import FaultModel
from sim.plant import Plant, Scenario
from sim.run_loop import run_direct


# ---- E2E sender ----
def test_crc_check_value():
    assert e2e.crc8_sae_j1850(b"123456789") == 0x4B


def test_perception_encoding_roundtrip():
    data = e2e.protect(messages.encode_perception(True, 25.0, 5.0, 100.0, True, False), 0x210, 2)
    d = messages.PERCEPTION.decode(data)
    assert d["LeadValid"] == 1 and d["CameraOk"] == 1 and d["LidarOk"] == 0
    assert d["LeadDistance"] == 25.0 and d["RelSpeed"] == 5.0 and d["Visibility"] == 100
    assert data[0] == e2e.compute_crc(data, 0x210)


def test_cross_language_vector():
    # Same bytes are checked in ecu/tests/test_crc8.cpp
    frame = e2e.protect(messages.encode_aeb_request(50, True, 1.5), 0x100, 3)
    assert frame.hex() == "ac13649600000000"


def test_counter_wraps_and_skips_15():
    prot = e2e.Protector(0x100)
    counters = [prot(bytes(8))[1] & 0x0F for _ in range(16)]
    assert counters[:15] == list(range(15))
    assert counters[15] == 0
    assert 15 not in counters


# ---- Plant + AEB ----
def test_no_braking_crashes():
    p = Plant()
    while not p.done:
        p.step(0.0)
    assert p.collided


def test_aeb_alone_avoids_crash():
    result = run_direct(Plant())
    assert not result["collided"]
    assert result["min_gap"] > 0.5


def test_ttc():
    assert time_to_collision(20.0, 20.0, 10.0) == 2.0
    assert time_to_collision(20.0, 10.0, 20.0) == TTC_NONE


def test_aeb_full_brake_when_close():
    brake, active, _ = AEB().update(gap=5.0, ego_speed=20.0, lead_speed=10.0)
    assert brake == 100.0 and active


def test_aeb_quiet_without_threat():
    brake, active, _ = AEB().update(gap=40.0, ego_speed=20.0, lead_speed=20.0)
    assert brake == 0.0 and not active


def test_aeb_ignores_undetected_lead():
    brake, _, _ = AEB().update(gap=5.0, ego_speed=20.0, lead_speed=10.0, lead_valid=False)
    assert brake == 0.0


def test_aeb_stuck_bug_outputs_zero():
    aeb = AEB(stuck_from=1.0)
    assert aeb.update(5.0, 20.0, 10.0, t=0.5)[0] == 100.0
    assert aeb.update(5.0, 20.0, 10.0, t=1.5)[0] == 0.0


def test_fog_hides_far_lead():
    p = Plant(SCENARIOS["fog"].scenario())
    assert p.lead_valid
    while p.t < FAULT_START + 0.01:
        p.step(0.0)
    assert p.visibility == 30.0 and not p.lead_valid  # lead 40 m ahead, only 30 m visible


# ---- Fault model ----
def test_fault_only_inside_window():
    m = FaultModel("silence", start=1.0, duration=1.0)
    assert m.apply(b"a" * 8, 0.5) == [(0.5, b"a" * 8)]
    assert m.apply(b"a" * 8, 1.5) == []
    assert m.apply(b"a" * 8, 2.5) == [(2.5, b"a" * 8)]


def test_freeze_repeats_last_good_frame():
    m = FaultModel("freeze", start=1.0)
    m.apply(b"old_good", 0.9)
    assert m.apply(b"new_data", 1.1) == [(1.1, b"old_good")]


def test_corrupt_breaks_crc():
    good = e2e.protect(messages.encode_aeb_request(50, True, 1.5), 0x100, 3)
    [(_, bad)] = FaultModel("corrupt", start=0.0).apply(good, 0.1)
    assert bad != good
    assert bad[0] != e2e.compute_crc(bad, 0x100)


def test_delay_shifts_release_time():
    [(release, _)] = FaultModel("delay", start=0.0, delay_ms=200).apply(b"x" * 8, 1.0)
    assert abs(release - 1.2) < 1e-9
