"""Software-in-the-loop tests: every scenario against the REAL C++ safety ECU (libsup_capi.so).

These are the project's safety requirements, checked on every push. Skipped if the
library is not built (cmake -S ecu -B ecu/build && cmake --build ecu/build).
"""
import pytest

from sim import sil
from sim.scenarios import SCENARIOS
from sim.uds_tester import Tester as UdsTester

try:
    sil.CEcu().close()
    HAVE_LIB = True
except (FileNotFoundError, OSError):
    HAVE_LIB = False

pytestmark = pytest.mark.skipif(not HAVE_LIB, reason="libsup_capi.so not built")


@pytest.fixture(scope="module")
def results():
    return {name: (sil.run(spec, protected=False), sil.run(spec, protected=True)) for name, spec in SCENARIOS.items()}


# ---- Safety requirements (protected ECU) ----
@pytest.mark.parametrize("name", list(SCENARIOS))
def test_req1_never_collides(results, name):
    assert not results[name][1].collided


@pytest.mark.parametrize("name", list(SCENARIOS))
def test_req2_never_phantom_brakes(results, name):
    assert not results[name][1].phantom_braking


@pytest.mark.parametrize("name", [n for n, s in SCENARIOS.items() if s.category == "comm"])
def test_req3_comm_faults_reach_safe_state_within_100ms(results, name):
    p = results[name][1]
    assert p.final_state == "SAFE_STOP"
    assert p.detection_ms is not None and p.detection_ms <= 100.0


def test_req4_nominal_has_no_reaction_and_no_dtc(results):
    p = results["nominal"][1]
    assert p.final_state == "NORMAL" and p.reactions == "-" and p.dtcs == []


def test_req5_doer_bug_is_caught_by_supervisor(results):
    p = results["doer_stuck"][1]
    assert "override" in p.reactions and "D30100" in p.dtcs and not p.collided


@pytest.mark.parametrize("name,dtc", [("aeb_silence", "D10102"), ("aeb_corrupt", "D10100"),
                                      ("perception_silence", "D10202"), ("fog", "D20100"),
                                      ("camera_fail", "D20200")])
def test_req6_every_fault_leaves_a_dtc(results, name, dtc):
    assert dtc in results[name][1].dtcs


# ---- The baseline really is dangerous (otherwise the test proves nothing) ----
@pytest.mark.parametrize("name", ["aeb_freeze", "aeb_silence", "doer_stuck"])
def test_baseline_collides(results, name):
    assert results[name][0].collided


def test_baseline_phantom_brakes_on_corruption(results):
    assert results["aeb_corrupt"][0].phantom_braking


# ---- UDS end to end through the C API (same bytes as over ISO-TP) ----
class CApiTransport:
    def __init__(self, ecu):
        self.ecu = ecu

    def request(self, data):
        return self.ecu.uds(data)


def test_uds_tester_against_real_ecu():
    ecu = sil.CEcu()
    tester = UdsTester(CApiTransport(ecu))
    info = tester.info()
    assert info["VIN"] == "AVSUP000000000001"
    assert info["SW version"] == "1.0.0"
    # Run ECU cycles with no input at all -> startup timeouts -> SAFE_STOP + DTCs
    for i in range(40):
        ecu.cycle(i * 0.01)
    assert tester.info()["Safety state"] == "SAFE_STOP"
    dtcs = dict(tester.dtcs())
    assert 0xD10102 in dtcs and dtcs[0xD10102] & 0x08
    snap = tester.snapshot(0xD10102)
    assert snap["safety state"] in ("INIT", "SAFE_STOP")
    tester.clear()
    assert not any(st & 0x08 for _, st in tester.dtcs())
    ecu.close()
