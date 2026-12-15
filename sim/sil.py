"""Deterministic software-in-the-loop (SIL) runner.

Runs every scenario against the REAL C++ safety ECU (ecu/build/libsup_capi.so, via ctypes),
with no CAN bus and no real-time waiting: 15 s of driving take well under a second.
Each scenario runs twice:
  baseline   : a pass-through ECU that forwards whatever brake value arrives (no protection)
  protected  : the C++ safety ECU (E2E, state machine, supervisor, DEM)

Usage:
  python3 -m sim.sil                      # all scenarios, table on screen
  python3 -m sim.sil --report reports     # + markdown report, CSV logs and plots
  python3 -m sim.sil --scenario fog
"""
import argparse
import csv
import ctypes
import heapq
import os
from dataclasses import dataclass, field
from pathlib import Path

from sim import e2e, messages
from sim.aeb import AEB
from sim.fault_injector import FaultModel
from sim.plant import Plant
from sim.scenarios import FAULT_START, SCENARIOS, FaultSpec

CYCLE = 0.01
ROOT = Path(__file__).resolve().parent.parent
DEFAULT_LIB = ROOT / "ecu" / "build" / "libsup_capi.so"
STATE_NAMES = {0: "INIT", 1: "NORMAL", 2: "DEGRADED", 3: "SAFE_STOP"}


class CEcu:
    """ctypes wrapper around the C API in ecu/src/c_api.cpp."""

    def __init__(self, lib_path=None):
        path = Path(lib_path or os.environ.get("SUP_LIB", DEFAULT_LIB))
        if not path.exists():
            raise FileNotFoundError(f"{path} not found. Build it: cmake -S ecu -B ecu/build && cmake --build ecu/build")
        lib = ctypes.CDLL(str(path))
        lib.sup_create.restype = ctypes.c_void_p
        lib.sup_destroy.argtypes = [ctypes.c_void_p]
        lib.sup_on_frame.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_double]
        lib.sup_cycle.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_char_p]
        lib.sup_uds.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p, ctypes.c_size_t]
        lib.sup_uds.restype = ctypes.c_size_t
        self._lib = lib
        self._h = lib.sup_create()

    def on_frame(self, can_id: int, data: bytes, t: float):
        self._lib.sup_on_frame(self._h, can_id, data, len(data), t)

    def cycle(self, t: float) -> bytes:
        buf = ctypes.create_string_buffer(8)
        self._lib.sup_cycle(self._h, t, buf)
        return buf.raw

    def uds(self, request: bytes) -> bytes:
        buf = ctypes.create_string_buffer(4096)
        n = self._lib.sup_uds(self._h, request, len(request), buf, len(buf))
        return buf.raw[:n]

    def close(self):
        if self._h:
            self._lib.sup_destroy(self._h)
            self._h = None

    def __del__(self):
        self.close()


@dataclass
class Result:
    scenario: str
    mode: str
    collided: bool
    min_gap: float
    final_speed: float
    t_end: float
    phantom_braking: bool          # braked in normal operation although nothing asked for it
    detection_ms: float = None     # fault start -> first safety reaction
    final_state: str = "-"
    reactions: str = "-"
    dtcs: list = field(default_factory=list)
    rows: list = field(default_factory=list)


def _reactions(act) -> str:
    out = []
    if act["SupervisorOverride"]:
        out.append("override")
    if act["OddExit"]:
        out.append("ODD exit")
    if act["SensorFault"]:
        out.append("sensor/perception fault")
    return ", ".join(out)


def run(spec: FaultSpec, protected: bool, lib_path=None) -> Result:
    plant = Plant(spec.scenario(), dt=CYCLE)
    aeb = AEB(stuck_from=FAULT_START if spec.doer_stuck else None)
    prot_aeb = e2e.Protector(messages.AEB_REQ.frame_id)
    prot_perc = e2e.Protector(messages.PERCEPTION.frame_id)
    prot_veh = e2e.Protector(messages.VEH_STATE.frame_id)
    faults = {
        "aeb": FaultModel(spec.comm_fault if spec.target == "aeb" else "none", start=FAULT_START),
        "perception": FaultModel(spec.comm_fault if spec.target == "perception" else "none", start=FAULT_START),
    }
    ecu = CEcu(lib_path) if protected else None

    queue, seq = [], 0
    brake_cmd, state, flags = 0.0, 0, 0
    min_gap, phantom, detection = plant.gap, False, None
    reactions_seen = set()
    rows = []

    while not plant.done:
        t = plant.t
        brake_req, active, ttc = aeb.update(plant.gap, plant.ego_speed, plant.lead_speed, plant.lead_valid, t)

        frames = [
            ("aeb", messages.AEB_REQ.frame_id, prot_aeb(messages.encode_aeb_request(brake_req, active, ttc))),
            ("perception", messages.PERCEPTION.frame_id, prot_perc(messages.encode_perception(
                plant.lead_valid, plant.gap, plant.ego_speed - plant.lead_speed,
                plant.visibility, plant.camera_ok, plant.lidar_ok))),
        ]
        for channel, can_id, data in frames:
            for release, out in faults[channel].apply(data, t):
                heapq.heappush(queue, (release, seq, can_id, out))
                seq += 1
        veh = prot_veh(messages.encode_vehicle_state(plant.ego_speed, plant.ego_accel))

        # Deliver every frame that is due.
        while queue and queue[0][0] <= t + 1e-9:
            _, _, can_id, data = heapq.heappop(queue)
            if protected:
                ecu.on_frame(can_id, data, t)
            elif can_id == messages.AEB_REQ.frame_id:
                brake_cmd = messages.AEB_REQ.decode(data)["BrakeRequest"]  # trusts anything
        if protected:
            ecu.on_frame(messages.VEH_STATE.frame_id, veh, t)
            act = messages.decode_brake_actuation(ecu.cycle(t + 0.005))
            brake_cmd, state, flags = act["BrakeCmd"], act["SafetyState"], act["FaultFlags"]
            r = _reactions(act)
            if r:
                reactions_seen.update(r.split(", "))
            reacting = state in (2, 3) or act["SupervisorOverride"]
            # A software bug in the doer is invisible until it matters: measure from the emergency.
            ref = plant.sc.lead_brake_time if spec.category == "doer" else FAULT_START
            if detection is None and t >= ref and reacting and spec.category != "none":
                detection = (t + 0.005 - ref) * 1000.0
            if state == 1 and not act["SupervisorOverride"] and brake_cmd > brake_req + 0.5:
                phantom = True
        elif brake_cmd > brake_req + 0.5 and plant.ego_speed > 0 and t < plant.sc.lead_brake_time:
            phantom = True  # baseline: brakes before any threat, although the AEB asked for less

        plant.step(brake_cmd)
        min_gap = min(min_gap, plant.gap)
        rows.append([round(plant.t, 3), round(plant.ego_speed, 3), round(plant.lead_speed, 3), round(plant.gap, 3),
                     brake_req, brake_cmd, state, flags, round(plant.visibility, 1)])

    res = Result(spec.name, "protected" if protected else "baseline", plant.collided, min_gap,
                 plant.ego_speed, plant.t, phantom, detection, rows=rows)
    if protected:
        res.final_state = STATE_NAMES.get(state, "?")
        res.reactions = ", ".join(sorted(reactions_seen)) or "-"
        res.dtcs = read_dtcs(ecu)
        ecu.close()
    return res


def read_dtcs(ecu: CEcu, mask: int = 0x08):
    """UDS 0x19 0x02: confirmed DTCs as hex strings."""
    resp = ecu.uds(bytes([0x19, 0x02, mask]))
    if len(resp) < 3 or resp[0] != 0x59:
        return []
    recs = resp[3:]
    return [f"{recs[i]:02X}{recs[i + 1]:02X}{recs[i + 2]:02X}" for i in range(0, len(recs) - 3, 4)]


# ---------------- reporting ----------------

def _verdict(r: Result) -> str:
    if r.collided:
        return "❌ collision"
    if r.phantom_braking:
        return "⚠️ phantom braking"
    return f"✅ safe (gap {r.min_gap:.1f} m)"


def table(results) -> str:
    by = {}
    for r in results:
        by.setdefault(r.scenario, {})[r.mode] = r
    lines = ["| Scenario | Fault (from t=2 s) | Baseline | Safety ECU | Reaction | Reaction time* | DTCs |",
             "|---|---|---|---|---|---|---|"]
    for name, modes in by.items():
        b, p = modes.get("baseline"), modes.get("protected")
        det = f"{p.detection_ms:.0f} ms" if p and p.detection_ms is not None else "-"
        reaction = f"{p.final_state}; {p.reactions}" if p else "-"
        lines.append(f"| `{name}` | {SCENARIOS[name].description} | {_verdict(b) if b else '-'} | "
                     f"{_verdict(p) if p else '-'} | {reaction} | {det} | {' '.join(p.dtcs) if p else '-'} |")
    lines.append("")
    lines.append("*From fault start; for `doer_stuck` from the emergency (t=3 s), because the bug is invisible before.")
    return "\n".join(lines)


def write_report(results, out_dir: Path, plots: bool = True):
    out_dir.mkdir(parents=True, exist_ok=True)
    for r in results:
        with open(out_dir / f"{r.scenario}_{r.mode}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "ego_speed", "lead_speed", "gap", "brake_req", "brake_cmd", "state", "fault_flags", "visibility"])
            w.writerows(r.rows)
    md = ["# SIL results", "", "Generated by `python3 -m sim.sil --report`. Same C++ code as the CAN ECU.", "",
          table(results), ""]
    if plots:
        md += ["## Plots", ""]
        for name in dict.fromkeys(r.scenario for r in results):
            png = _plot(name, [r for r in results if r.scenario == name], out_dir)
            if png:
                md += [f"### `{name}`", f"![{name}]({png.name})", ""]
    (out_dir / "results.md").write_text("\n".join(md))
    return out_dir / "results.md"


def _plot(name, runs, out_dir: Path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    fig, axes = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
    styles = {"baseline": ("#9e9e9e", "--"), "protected": ("#1565c0", "-")}
    for r in runs:
        color, ls = styles[r.mode]
        t = [row[0] for row in r.rows]
        axes[0].plot(t, [row[3] for row in r.rows], color=color, ls=ls, label=r.mode)
        axes[1].plot(t, [row[1] for row in r.rows], color=color, ls=ls, label=r.mode)
        axes[2].plot(t, [row[5] for row in r.rows], color=color, ls=ls, label=f"{r.mode} brake cmd")
        if r.mode == "protected":
            axes[2].step(t, [row[6] * 25 for row in r.rows], color="#e65100", lw=1, where="post",
                         label="safety state (25=NORMAL … 75=SAFE_STOP)")
    for ax, label in zip(axes, ["gap [m]", "ego speed [m/s]", "brake [%]"]):
        ax.set_ylabel(label)
        ax.axvline(FAULT_START, color="#c62828", lw=0.8, ls=":")
        ax.grid(alpha=0.3)
    axes[0].axhline(0, color="black", lw=0.8)
    axes[0].set_title(f"{name}: {SCENARIOS[name].description}  (red line = fault start)", fontsize=10)
    axes[0].legend(fontsize=8)
    axes[2].legend(fontsize=7, loc="upper right")
    axes[2].set_xlabel("time [s]")
    fig.tight_layout()
    png = out_dir / f"{name}.png"
    fig.savefig(png, dpi=110)
    plt.close(fig)
    return png


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", action="append", help="run only these scenarios (repeatable)")
    ap.add_argument("--report", metavar="DIR", help="write results.md, CSV logs and plots to DIR")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--lib", help="path to libsup_capi.so")
    args = ap.parse_args()

    names = args.scenario or list(SCENARIOS)
    results = []
    for name in names:
        spec = SCENARIOS[name]
        results.append(run(spec, protected=False))
        results.append(run(spec, protected=True, lib_path=args.lib))
    print(table(results))
    if args.report:
        path = write_report(results, Path(args.report), plots=not args.no_plots)
        print(f"\nreport: {path}")
    # Exit code for CI: the safety ECU must never collide or phantom-brake.
    bad = [r for r in results if r.mode == "protected" and (r.collided or r.phantom_braking)]
    if bad:
        print("\nFAILED:", ", ".join(r.scenario for r in bad))
        raise SystemExit(1)


if __name__ == "__main__":
    main()
