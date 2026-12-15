"""Small UDS diagnostic tester for the safety ECU (ISO-TP on vcan1, request 0x7E0, response 0x7E8).

  python3 -m sim.uds_tester info             # VIN, SW version, state, fault flags, supervisor reasons
  python3 -m sim.uds_tester dtc              # all DTCs with decoded status bits
  python3 -m sim.uds_tester snapshot D10102  # freeze frame of one DTC
  python3 -m sim.uds_tester clear            # 0x14 FFFFFF
  python3 -m sim.uds_tester reset            # extended session + 0x11 01 (only at standstill)
  python3 -m sim.uds_tester raw 22F190       # any request in hex

Needs the kernel ISO-TP module (scripts/setup_vcan.sh loads it) and `pip install can-isotp`.
"""
import argparse
import time

from sim.messages import SAFETY_STATES

DTC_NAMES = {
    0xD10100: "AEB channel: CRC error",
    0xD10101: "AEB channel: counter repeated / sequence error",
    0xD10102: "AEB channel: timeout",
    0xD10200: "Perception channel: CRC error",
    0xD10201: "Perception channel: counter repeated / sequence error",
    0xD10202: "Perception channel: timeout",
    0xD20100: "ODD exit: visibility too low",
    0xD20200: "Camera fault",
    0xD20201: "LiDAR fault",
    0xD30100: "Supervisor override (AEB braked too little)",
}
STATUS_BITS = ["testFailed", "testFailedThisOpCycle", "pending", "confirmed",
               "testNotCompletedSinceClear", "testFailedSinceClear", "testNotCompletedThisOpCycle", "warningIndicator"]
NRC_NAMES = {0x11: "serviceNotSupported", 0x12: "subFunctionNotSupported", 0x13: "incorrectMessageLength",
             0x22: "conditionsNotCorrect", 0x31: "requestOutOfRange", 0x7F: "serviceNotSupportedInActiveSession"}
FAULT_FLAG_NAMES = ["AEB CRC", "AEB repeated", "AEB sequence", "AEB timeout",
                    "perception CRC", "perception sequence", "perception timeout"]
REASON_NAMES = ["override", "ODD visibility", "camera", "lidar", "perception lost"]


class UdsError(Exception):
    pass


class KernelIsoTp:
    """Transport over the Linux kernel ISO-TP socket."""

    def __init__(self, channel="vcan1", txid=0x7E0, rxid=0x7E8, timeout=1.0):
        import isotp
        self.sock = isotp.socket(timeout=timeout)
        self.sock.set_opts(txpad=0xCC)
        self.sock.bind(channel, isotp.Address(rxid=rxid, txid=txid))

    def request(self, data: bytes) -> bytes:
        import socket
        self.sock.send(data)
        try:
            resp = self.sock.recv()
        except (socket.timeout, TimeoutError):
            resp = None
        if resp is None:
            raise UdsError("no response (timeout). Is safety_ecu running with UDS enabled?")
        return bytes(resp)


class Tester:
    def __init__(self, transport):
        self.t = transport

    def call(self, req: bytes) -> bytes:
        resp = self.t.request(req)
        if not resp:
            return resp
        if resp[0] == 0x7F:
            code = resp[2] if len(resp) > 2 else 0
            raise UdsError(f"negative response 0x{code:02X} ({NRC_NAMES.get(code, 'unknown')}) to 0x{req[0]:02X}")
        if resp[0] != req[0] + 0x40:
            raise UdsError(f"unexpected response {resp.hex()}")
        return resp

    def read_did(self, did: int) -> bytes:
        resp = self.call(bytes([0x22, did >> 8, did & 0xFF]))
        return resp[3:]

    def info(self) -> dict:
        state = self.read_did(0x0100)[0]
        flags = self.read_did(0x0101)[0]
        reasons = self.read_did(0x0103)[0]
        ttc = int.from_bytes(self.read_did(0x0104), "big") / 100.0
        return {
            "VIN": self.read_did(0xF190).decode(),
            "SW version": self.read_did(0xF195).decode(),
            "Safety state": SAFETY_STATES.get(state, state),
            "Fault flags": [n for i, n in enumerate(FAULT_FLAG_NAMES) if flags & (1 << i)] or "-",
            "Supervisor reasons": [n for i, n in enumerate(REASON_NAMES) if reasons & (1 << i)] or "-",
            "Supervisor TTC [s]": ttc if ttc < 600 else "no threat",
            "Brake command [%]": self.read_did(0x0102)[0] / 2.0,
            "Vehicle speed [m/s]": int.from_bytes(self.read_did(0x0200), "big") / 100.0,
        }

    def dtcs(self, mask=0xFF):
        resp = self.call(bytes([0x19, 0x02, mask]))
        recs = resp[3:]
        out = []
        for i in range(0, len(recs) - 3, 4):
            dtc = int.from_bytes(recs[i:i + 3], "big")
            out.append((dtc, recs[i + 3]))
        return out

    def snapshot(self, dtc: int) -> dict:
        resp = self.call(bytes([0x19, 0x04, dtc >> 16, (dtc >> 8) & 0xFF, dtc & 0xFF, 0x01]))
        snap = {"DTC": f"{dtc:06X}", "status": f"0x{resp[5]:02X} ({decode_status(resp[5])})"}
        if len(resp) > 6:
            body = resp[8:]
            speed = int.from_bytes(body[2:4], "big") / 100.0
            t_ms = int.from_bytes(body[6:10], "big")
            state = body[12]
            snap.update({"vehicle speed [m/s]": speed, "time [s]": t_ms / 1000.0,
                         "safety state": SAFETY_STATES.get(state, state)})
        return snap

    def clear(self):
        self.call(bytes([0x14, 0xFF, 0xFF, 0xFF]))

    def reset(self):
        self.call(bytes([0x10, 0x03]))
        self.call(bytes([0x11, 0x01]))


def decode_status(status: int) -> str:
    return ", ".join(name for i, name in enumerate(STATUS_BITS) if status & (1 << i)) or "-"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["info", "dtc", "snapshot", "clear", "reset", "raw"])
    ap.add_argument("arg", nargs="?", help="DTC for snapshot (hex), request for raw (hex)")
    ap.add_argument("--channel", default="vcan1")
    ap.add_argument("--watch", type=float, metavar="SEC", help="repeat 'info' every SEC seconds")
    args = ap.parse_args()

    tester = Tester(KernelIsoTp(args.channel))
    try:
        if args.command == "info":
            while True:
                for k, v in tester.info().items():
                    print(f"  {k:22s} {v}")
                if not args.watch:
                    break
                time.sleep(args.watch)
                print()
        elif args.command == "dtc":
            rows = tester.dtcs()
            active = [(d, s) for d, s in rows if s & 0x2C]  # pending, confirmed or failed since clear
            if not active:
                print("  no DTCs")
            for dtc, st in active:
                print(f"  {dtc:06X}  {DTC_NAMES.get(dtc, '?'):55s} status 0x{st:02X}: {decode_status(st)}")
        elif args.command == "snapshot":
            for k, v in tester.snapshot(int(args.arg, 16)).items():
                print(f"  {k:22s} {v}")
        elif args.command == "clear":
            tester.clear()
            print("  DTCs cleared")
        elif args.command == "reset":
            tester.reset()
            print("  ECU reset (SAFE_STOP released, fault memory kept)")
        elif args.command == "raw":
            print("  ", tester.t.request(bytes.fromhex(args.arg)).hex(" "))
    except UdsError as e:
        raise SystemExit(f"error: {e}")


if __name__ == "__main__":
    main()
