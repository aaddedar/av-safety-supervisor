"""Encode/decode helpers on top of the DBC file."""
from pathlib import Path

import cantools

DBC_PATH = Path(__file__).resolve().parent.parent / "can" / "aeb.dbc"
DB = cantools.database.load_file(str(DBC_PATH))

AEB_REQ = DB.get_message_by_name("AEB_BrakeRequest")
VEH_STATE = DB.get_message_by_name("VehicleState")
PERCEPTION = DB.get_message_by_name("PerceptionStatus")
BRAKE_ACT = DB.get_message_by_name("Brake_Actuation")

SAFETY_STATES = {0: "INIT", 1: "NORMAL", 2: "DEGRADED", 3: "SAFE_STOP"}


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


def encode_aeb_request(brake_pct: float, active: bool, ttc: float) -> bytes:
    """Unprotected payload (CRC and counter are 0). Pass it through e2e.Protector before sending."""
    return AEB_REQ.encode({
        "CRC": 0, "Counter": 0,
        "AEB_Active": int(active),
        "BrakeRequest": round(_clamp(brake_pct, 0, 100) * 2) / 2,
        "TTC": round(_clamp(ttc, 0, 655.35), 2),
    })


def encode_vehicle_state(speed: float, accel: float) -> bytes:
    return VEH_STATE.encode({
        "CRC": 0, "Counter": 0,
        "Speed": round(_clamp(speed, 0, 655.35), 2),
        "Accel": round(_clamp(accel, -327.68, 327.67), 2),
    })


def encode_perception(lead_valid: bool, lead_distance: float, rel_speed: float,
                      visibility: float, camera_ok: bool = True, lidar_ok: bool = True) -> bytes:
    """rel_speed: closing speed, positive = ego approaching the lead vehicle."""
    return PERCEPTION.encode({
        "CRC": 0, "Counter": 0,
        "LeadValid": int(lead_valid), "CameraOk": int(camera_ok), "LidarOk": int(lidar_ok),
        "LeadDistance": round(_clamp(lead_distance, 0, 655.35), 2),
        "RelSpeed": round(_clamp(rel_speed, -327.68, 327.67), 2),
        "Visibility": int(_clamp(visibility, 0, 510) // 2) * 2,
    })


def decode_brake_actuation(data: bytes) -> dict:
    return BRAKE_ACT.decode(data, decode_choices=False)
