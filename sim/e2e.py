"""Sender-side E2E protection (simplified, inspired by AUTOSAR E2E Profile 11).

Layout used by every protected message in can/aeb.dbc:
  byte 0        : CRC-8/SAE-J1850
  byte 1, bits 0-3: alive counter, 0..14 (15 is never sent)
CRC input: DataID low byte, DataID high byte, then bytes 1..7.

This is NOT a certified AUTOSAR implementation. The receiver-side check lives in
the C++ safety ECU (ecu/src/e2e.cpp).
"""

COUNTER_MAX = 14  # counter runs 0..14, then wraps to 0

# Data IDs: we simply reuse the CAN IDs. A real project would assign them separately.
DATA_IDS = {0x100: 0x0100, 0x200: 0x0200, 0x210: 0x0210, 0x300: 0x0300}


def crc8_sae_j1850(data: bytes) -> int:
    """CRC-8/SAE-J1850: poly 0x1D, init 0xFF, final XOR 0xFF. Check value for b'123456789' is 0x4B."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def compute_crc(payload: bytes, data_id: int) -> int:
    return crc8_sae_j1850(bytes([data_id & 0xFF, (data_id >> 8) & 0xFF]) + bytes(payload[1:8]))


def protect(payload: bytes, data_id: int, counter: int) -> bytes:
    """Write the counter and CRC into an 8-byte payload and return the protected payload."""
    if len(payload) != 8:
        raise ValueError("payload must be 8 bytes")
    if not 0 <= counter <= COUNTER_MAX:
        raise ValueError("counter must be 0..14")
    data = bytearray(payload)
    data[1] = (data[1] & 0xF0) | counter
    data[0] = compute_crc(data, data_id)
    return bytes(data)


def next_counter(counter: int) -> int:
    return 0 if counter >= COUNTER_MAX else counter + 1


class Protector:
    """Keeps the alive counter for one message and protects each payload."""

    def __init__(self, can_id: int):
        self.data_id = DATA_IDS[can_id]
        self.counter = 0

    def __call__(self, payload: bytes) -> bytes:
        out = protect(payload, self.data_id, self.counter)
        self.counter = next_counter(self.counter)
        return out
