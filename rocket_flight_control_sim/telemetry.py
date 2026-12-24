"""Telemetry packet framing with CRC-16 error detection.

Wire format (big-endian, fixed size):

    [0xAA 0x55] sync header
    seq         uint16   sequence number (wraps at 65536)
    t_ms        uint32   milliseconds since start
    h           float32  altitude [m]
    vz          float32  vertical velocity [m/s]
    theta       float32  attitude [rad]
    battery_v   float32  battery voltage [V]
    motor_temp  float32  motor temperature [deg C]
    mode        uint8    fault-monitor mode (0/1/2)
    crc16       uint16   CRC-16/CCITT-FALSE over everything before it

A receiver that gets a packet whose CRC does not match must discard
it: the data may be corrupt and acting on corrupt telemetry is worse
than acting on slightly old telemetry.  Sequence numbers let the
receiver count dropped packets.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

SYNC = b"\xaa\x55"
_BODY = struct.Struct(">HIfffffB")   # seq, t_ms, h, vz, theta, batt, temp, mode
PACKET_SIZE = len(SYNC) + _BODY.size + 2  # + CRC16


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection."""
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass
class TelemetryPacket:
    seq: int
    t_ms: int
    h: float
    vz: float
    theta: float
    battery_v: float
    motor_temp_c: float
    mode: int


def encode_packet(pkt: TelemetryPacket) -> bytes:
    body = _BODY.pack(pkt.seq & 0xFFFF, pkt.t_ms & 0xFFFFFFFF,
                      pkt.h, pkt.vz, pkt.theta,
                      pkt.battery_v, pkt.motor_temp_c, pkt.mode & 0xFF)
    frame = SYNC + body
    return frame + struct.pack(">H", crc16_ccitt(frame))


def decode_packet(frame: bytes) -> TelemetryPacket | None:
    """Decode a frame, or return None if it is corrupt/truncated."""
    if len(frame) != PACKET_SIZE:
        return None
    if frame[:2] != SYNC:
        return None
    expected_crc = struct.unpack(">H", frame[-2:])[0]
    if crc16_ccitt(frame[:-2]) != expected_crc:
        return None
    seq, t_ms, h, vz, theta, batt, temp, mode = _BODY.unpack(
        frame[2:-2])
    return TelemetryPacket(seq=seq, t_ms=t_ms, h=h, vz=vz, theta=theta,
                           battery_v=batt, motor_temp_c=temp, mode=mode)


class TelemetryReceiver:
    """Counts received / dropped / corrupt packets by sequence number."""

    def __init__(self) -> None:
        self.received = 0
        self.corrupt = 0
        self.dropped = 0
        self._last_seq: int | None = None
        self.last_packet: TelemetryPacket | None = None

    def receive(self, frame: bytes) -> TelemetryPacket | None:
        pkt = decode_packet(frame)
        if pkt is None:
            self.corrupt += 1
            return None
        if self._last_seq is not None:
            gap = (pkt.seq - self._last_seq - 1) & 0xFFFF
            # A huge gap means a restart/wrap ambiguity, not 65k drops.
            if gap < 1000:
                self.dropped += gap
        self._last_seq = pkt.seq
        self.received += 1
        self.last_packet = pkt
        return pkt
