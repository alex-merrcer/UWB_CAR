from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple


@dataclass
class CanFrame:
    can_id: int
    data: bytes


class CanFrameCodec:
    DISTANCE_FRAME_ID = 0x100
    POSE_FRAME_ID = 0x101

    @staticmethod
    def _pack_i16(value: int) -> bytes:
        if value > 32767:
            value = 32767
        if value < -32768:
            value = -32768
        return int(value).to_bytes(2, byteorder="big", signed=True)

    @classmethod
    def encode_distance_frame(cls, distances_mm: Sequence[Optional[int]]) -> CanFrame:
        payload = bytearray()
        for index in range(4):
            value = -1 if index >= len(distances_mm) or distances_mm[index] is None else int(distances_mm[index])
            payload.extend(cls._pack_i16(value))
        return CanFrame(cls.DISTANCE_FRAME_ID, bytes(payload))

    @classmethod
    def encode_pose_frame(
        cls,
        tag_addr: int,
        valid_mask: int,
        x_m: float,
        y_m: float,
        solve_ok: bool,
        seq: int,
    ) -> CanFrame:
        x_cm = int(round(x_m * 100.0))
        y_cm = int(round(y_m * 100.0))
        payload = bytearray()
        payload.append(tag_addr & 0xFF)
        payload.append(valid_mask & 0xFF)
        payload.extend(cls._pack_i16(x_cm))
        payload.extend(cls._pack_i16(y_cm))
        payload.append(0x01 if solve_ok else 0x00)
        payload.append(seq & 0xFF)
        return CanFrame(cls.POSE_FRAME_ID, bytes(payload))

    @staticmethod
    def decode_distance_frame(frame: CanFrame) -> Tuple[int, int, int, int]:
        return tuple(int.from_bytes(frame.data[index:index + 2], "big", signed=True) for index in range(0, 8, 2))

    @staticmethod
    def decode_pose_frame(frame: CanFrame) -> Tuple[int, int, float, float, bool, int]:
        tag_addr = frame.data[0]
        valid_mask = frame.data[1]
        x_cm = int.from_bytes(frame.data[2:4], "big", signed=True)
        y_cm = int.from_bytes(frame.data[4:6], "big", signed=True)
        solve_ok = (frame.data[6] & 0x01) != 0
        seq = frame.data[7]
        return tag_addr, valid_mask, x_cm / 100.0, y_cm / 100.0, solve_ok, seq
