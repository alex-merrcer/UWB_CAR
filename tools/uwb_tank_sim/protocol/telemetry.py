from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, Optional, Tuple, Union


@dataclass
class TelemetryAck:
    command: int
    result: int


@dataclass
class TelemetryState:
    now_ms: int
    nav_state: int
    calibration_mode: bool
    route_active: bool
    route_index: int
    route_count: int
    valid_mask: int
    solve_ok: bool
    safety_mask: int
    pose_flags: int


@dataclass
class TelemetryMotion:
    x_m: float
    y_m: float
    yaw_deg: float
    target_x_m: float
    target_y_m: float
    distance_error_m: float
    heading_error_deg: float
    left_speed_mps: float
    right_speed_mps: float
    left_drive_steps_s: float
    right_drive_steps_s: float
    enabled: bool
    rotating_only: bool
    left_reverse: bool
    right_reverse: bool


class TelemetryCodec:
    RX_HEADER = 0x55
    TX_HEADER = 0x5A

    CMD_PING = 0x01
    CMD_STATUS_ONCE = 0x02
    CMD_CAL_MODE = 0x10
    CMD_ZERO_IMU = 0x11
    CMD_RESET_ENCODER = 0x12
    CMD_MANUAL_DRIVE = 0x13
    CMD_SET_GEOMETRY = 0x14
    CMD_SET_ENCODER_INV = 0x15
    CMD_SET_WHEEL_PI = 0x16

    RSP_ACK = 0x81
    RSP_STATE = 0x82
    RSP_MOTION = 0x83

    @staticmethod
    def _checksum(data: bytes) -> int:
        return sum(data) & 0xFF

    @classmethod
    def _wrap(cls, header: int, command: int, payload: bytes) -> bytes:
        body = bytes([header, len(payload) + 1, command]) + payload
        return body + bytes([cls._checksum(body)])

    @staticmethod
    def _pack_i16(value: int) -> bytes:
        if value > 32767:
            value = 32767
        if value < -32768:
            value = -32768
        return int(value).to_bytes(2, "big", signed=True)

    @staticmethod
    def _unpack_i16(data: bytes) -> int:
        return int.from_bytes(data, "big", signed=True)

    @classmethod
    def encode_ping(cls) -> bytes:
        return cls._wrap(cls.RX_HEADER, cls.CMD_PING, b"")

    @classmethod
    def encode_status_once(cls) -> bytes:
        return cls._wrap(cls.RX_HEADER, cls.CMD_STATUS_ONCE, b"")

    @classmethod
    def encode_calibration_mode(cls, enabled: bool) -> bytes:
        return cls._wrap(cls.RX_HEADER, cls.CMD_CAL_MODE, bytes([1 if enabled else 0]))

    @classmethod
    def encode_zero_imu(cls) -> bytes:
        return cls._wrap(cls.RX_HEADER, cls.CMD_ZERO_IMU, b"")

    @classmethod
    def encode_reset_encoder(cls) -> bytes:
        return cls._wrap(cls.RX_HEADER, cls.CMD_RESET_ENCODER, b"")

    @classmethod
    def encode_manual_drive(cls, linear_mps: float, angular_rps: float, hold_ms: int = 500) -> bytes:
        payload = (
            cls._pack_i16(int(round(linear_mps * 1000.0)))
            + cls._pack_i16(int(round(angular_rps * 1000.0)))
            + int(hold_ms).to_bytes(2, "big", signed=False)
        )
        return cls._wrap(cls.RX_HEADER, cls.CMD_MANUAL_DRIVE, payload)

    @classmethod
    def encode_set_geometry(cls, wheel_radius_mm: int, track_width_mm: int, encoder_cpr: int) -> bytes:
        payload = (
            int(wheel_radius_mm).to_bytes(2, "big")
            + int(track_width_mm).to_bytes(2, "big")
            + int(encoder_cpr).to_bytes(2, "big")
        )
        return cls._wrap(cls.RX_HEADER, cls.CMD_SET_GEOMETRY, payload)

    @classmethod
    def encode_set_encoder_inv(cls, left_reverse: bool, right_reverse: bool) -> bytes:
        payload = bytes([0xFF if left_reverse else 0x01, 0xFF if right_reverse else 0x01])
        return cls._wrap(cls.RX_HEADER, cls.CMD_SET_ENCODER_INV, payload)

    @classmethod
    def encode_set_wheel_pi(cls, kp: float, ki: float) -> bytes:
        payload = int(round(kp * 1000.0)).to_bytes(2, "big") + int(round(ki * 1000.0)).to_bytes(2, "big")
        return cls._wrap(cls.RX_HEADER, cls.CMD_SET_WHEEL_PI, payload)

    @classmethod
    def encode_ack(cls, command: int, result: int) -> bytes:
        return cls._wrap(cls.TX_HEADER, cls.RSP_ACK, bytes([command & 0xFF, result & 0xFF]))

    @classmethod
    def encode_state(
        cls,
        now_ms: int,
        nav_state: int,
        calibration_mode: bool,
        route_active: bool,
        route_index: int,
        route_count: int,
        valid_mask: int,
        solve_ok: bool,
        safety_mask: int,
        pose_flags: int,
    ) -> bytes:
        payload = (
            int(now_ms).to_bytes(4, "little", signed=False)
            + bytes(
                [
                    nav_state & 0xFF,
                    1 if calibration_mode else 0,
                    1 if route_active else 0,
                    route_index & 0xFF,
                    route_count & 0xFF,
                    valid_mask & 0xFF,
                    1 if solve_ok else 0,
                    safety_mask & 0xFF,
                    (safety_mask >> 8) & 0xFF,
                    pose_flags & 0xFF,
                ]
            )
        )
        return cls._wrap(cls.TX_HEADER, cls.RSP_STATE, payload)

    @classmethod
    def encode_motion(
        cls,
        x_m: float,
        y_m: float,
        yaw_deg: float,
        target_x_m: float,
        target_y_m: float,
        distance_error_m: float,
        heading_error_deg: float,
        left_speed_mps: float,
        right_speed_mps: float,
        left_drive_steps_s: float,
        right_drive_steps_s: float,
        enabled: bool,
        rotating_only: bool,
        left_reverse: bool,
        right_reverse: bool,
    ) -> bytes:
        payload = b"".join(
            [
                cls._pack_i16(round(x_m * 100.0)),
                cls._pack_i16(round(y_m * 100.0)),
                cls._pack_i16(round(yaw_deg * 100.0)),
                cls._pack_i16(round(target_x_m * 100.0)),
                cls._pack_i16(round(target_y_m * 100.0)),
                cls._pack_i16(round(distance_error_m * 100.0)),
                cls._pack_i16(round(heading_error_deg * 100.0)),
                cls._pack_i16(round(left_speed_mps * 1000.0)),
                cls._pack_i16(round(right_speed_mps * 1000.0)),
                cls._pack_i16(round(left_drive_steps_s)),
                cls._pack_i16(round(right_drive_steps_s)),
                bytes(
                    [
                        1 if enabled else 0,
                        1 if rotating_only else 0,
                        1 if left_reverse else 0,
                        1 if right_reverse else 0,
                    ]
                ),
            ]
        )
        return cls._wrap(cls.TX_HEADER, cls.RSP_MOTION, payload)

    @classmethod
    def decode_frame(cls, frame: bytes) -> Union[TelemetryAck, TelemetryState, TelemetryMotion]:
        if len(frame) < 4:
            raise ValueError("frame too short")
        if cls._checksum(frame[:-1]) != frame[-1]:
            raise ValueError("checksum mismatch")
        if frame[0] != cls.TX_HEADER:
            raise ValueError("unexpected header")

        frame_type = frame[2]
        payload = frame[3:-1]

        if frame_type == cls.RSP_ACK:
            return TelemetryAck(command=payload[0], result=payload[1])

        if frame_type == cls.RSP_STATE:
            now_ms = int.from_bytes(payload[0:4], "little", signed=False)
            return TelemetryState(
                now_ms=now_ms,
                nav_state=payload[4],
                calibration_mode=payload[5] != 0,
                route_active=payload[6] != 0,
                route_index=payload[7],
                route_count=payload[8],
                valid_mask=payload[9],
                solve_ok=payload[10] != 0,
                safety_mask=payload[11] | (payload[12] << 8),
                pose_flags=payload[13],
            )

        if frame_type == cls.RSP_MOTION:
            values = [cls._unpack_i16(payload[index:index + 2]) for index in range(0, 22, 2)]
            return TelemetryMotion(
                x_m=values[0] / 100.0,
                y_m=values[1] / 100.0,
                yaw_deg=values[2] / 100.0,
                target_x_m=values[3] / 100.0,
                target_y_m=values[4] / 100.0,
                distance_error_m=values[5] / 100.0,
                heading_error_deg=values[6] / 100.0,
                left_speed_mps=values[7] / 1000.0,
                right_speed_mps=values[8] / 1000.0,
                left_drive_steps_s=float(values[9]),
                right_drive_steps_s=float(values[10]),
                enabled=payload[22] != 0,
                rotating_only=payload[23] != 0,
                left_reverse=payload[24] != 0,
                right_reverse=payload[25] != 0,
            )

        raise ValueError(f"unknown frame type 0x{frame_type:02X}")
