"""Length-bounded JSON on local Unix sockets. Only the offline planner uses Python pickling."""

import hashlib
import json
import os
import socket
import stat
import threading
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np

from pear.deploy.station.control.motion.kinematics import UnreachablePoseError

MAX_BYTES = 1024 * 1024
VERSION = 1


def command_window(op, data):
    # Sequence validation checks every waypoint. Lease cancellation remains independent.
    return 2.0 if op == "execute" and data.get("kind") == "sequence" else 0.5


class RemoteTimeout(TimeoutError):
    """The service timed out but sent a complete, correctly sequenced response."""


class HoldNotSettled(RuntimeError):
    """The reference is still valid and no operation started. Only this reply permits waiting."""


def socket_path(settings=None):
    if settings and settings.socket_path:
        return Path(settings.socket_path)
    runtime = os.environ.get("XDG_RUNTIME_DIR")
    directory = Path(runtime) / "pear-piper" if runtime else Path(f"/tmp/pear-piper-{os.getuid()}")
    return directory / "service.sock"


def prepare_directory(path):
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    info = path.parent.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise RuntimeError("Piper socket requires a private directory (0700)")


def fingerprint(control, config):
    # Hash only core hardware/service identity and site geometry so changing cameras,
    # tolerances, margins, or Home pose does not force a hardware service restart.
    core = {
        "rate_hz": control.rate_hz,
        "service": {
            "backend": config.hardware_service.backend,
            "socket_path": config.hardware_service.socket_path,
            "lease_s": config.hardware_service.lease_s,
            "control_hz": config.hardware_service.control_hz,
        },
        "arms": {
            side: {
                "channel": arm.channel,
                "adapter_serial": arm.adapter_serial,
                "adapter_bus_info": arm.adapter_bus_info,
                "firmware_version": arm.firmware_version,
                "joint_speed_percent": arm.joint_speed_percent,
                "gripper_force_n": arm.gripper_force_n,
                "joint_offsets": arm.joint_offsets,
                "gripper_max_m": arm.gripper_max_m,
                "limits": asdict(arm.limits),
            }
            for side, arm in sorted(config.arms.items())
        },
        "geometry": {
            "tcp_z_offset_m": config.geometry.tcp_z_offset_m,
            "flange_roll_offset_rad": config.geometry.flange_roll_offset_rad,
            "base_spacing_m": config.geometry.base_spacing_m,
            "workspace_z_min_m": config.geometry.workspace_z_min_m,
            "wrist_boxes": config.geometry.wrist_boxes,
            "obstacles": config.geometry.obstacles,
        },
    }
    return hashlib.sha256(json.dumps(core, sort_keys=True, allow_nan=False).encode()).hexdigest()


def encode(value):
    def convert(v):
        if isinstance(v, np.ndarray):
            return v.tolist()
        if isinstance(v, np.generic):
            return v.item()
        raise TypeError(f"Cannot encode {type(v)}")

    frame = json.dumps(value, default=convert, separators=(",", ":"), allow_nan=False).encode() + b"\n"
    if len(frame) > MAX_BYTES:
        raise ValueError("Piper IPC message too large")
    return frame


def read_message(stream):
    frame = stream.readline(MAX_BYTES + 1)
    if not frame:
        raise EOFError("Piper socket closed")
    if len(frame) > MAX_BYTES or not frame.endswith(b"\n"):
        raise ValueError("Invalid Piper IPC frame")

    def invalid_number(value):
        raise ValueError(f"Non-finite IPC number {value}")

    value = json.loads(frame, parse_constant=invalid_number)
    if not isinstance(value, dict):
        raise ValueError("Expected Piper IPC object")
    return value


class Connection:
    def __init__(self, path, timeout=3):
        self.lock = threading.Lock()
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.socket.settimeout(timeout)
        try:
            self.socket.connect(str(path))
            self.stream = self.socket.makefile("rb")
        except BaseException:
            self.socket.close()
            raise
        self.sequence = 0

    def call(self, op, *, token=None, **data):
        with self.lock:
            frame = encode(
                {
                    "version": VERSION,
                    "sequence": self.sequence + 1,
                    "op": op,
                    "token": token,
                    "deadline": time.monotonic() + command_window(op, data),
                    "data": data,
                }
            )
            self.sequence += 1
            self.socket.sendall(frame)
            try:
                response = read_message(self.stream)
            except EOFError as error:
                raise ConnectionError("Piper service closed the session") from error
            if response.get("sequence") != self.sequence:
                raise RuntimeError("Piper IPC sequence mismatch")
            if "error" in response:
                exception = {
                    "ValueError": ValueError,
                    "UnreachablePoseError": UnreachablePoseError,
                    "HoldNotSettled": HoldNotSettled,
                    "TimeoutError": RemoteTimeout,
                }.get(response["error"], RuntimeError)
                raise exception(response["message"])
            return response["result"]

    def close(self):
        self.stream.close()
        self.socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
