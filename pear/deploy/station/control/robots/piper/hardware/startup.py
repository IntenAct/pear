"""Read-only identity checks and shared advisory locks, acquired before opening either SDK bus."""

import fcntl
import json
import os
import re
import subprocess
from contextlib import ExitStack
from importlib import metadata
from pathlib import Path

from pear.deploy.station.control.joint.device_lock import DeviceLock
from pear.deploy.station.control.robots.yam.hardware.startup import StartupChecks as LinuxDevices


class LinkFault(RuntimeError):
    """A successfully observed link or adapter is unsuitable for control."""


class StartupChecks:
    @staticmethod
    def usb_bus_info(channel):
        # Full USB interface name used by the other controller's ethtool bus-info mapping.
        device = (Path("/sys/class/net") / channel / "device").resolve()
        for node in (device, *device.parents):
            if re.fullmatch(r"\d+-\d+(?:\.\d+)*:\d+\.\d+", node.name):
                return node.name
        return None

    @classmethod
    def inventory(cls):
        info = LinuxDevices.inventory()
        for channel, adapter in info["can"].items():
            adapter["bus_info"] = cls.usb_bus_info(channel)
        return info

    @classmethod
    def verify_sdk_revision(cls):
        try:
            from pyAgxArm.protocols.can_protocol.drivers.core.table_driven import TableDriven
        except ImportError as error:
            raise RuntimeError("Install pyAgxArm with scripts/install/piper/install.sh") from error
        if not getattr(TableDriven, "SNAPSHOT_FIELDS", None):
            raise RuntimeError("Reinstall pyAgxArm with scripts/install/piper/install.sh for atomic feedback")
        try:
            version = metadata.version("pyAgxArm")
        except metadata.PackageNotFoundError:
            version = "unknown"
        return {"version": version}

    @staticmethod
    def can_links():
        output = subprocess.check_output(
            ["ip", "-details", "-statistics", "-json", "link", "show", "type", "can"], timeout=1
        )
        return {entry["ifname"]: entry for entry in json.loads(output)}

    @classmethod
    def inspect_bus(cls, config, links):
        channel = config.channel
        if channel not in links:
            raise LinkFault(f"{channel}: missing CAN interface")
        info = links[channel]
        identity = LinuxDevices.usb_identity(Path("/sys/class/net") / channel / "device")
        bus_info = cls.usb_bus_info(channel)
        if (
            not config.has_identity
            or (config.adapter_serial is not None and config.adapter_serial != identity.get("serial"))
            or (config.adapter_bus_info is not None and config.adapter_bus_info != bus_info)
        ):
            raise LinkFault(f"{channel}: USB-CAN adapter identity mismatch")
        data = info["linkinfo"]["info_data"]
        if (
            "UP" not in info["flags"]
            or data.get("state") != "ERROR-ACTIVE"
            or data.get("bittiming", {}).get("bitrate") != 1000000
        ):
            raise LinkFault(f"{channel}: expected UP, ERROR-ACTIVE, 1 Mbps")
        return {
            "channel": channel,
            "serial": identity.get("serial"),
            "bus_info": bus_info,
            "state": data["state"],
            "errors": data.get("berr_counter"),
            "statistics": info.get("stats64"),
        }

    @staticmethod
    def ensure_idle(channels):
        paths = list(Path("/proc/net/can").glob("rcvlist_*"))
        if not paths:
            raise RuntimeError("Cannot inspect SocketCAN receivers")
        for path in paths:
            for line in path.read_text().splitlines():
                parts = line.split()
                if parts and parts[0] in (*channels, "any"):
                    raise RuntimeError(f"Existing CAN receiver on {parts[0]} ({path.name})")

    @classmethod
    def reserve(cls, cfg, stack: ExitStack):
        cls.verify_sdk_revision()
        channels = sorted(a.channel for a in cfg.arms.values())
        stack.callback(DeviceLock("piper-station", channels).close)
        for channel in channels:
            lock = DeviceLock.DIRECTORY / f"piper-aio-{channel}.lock"
            fd = os.open(lock, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC, 0o600)
            stack.callback(os.close, fd)
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        snapshot = cls.can_links()
        links = {name: cls.inspect_bus(a, snapshot) for name, a in cfg.arms.items()}
        cls.ensure_idle(channels)
        return links
