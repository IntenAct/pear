"""A lease belongs to one live command connection. A second authenticated channel renews it."""

import secrets
import threading
import time


class LeaseCancellation(threading.Event):
    """The control thread checks expiry itself, even if the ownership monitor was delayed."""

    def __init__(self, deadline):
        super().__init__()
        self.deadline = deadline

    def is_set(self):
        return super().is_set() or time.monotonic() >= self.deadline


class Authority:
    def __init__(self, lease_s):
        self.lease_s = lease_s
        self.lock = threading.RLock()
        self.owner = None
        self.token = None
        self.cancel = LeaseCancellation(0.0)
        self.cancel.set()

    def acquire(self, owner):
        with self.lock:
            if self.owner is not None:
                raise RuntimeError("Another controller owns the Piper service")
            self.owner = owner
            self.token = secrets.token_hex(24)
            self.cancel = LeaseCancellation(time.monotonic() + self.lease_s)
            return self.token

    def require(self, owner, token):
        with self.lock:
            if self.owner is not owner or not token or self.token != token or self.cancel.is_set():
                raise RuntimeError("Missing or expired Piper control lease")

    def heartbeat(self, token):
        with self.lock:
            self.require(self.owner, token)
            self.cancel.deadline = time.monotonic() + self.lease_s

    def release(self, owner, stop):
        with self.lock:
            if self.owner is not owner or owner is None:
                return
            self.cancel.set()
            self.owner = self.token = None
            stop()

    def expire(self, stop):
        with self.lock:
            if self.cancel.is_set():
                self.release(self.owner, stop)
