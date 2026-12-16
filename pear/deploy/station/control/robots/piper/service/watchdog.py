"""Lease supervision runs independently of camera, planning and socket workers."""

import threading
import time


def supervise(service, done: threading.Event):
    while not done.wait(service.control.control_period_s):
        service.authority.expire(service.clean_up)
        loop = service.loop
        if loop is None:
            # Also track a link failure before the first client has enabled any arm.
            if not service.starting:
                service.poll_feedback()
        elif not service.starting and loop._thread and not loop._thread.is_alive():
            service.error = "Control thread terminated"
            service.authority.release(service.authority.owner, service.clean_up)
        service.watchdog_at = time.monotonic()
