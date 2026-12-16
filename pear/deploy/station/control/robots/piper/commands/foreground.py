"""Own the hardware process for the foreground station, never a pre-existing service."""

import subprocess
import sys


class ForegroundService:
    def __init__(self):
        self.process = None

    def spawn(self, command):
        # The launcher handles terminal interrupts and asks its own child to exit after releasing control.
        self.process = subprocess.Popen([*command, "--foreground"], stdin=subprocess.DEVNULL, start_new_session=True)
        print(f"[PiPER] Hardware service PID {self.process.pid}", file=sys.stderr, flush=True)
        return self.process

    def finish(self):
        """End the child service without waiting for a motor disable or sending one."""
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                print(
                    f"[PiPER] Hardware service PID {self.process.pid} has not exited. Check --status.", file=sys.stderr
                )
                return
        print(
            f"[PiPER] Hardware service exited ({self.process.returncode}). Motors may still be powered.",
            file=sys.stderr,
            flush=True,
        )
