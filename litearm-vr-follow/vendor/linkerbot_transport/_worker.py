"""Worker completion independent of an interpreter thread join's bookkeeping."""

import threading
import time


class WorkerThread(threading.Thread):
    """Signal only after the target and all of its cleanup have returned.

    CPython 3.10 can mark a running Thread stopped when join is interrupted.
    Resource owners wait on this handoff instead of inferring exit from that
    bookkeeping. An interrupted start retains this object until actual exit.
    """

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.exited = threading.Event()

    def run(self) -> None:
        try:
            super().run()
        finally:
            self.exited.set()

    def wait_exited(self, timeout: float) -> bool:
        """Wait for cleanup and thread termination within the same deadline."""
        deadline = time.monotonic() + timeout
        if not self.exited.wait(timeout=timeout):
            return False
        # The handoff proves resource cleanup, but run() can still be returning.
        # Join only after that proof; interrupted CPython joins can lie earlier.
        self.join(timeout=max(0.0, deadline - time.monotonic()))
        return not self.is_alive()
