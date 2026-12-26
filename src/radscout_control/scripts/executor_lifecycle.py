"""Stop the monitor's spin loop before destroying any ROS executor handles."""
import threading


class MonitorWorker:
    def __init__(self, executor, context_ok, on_error, expected_shutdown=()):
        self.executor = executor
        self.context_ok = context_ok
        self.on_error = on_error
        self.expected_shutdown = expected_shutdown
        self.stop = threading.Event()
        self.error = None
        self.thread = threading.Thread(target=self._spin, daemon=True,
                                       name="radscout-monitor")

    def start(self):
        self.thread.start()

    def _spin(self):
        try:
            while not self.stop.is_set() and self.context_ok():
                self.executor.spin_once(timeout_sec=.1)
        except Exception as exc:
            if isinstance(exc, self.expected_shutdown) and (
                self.stop.is_set() or not self.context_ok()
            ):
                return
            self.error = exc
            self.on_error(f"Monitor executor failed: {type(exc).__name__}: {exc}")

    def close(self, timeout=5.):
        """Do not invalidate the executor guard condition while spin_once runs."""
        self.stop.set()
        self.thread.join(timeout=timeout)
        if self.thread.is_alive():
            raise RuntimeError("Monitor worker did not stop; executor left intact")
        if not self.executor.shutdown(timeout_sec=timeout):
            raise RuntimeError("Monitor executor did not shut down")
        if self.error is not None:
            raise RuntimeError(f"Monitor worker failed: {self.error}") from self.error
