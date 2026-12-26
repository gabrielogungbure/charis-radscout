"""Executor shutdown ordering, with no ROS dependency."""
import threading
import unittest
from executor_lifecycle import MonitorWorker


class FakeExecutor:
    def __init__(self):
        self.entered=threading.Event()
        self.unblock=threading.Event()
        self.in_spin=False
        self.closed=False
        self.exception=None

    def spin_once(self,timeout_sec):
        self.in_spin=True
        self.entered.set()
        try:
            self.unblock.wait(timeout_sec)
            if self.exception:
                raise self.exception
        finally:
            self.in_spin=False

    def shutdown(self,timeout_sec):
        if self.in_spin:
            raise AssertionError("Destroyed guard while spin_once was active")
        self.closed=True
        return True


class ExecutorLifecycleTests(unittest.TestCase):
    def create(self,ex,context=lambda:True,expected=()):
        errors=[]
        worker=MonitorWorker(ex,context,errors.append,expected)
        worker.start()
        self.assertTrue(ex.entered.wait(1.0))
        return worker,errors

    def test_worker_joins_before_executor_shutdown(self):
        ex=FakeExecutor()
        worker,errors=self.create(ex)
        worker.close()
        self.assertTrue(ex.closed)
        self.assertFalse(worker.thread.is_alive())
        self.assertEqual(errors,[])

    def test_unexpected_callback_error_is_reported_and_fails_close(self):
        ex=FakeExecutor()
        worker,errors=self.create(ex)
        ex.exception=ValueError("callback failure")
        ex.unblock.set()
        worker.thread.join(1.)
        with self.assertRaisesRegex(RuntimeError,"callback failure"):
            worker.close()
        self.assertTrue(ex.closed)
        self.assertIn("callback failure",errors[0])

    def test_expected_external_shutdown_is_not_reported_as_failure(self):
        class ExternalShutdown(Exception):
            pass
        ex=FakeExecutor()
        alive=threading.Event()
        alive.set()
        worker,errors=self.create(ex,alive.is_set,(ExternalShutdown,))
        alive.clear()
        ex.exception=ExternalShutdown()
        ex.unblock.set()
        worker.close()
        self.assertEqual(errors,[])
        self.assertTrue(ex.closed)

    def test_live_worker_timeout_does_not_destroy_executor(self):
        ex=FakeExecutor()
        worker,errors=self.create(ex)
        with self.assertRaisesRegex(RuntimeError,"left intact"):
            worker.close(timeout=0.)
        self.assertFalse(ex.closed)
        ex.unblock.set()
        worker.close()
        self.assertTrue(ex.closed)


if __name__=="__main__":
    unittest.main()
