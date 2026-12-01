"""Turn every catchable stop request into KeyboardInterrupt, so `finally` can write neutral."""
import ctypes
import os
import signal

STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT)


def stop_on_signals():
    """Every catchable stop request ends main() through its finally block (neutral throttle).

    SIGHUP (SSH drop) and SIGQUIT would otherwise kill the process with the DAC holding its last
    throttle. PR_SET_PDEATHSIG: SIGTERM if the process that started us (ros2 launch / run) dies.
    """
    def stop(signum, frame):
        raise KeyboardInterrupt

    for signum in STOP_SIGNALS:
        signal.signal(signum, stop)
    parent = os.getppid()
    ctypes.CDLL(None, use_errno=True).prctl(1, signal.SIGTERM, 0, 0, 0)
    if os.getppid() != parent:
        raise RuntimeError('the launch process is already gone')


def ignore_signals():
    """Call first in the finally block: a second signal must not interrupt the neutral write."""
    for signum in STOP_SIGNALS:
        signal.signal(signum, signal.SIG_IGN)
