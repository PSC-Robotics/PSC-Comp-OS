"""
Stop everything the robot drives when its code is stopped, even if the code carries on.

Code is told to stop by raising SystemExit in it, which ends the code and runs the exit
handlers that stop motors and servos. Code can miss that: a bare ``except:`` catches it,
and a thread that isn't a daemon keeps the program running. The robot then kills the
code, and exit handlers don't run when code is killed. So if the code is still running a
few seconds after it was told to stop, the exit handlers are run for it.
"""
from __future__ import annotations

import _thread
import atexit
import logging
import os
import sys
import threading
import time
from typing import Callable, Optional

logger = logging.getLogger(__name__)

# The robot kills code 5 seconds after telling it to stop. This leaves the code time to
# finish by itself, such as to put an arm down, and the exit handlers time to run.
GRACE_S = 3.0
# Time for a command that was already being sent to finish.
SETTLE_S = 0.05

# Held by whichever thread runs the exit handlers, so they only run once.
_exit_lock = threading.RLock()
# The thread stopping the robot, once that has started.
_stopper: Optional[int] = None


def is_stopping() -> bool:
    """Whether everything is being stopped."""
    return _stopper is not None


def check_not_stopping() -> None:
    """
    End the calling thread if the robot is being stopped, so that code that's still
    running can't start a motor again. Called before every command to a board.
    """
    if _stopper is not None and _stopper != threading.get_ident():
        raise SystemExit(1)


def _claim_exit() -> None:
    """Stop other threads using boards once the code's own exit handlers run."""
    global _stopper
    _exit_lock.acquire()
    _stopper = threading.get_ident()


def at_exit(handler: Optional[Callable[[], None]] = None) -> None:
    """
    Register an exit handler that stops something. No other thread can use a board once
    the exit handlers start, so a thread that's still running can't start it again.
    """
    if handler is not None:
        atexit.register(handler)
    # Exit handlers run last to first, so this has to be the last one registered.
    atexit.unregister(_claim_exit)
    atexit.register(_claim_exit)


def stop_if_still_running(
    delay: float = GRACE_S, end_process: Callable[[], None] = lambda: os._exit(1),
) -> None:
    """
    Stop everything and end the process if it's still running after a delay.

    Safe to call from a signal handler. It uses another thread, as the code may have
    been interrupted while waiting for a board, and only it can finish doing that.

    :param delay: How long the code has to finish by itself, in seconds.
    :param end_process: Ends the process, once everything has stopped.
    """
    at_exit()
    # Not threading.Thread, whose locks the interrupted code may be holding.
    try:
        _thread.start_new_thread(_stop_everything, (delay, end_process))
    except RuntimeError:
        # Python is already exiting, and was only waiting for the code's threads. The
        # signal handler's SystemExit ends that wait, so the exit handlers run next.
        logger.debug("The code is already finishing")


def _stop_everything(delay: float, end_process: Callable[[], None]) -> None:
    global _stopper
    time.sleep(delay)
    if not _exit_lock.acquire(blocking=False):
        return  # The code is already finishing by itself
    try:
        _stopper = threading.get_ident()
        logger.warning(
            "Your code kept running after it was told to stop, so everything has been "
            "stopped for it. Use 'except Exception:' instead of 'except:', and "
            "daemon=True for threads.")
        time.sleep(SETTLE_S)
        atexit._run_exitfuncs()
        sys.stdout.flush()
    finally:
        end_process()
