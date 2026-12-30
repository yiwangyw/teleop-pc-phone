"""Let terminal entry points perform their normal cleanup on SIGTERM too."""

import signal
import threading
from functools import wraps


def interrupt_on_sigterm(main):
    @wraps(main)
    def run(*args, **kwargs):
        if threading.current_thread() is not threading.main_thread():
            return main(*args, **kwargs)

        def interrupt(_signum, _frame):
            raise KeyboardInterrupt

        previous = signal.signal(signal.SIGTERM, interrupt)
        try:
            return main(*args, **kwargs)
        finally:
            signal.signal(signal.SIGTERM, previous)

    return run
