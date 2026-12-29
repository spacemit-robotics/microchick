"""Run functional scenarios with simulated devices and a single-threaded policy."""
import time
from unittest.mock import patch

from microchick.control import run


def run_simulated(argv, *, devices):
    # Exclude host scheduling delays from the CPU cost of the policy warm-up.
    # Only run.py sees this clock. Hardware startup still checks wall time.
    with patch.object(run, "time", wraps=time, perf_counter=time.thread_time):
        return run.main(argv, devices=devices)
