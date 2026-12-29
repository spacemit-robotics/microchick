"""Set BLAS to one thread before importing NumPy.

The control loop runs on a single CPU. Thread-pool startup and synchronization
can exceed the tick budget. The runtime also checks policy latency before enabling motors."""
import os

for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_k] = "1"
