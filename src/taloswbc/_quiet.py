"""PyBullet and TSID talk to the terminal while they load, past Python. This keeps them silent."""

from __future__ import annotations

import contextlib
import ctypes
import os
import sys
import warnings


@contextlib.contextmanager
def quiet():
    try:
        flush = ctypes.CDLL(None).fflush  # what C has printed waits in a buffer of its own
    except (OSError, TypeError, AttributeError):  # not on Windows
        flush = None
    sys.stdout.flush()
    sys.stderr.flush()
    saved = [os.dup(1), os.dup(2)]
    try:
        with open(os.devnull, "w") as null, warnings.catch_warnings():
            warnings.simplefilter("ignore")
            os.dup2(null.fileno(), 1)
            os.dup2(null.fileno(), 2)
            try:
                yield
            finally:
                if flush:
                    flush(None)
                for target, copy in zip((1, 2), saved):
                    os.dup2(copy, target)
    finally:
        for copy in saved:
            os.close(copy)
