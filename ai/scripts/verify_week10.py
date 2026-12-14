"""Legacy import/command alias; canonical implementation: verify_experiment_evidence."""
import importlib as _importlib
import runpy as _runpy
import sys as _sys
from pathlib import Path as _Path

if __name__ == "__main__":
    _runpy.run_path(str(_Path(__file__).with_name('verify_experiment_evidence.py')), run_name="__main__")
else:
    _sys.modules[__name__] = _importlib.import_module('verify_experiment_evidence')
