"""Legacy import/command alias; canonical implementation: generate_navigation_scenarios."""
import importlib as _importlib
import runpy as _runpy
import sys as _sys
from pathlib import Path as _Path

if __name__ == "__main__":
    _runpy.run_path(str(_Path(__file__).with_name('generate_navigation_scenarios.py')), run_name="__main__")
else:
    _sys.modules[__name__] = _importlib.import_module('generate_navigation_scenarios')
