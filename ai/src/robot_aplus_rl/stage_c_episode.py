"""Legacy import/command alias; canonical implementation: navigation_episode."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module('.navigation_episode', __package__)
_sys.modules[__name__] = _implementation
