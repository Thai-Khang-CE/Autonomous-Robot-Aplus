"""Legacy import/command alias; canonical implementation: navigation_readiness."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module('.navigation_readiness', __package__)
_sys.modules[__name__] = _implementation
