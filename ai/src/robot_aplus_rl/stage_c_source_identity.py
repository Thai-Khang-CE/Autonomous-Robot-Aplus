"""Legacy import/command alias; canonical implementation: runtime_source_identity."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module('.runtime_source_identity', __package__)
_sys.modules[__name__] = _implementation
