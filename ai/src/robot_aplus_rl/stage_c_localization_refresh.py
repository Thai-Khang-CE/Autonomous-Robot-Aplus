"""Legacy import/command alias; canonical implementation: localization_feedback_refresh."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module('.localization_feedback_refresh', __package__)
_sys.modules[__name__] = _implementation
