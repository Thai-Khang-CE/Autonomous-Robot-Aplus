"""Legacy import/command alias; canonical implementation: benchmark_result_ingestion."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module('.benchmark_result_ingestion', __package__)
_sys.modules[__name__] = _implementation
