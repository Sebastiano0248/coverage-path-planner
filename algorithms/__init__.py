from __future__ import annotations
import importlib
import inspect
import pkgutil
from pathlib import Path

from algorithms.base import BaseAlgorithm


def discover_algorithms() -> dict[str, type[BaseAlgorithm]]:
    """Scan all .py files in algorithms/ and return {name: class} for each BaseAlgorithm subclass."""
    result: dict[str, type[BaseAlgorithm]] = {}
    package_dir = Path(__file__).parent
    for finder, module_name, is_pkg in pkgutil.iter_modules([str(package_dir)]):
        if module_name in ("base",):
            continue
        module = importlib.import_module(f"algorithms.{module_name}")
        for _, cls in inspect.getmembers(module, inspect.isclass):
            if (
                issubclass(cls, BaseAlgorithm)
                and cls is not BaseAlgorithm
                and cls.name
            ):
                result[cls.name] = cls
    return result
