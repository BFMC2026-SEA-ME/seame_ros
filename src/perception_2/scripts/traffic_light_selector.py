#!/usr/bin/env python3
# coding: utf-8
"""Entry point wrapper for obstacle_roi_filter.traffic_light_selector."""

import importlib
import importlib.util
import sys
from pathlib import Path


def _load_main():
    pkg_dir = Path(__file__).resolve().with_name("obstacle_roi_filter")
    pkg_name = "_perception_2_obstacle_roi_filter"

    spec = importlib.util.spec_from_file_location(
        pkg_name,
        pkg_dir / "__init__.py",
        submodule_search_locations=[str(pkg_dir)],
    )
    if spec is None or spec.loader is None:
        raise ImportError(f"Failed to load obstacle_roi_filter package from {pkg_dir}")

    module = importlib.util.module_from_spec(spec)
    sys.modules[pkg_name] = module
    spec.loader.exec_module(module)

    return importlib.import_module(f"{pkg_name}.traffic_light_selector").main


main = _load_main()


if __name__ == "__main__":
    main()
