# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""The shipped config lists every parameter, with the node's defaults and types."""

import ast
import math
from pathlib import Path
import re

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE / 'wr_localization_watchdog' / 'localization_watchdog.py'
CONFIG = PACKAGE / 'config' / 'localization_watchdog.yaml'
# Empty lists cannot be written in a ROS parameter file; documented in a comment.
COMMENTED_OUT = {'imu_topics'}


def _declared() -> dict:
    """Parameter name -> default value, read from the node's source."""
    text = SOURCE.read_text()
    found = {}
    for match in re.finditer(r"self\.declare_parameter\(\s*'([^']+)',\s*(.*?)\)\n", text, re.S):
        name, expression = match.group(1), ' '.join(match.group(2).split())
        if name in COMMENTED_OUT:
            continue
        found[name] = eval(compile(ast.parse(expression, mode='eval'), name, 'eval'),
                           {'math': math, '__builtins__': {}})
    return found


def test_config_lists_every_parameter_with_its_default():
    declared = _declared()
    configured = yaml.safe_load(CONFIG.read_text())['localization_watchdog']['ros__parameters']
    assert set(configured) == set(declared)
    for name, default in declared.items():
        value = configured[name]
        assert type(value) is type(default), name
        if isinstance(default, float):
            assert value == pytest.approx(default, abs=2e-6), name
        else:
            assert value == default, name
