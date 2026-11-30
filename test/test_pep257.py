# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Check docstrings: ament's convention, minus the checks Google style leaves out."""

from ament_pep257.main import main
import pytest

# pydocstyle's google convention ignores these; CONTRIBUTING.md asks for
# Google docstrings (summary on the first line, so D213 contradicts it).
GOOGLE_IGNORES = ['D213', 'D215', 'D400', 'D401', 'D406', 'D407', 'D408', 'D409', 'D413']


@pytest.mark.linter
@pytest.mark.pep257
def test_pep257() -> None:
    rc = main(argv=['.', 'test', '--add-ignore', *GOOGLE_IGNORES])
    assert rc == 0, 'Found code style errors / warnings'
