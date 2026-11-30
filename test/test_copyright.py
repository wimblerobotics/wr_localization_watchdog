# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Require the project's SPDX header on every Python source file.

ament_copyright does not recognise the SPDX short form (it reports
license=<unknown>), so this checks the header CONTRIBUTING.md asks for.
"""

from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
SKIP_DIRS = {'build', 'install', 'log', '__pycache__', '.pytest_cache'}


@pytest.mark.copyright
@pytest.mark.linter
def test_copyright() -> None:
    missing = []
    for path in sorted(PACKAGE.rglob('*.py')):
        if SKIP_DIRS & set(path.relative_to(PACKAGE).parts) or path.stat().st_size == 0:
            continue
        head = path.read_text(encoding='utf-8').splitlines()[:5]
        if not any(line.startswith('# Copyright') for line in head) or \
                '# SPDX-License-Identifier: Apache-2.0' not in head:
            missing.append(str(path.relative_to(PACKAGE)))
    assert not missing, 'Missing SPDX copyright header:\n' + '\n'.join(missing)
