"""Compatibility shim for older pip/setuptools editable installs.

Project metadata lives in pyproject.toml. Ubuntu 22.04's pip 22.0 may fall back to the
legacy editable-install path, which needs setup.py even though modern builds don't.
The version is read from canstepper23/__init__.py, so it can't drift from pyproject.toml
(tests/test_packaging.py checks the two agree).
"""

import re
from pathlib import Path

from setuptools import find_packages, setup

_INIT = Path(__file__).parent / "canstepper23" / "__init__.py"
_VERSION = re.search(r'^__version__ = "([^"]+)"', _INIT.read_text(encoding="utf-8"), re.M).group(1)

setup(
    name="grafito-canstepper23",
    version=_VERSION,
    description="Host library for the Grafito NEMA 23 CANStepper board (GCSP v1)",
    packages=find_packages(include=("canstepper23", "canstepper23.*")),
    package_data={"canstepper23": ["py.typed"]},
    python_requires=">=3.9",
    install_requires=["pyserial>=3.4"],
    extras_require={"can": ["python-can>=4.0"]},
)
