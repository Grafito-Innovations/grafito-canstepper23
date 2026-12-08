"""The version is the same in pyproject.toml, canstepper23/__init__.py and setup.py."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _find(path, pattern):
    match = re.search(pattern, (ROOT / path).read_text(encoding="utf-8"), re.M)
    assert match, f"no version in {path}"
    return match.group(1)


def test_versions_agree():
    pyproject = _find("pyproject.toml", r'^version = "([^"]+)"')
    package = _find("canstepper23/__init__.py", r'^__version__ = "([^"]+)"')
    assert pyproject == package
    # setup.py reads __init__.py; make sure it still does.
    assert "__version__" in (ROOT / "setup.py").read_text(encoding="utf-8")


def test_setup_py_names_the_package():
    text = (ROOT / "setup.py").read_text(encoding="utf-8")
    assert 'name="grafito-canstepper23"' in text
    assert '"canstepper23"' in text
